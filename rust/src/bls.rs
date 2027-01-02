// SPDX-License-Identifier: MIT
//! Boot Loader Specification Type #1 entries on the XBOOTLDR partition.
//!
//! Finds the one XBOOTLDR partition in the GPT (or, on the 32-bit devices, in
//! Apple's LwVM table), reads its FAT file system,
//! parses `/loader/entries/*.conf`, checks every entry against the disk and
//! sorts them in BLS order (as systemd-boot does). The default entry follows
//! the `default` pattern of `/loader/loader.conf`, as in systemd-boot.
//! Read-only.
#![deny(unsafe_op_in_unsafe_fn)]

use crate::c_size_t;
use crate::gpt;
#[cfg(any(target_arch = "arm", test))]
use crate::lwvm;
use crate::println;
use crate::storage;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::cmp::Ordering;
use core::ffi::{c_char, c_int, c_void, CStr};
use core::fmt::Write as _;
use fatfs::{FileSystem, FsOptions, Read, ReadWriteSeek, Seek, SeekFrom};
use uuid::{uuid, Uuid};

pub const XBOOTLDR: Uuid = uuid!("bc13c2ff-59e6-4262-a352-b275fd6f7172");
pub const ROOT_ARM64: Uuid = uuid!("b921b045-1df0-41c3-af44-4c6f280d3fae");
/// Roots of the 32-bit devices: the Discoverable Partitions type, and plain
/// "Linux filesystem data" as Orchard's installer marks its LwVM partition.
pub const ROOT_ARM: Uuid = uuid!("69dad710-2ce4-4e3c-b16c-21a1d49abed3");
pub const LINUX_DATA: Uuid = uuid!("0fc63daf-8483-4772-8e79-3d69d8477de4");
/// iOS's partitions: the APFS container, or HFS+ on older systems and LwVM disks.
pub const APFS: Uuid = uuid!("7c3457ef-0000-11aa-aa11-00306543ecac");
pub const HFS: Uuid = uuid!("48465300-0000-11aa-aa11-00306543ecac");
/// A 32-bit ARM zImage, at offset 36
const ZIMAGE_MAGIC: [u8; 4] = [0x18, 0x28, 0x6f, 0x01];

/// Target-specific BLS policy. Keeping it explicit lets the host test suite
/// exercise both builds while production still selects only its compile-time
/// architecture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)] // Each production build constructs only its target's policy.
enum Policy {
    Aa64,
    Arm,
}

impl Policy {
    fn architecture(self) -> &'static str {
        match self {
            Self::Aa64 => "aa64",
            Self::Arm => "arm",
        }
    }

    fn accepts_root(self, kind: Uuid) -> bool {
        match self {
            Self::Aa64 => kind == ROOT_ARM64,
            // Keep the ARM build's existing compatibility with the arm64
            // discoverable type as well as its two native root types.
            Self::Arm => matches!(kind, ROOT_ARM64 | ROOT_ARM | LINUX_DATA),
        }
    }

    fn kernel_problem(self, head: &[u8; 64]) -> Option<&'static str> {
        match self {
            Self::Aa64 if head[..2] == [0x1f, 0x8b] || head[56..60] == *b"ARM\x64" => None,
            Self::Aa64 => Some("not an arm64 Image"),
            Self::Arm if head[36..40] == ZIMAGE_MAGIC => None,
            Self::Arm => Some("not a 32-bit zImage"),
        }
    }

    fn root_problem(self) -> &'static str {
        match self {
            Self::Aa64 => "root=PARTUUID is not an arm64 root partition on this disk",
            Self::Arm => "root=PARTUUID is not an ARM root partition on this disk",
        }
    }
}

/// The BLS architecture this build boots: a 32-bit zImage on the ARMv7 build.
#[cfg(not(target_arch = "arm"))]
const BUILD_POLICY: Policy = Policy::Aa64;
#[cfg(target_arch = "arm")]
const BUILD_POLICY: Policy = Policy::Arm;

const ENTRIES_DIR: &str = "/loader/entries";
const MAX_ENTRIES: usize = 64;
const MAX_ENTRY_FILE: u64 = 64 * 1024;
const LOADER_CONF: &str = "/loader/loader.conf";
/// `/chosen` records the exact selected entry path. FAT long names fit well
/// below this, and a larger path is refused instead of publishing a partial
/// receipt.
const MAX_BOOT_EVIDENCE_PATH_BYTES: usize = 512;
/// `COMMAND_LINE_SIZE` is 1024 on the 32-bit ARM kernels. Leave one byte for
/// the terminating NUL so the recorded BLS options are exactly what Linux can
/// receive.
const MAX_ARM_COMMAND_LINE_BYTES: usize = 1023;

pub struct Entry {
    /// File name without `.conf` and without a boot counter.
    pub id: String,
    /// Exact absolute path of the entry file, including any boot counter.
    pub path: String,
    /// Keys in file order; repeated keys appear repeatedly.
    pub keys: Vec<(String, String)>,
    /// Why the entry can't boot; empty if it can.
    pub problems: Vec<String>,
}

impl Entry {
    pub fn get(&self, key: &str) -> Option<&str> {
        self.all(key).next()
    }

    pub fn all<'a, 'k>(&'a self, key: &'k str) -> impl Iterator<Item = &'a str> + use<'a, 'k> {
        self.keys
            .iter()
            .filter(move |(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// `options` lines, joined with spaces as BLS specifies.
    pub fn options(&self) -> String {
        let mut out = String::new();
        for value in self.all("options") {
            if !out.is_empty() {
                out.push(' ');
            }
            out.push_str(value);
        }
        out
    }

    /// The `root=PARTUUID=` of the options, if it is a valid UUID.
    pub fn root(&self) -> Option<Uuid> {
        self.options()
            .split_ascii_whitespace()
            .filter_map(|arg| arg.strip_prefix("root=PARTUUID="))
            .last()
            .and_then(|id| Uuid::try_parse(id).ok())
    }

    pub fn bootable(&self) -> bool {
        self.problems.is_empty()
    }
}

/// Parses one entry file. Unknown keys are kept; they don't make it unbootable.
pub fn parse_entry(id: &str, text: &str) -> Entry {
    let mut keys = Vec::new();
    for line in text.lines() {
        let line = line.trim_matches([' ', '\t', '\r']);
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (key, value) = line
            .split_once([' ', '\t'])
            .map_or((line, ""), |(k, v)| (k, v.trim_matches([' ', '\t'])));
        keys.push((key.to_string(), value.to_string()));
    }
    Entry {
        id: id.to_string(),
        path: format!("{}/{}.conf", ENTRIES_DIR, id),
        keys,
        problems: Vec::new(),
    }
}

/// The entry id for a file name: `.conf` and a `+LEFT[-DONE]` boot counter removed.
pub fn entry_id(name: &str) -> Option<&str> {
    let stem = name.strip_suffix(".conf")?;
    if let Some((id, counter)) = stem.rsplit_once('+') {
        let (left, done) = counter.split_once('-').unwrap_or((counter, "0"));
        let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
        if digits(left) && digits(done) {
            return Some(id);
        }
    }
    Some(stem)
}

fn is_version_char(c: u8) -> bool {
    c.is_ascii_alphanumeric() || b"~-^.".contains(&c)
}

/// The UAPI version comparison (systemd's `strverscmp_improved`).
pub fn version_cmp(a: &str, b: &str) -> Ordering {
    let (mut a, mut b) = (a.as_bytes(), b.as_bytes());
    if a.is_empty() || b.is_empty() {
        return a.cmp(b);
    }
    let first = |s: &[u8]| s.first().copied().unwrap_or(0);
    // A string whose segment starts with `sep` is older than one whose doesn't.
    let separator = |a: &mut &[u8], b: &mut &[u8], sep: u8| -> Ordering {
        let (sa, sb) = (first(a) == sep, first(b) == sep);
        if sa != sb {
            return if sa {
                Ordering::Less
            } else {
                Ordering::Greater
            };
        }
        if sa {
            *a = &a[1..];
            *b = &b[1..];
        }
        Ordering::Equal
    };
    loop {
        while !a.is_empty() && !is_version_char(a[0]) {
            a = &a[1..];
        }
        while !b.is_empty() && !is_version_char(b[0]) {
            b = &b[1..];
        }
        // `~` sorts before everything, even the end of the string.
        let r = separator(&mut a, &mut b, b'~');
        if r.is_ne() {
            return r;
        }
        if a.is_empty() || b.is_empty() {
            return a.cmp(b);
        }
        for sep in [b'-', b'^', b'.'] {
            let r = separator(&mut a, &mut b, sep);
            if r.is_ne() {
                return r;
            }
        }
        let numeric = first(a).is_ascii_digit() || first(b).is_ascii_digit();
        let class = |c: &u8| {
            if numeric {
                c.is_ascii_digit()
            } else {
                c.is_ascii_alphabetic()
            }
        };
        let la = a.iter().take_while(|c| class(c)).count();
        let lb = b.iter().take_while(|c| class(c)).count();
        let (sa, sb) = (&a[..la], &b[..lb]);
        let r = if numeric {
            // A number is newer than no number; then compare without leading zeros.
            let za = sa.iter().take_while(|&&c| c == b'0').count();
            let zb = sb.iter().take_while(|&&c| c == b'0').count();
            (la != 0)
                .cmp(&(lb != 0))
                .then((la - za).cmp(&(lb - zb)))
                .then(sa[za..].cmp(&sb[zb..]))
        } else {
            let n = la.min(lb);
            sa[..n].cmp(&sb[..n]).then(la.cmp(&lb))
        };
        if r.is_ne() {
            return r;
        }
        a = &a[la..];
        b = &b[lb..];
    }
}

/// BLS order, as systemd-boot sorts: entries with a sort-key first, by
/// sort-key, machine-id and newest version; then everything by id, newest first.
pub fn entry_cmp(a: &Entry, b: &Entry) -> Ordering {
    let (ka, kb) = (a.get("sort-key"), b.get("sort-key"));
    let r = kb.is_some().cmp(&ka.is_some());
    if r.is_ne() {
        return r;
    }
    if ka.is_some() {
        let r = ka
            .cmp(&kb)
            .then(a.get("machine-id").cmp(&b.get("machine-id")))
            .then(version_cmp(
                b.get("version").unwrap_or(""),
                a.get("version").unwrap_or(""),
            ));
        if r.is_ne() {
            return r;
        }
    }
    version_cmp(&b.id, &a.id)
}

/// The DTB this board needs: the file name the caller gives, or any
/// `*-BOARD.dtb` for the board m1n1 runs on (its ADT `target-type`), so m1n1
/// checks entries the same way with or without a host.
#[derive(Clone, Copy)]
pub enum Wanted<'a> {
    File(&'a str),
    Board(&'a str),
    Any,
}

pub struct Listing {
    pub entries: Vec<Entry>,
    /// The index of the default entry, see `default_entry`.
    pub default: Option<usize>,
    /// The `default` pattern of loader.conf, if it sets one.
    pub pattern: Option<String>,
    /// Why loader.conf could not be read; it is then ignored (console only).
    pub loader_problem: Option<String>,
    /// The `timeout` of loader.conf, in seconds, `TIMEOUT_NEVER` or
    /// `TIMEOUT_DISABLED`.
    pub timeout: Option<u32>,
    /// iOS's partitions are on the disk.
    pub apple: bool,
}

/// loader.conf's `timeout menu-force`: wait for a choice.
pub const TIMEOUT_NEVER: u32 = u32::MAX;
/// No menu, whatever happens.
pub const TIMEOUT_DISABLED: u32 = u32::MAX - 1;

/// One character of a glob pattern at `p[pi]` (not `*`) against `c`: the index
/// after it if it matches. ASCII case is ignored.
fn glob_step(p: &[u8], pi: usize, c: u8) -> Option<usize> {
    let c = c.to_ascii_lowercase();
    match p[pi] {
        b'?' => Some(pi + 1),
        b'\\' if pi + 1 < p.len() => (p[pi + 1].to_ascii_lowercase() == c).then_some(pi + 2),
        b'[' => {
            let mut i = pi + 1;
            let negate = i < p.len() && (p[i] == b'!' || p[i] == b'^');
            if negate {
                i += 1;
            }
            let (mut matched, mut first) = (false, true);
            while i < p.len() && (first || p[i] != b']') {
                first = false;
                let lo = p[i].to_ascii_lowercase();
                if i + 2 < p.len() && p[i + 1] == b'-' && p[i + 2] != b']' {
                    matched |= lo <= c && c <= p[i + 2].to_ascii_lowercase();
                    i += 3;
                } else {
                    matched |= lo == c;
                    i += 1;
                }
            }
            if i >= p.len() {
                // No closing bracket: a literal `[`.
                return (c == b'[').then_some(pi + 1);
            }
            (matched != negate).then_some(i + 1)
        }
        other => (other.to_ascii_lowercase() == c).then_some(pi + 1),
    }
}

/// A shell glob as systemd-boot matches its `default`: `*`, `?`, `[...]` with
/// ranges and `!` or `^`, and `\` escapes. ASCII case is ignored.
pub fn glob_match(pattern: &str, text: &str) -> bool {
    let (p, t) = (pattern.as_bytes(), text.as_bytes());
    let (mut pi, mut ti) = (0, 0);
    let mut star: Option<(usize, usize)> = None;
    loop {
        if pi < p.len() && p[pi] == b'*' {
            pi += 1;
            star = Some((pi, ti));
            continue;
        }
        if ti == t.len() {
            if pi == p.len() {
                return true;
            }
        } else if pi < p.len() {
            if let Some(next) = glob_step(p, pi, t[ti]) {
                pi = next;
                ti += 1;
                continue;
            }
        }
        // Let the last `*` take one more character, if there is one.
        match star {
            Some((sp, st)) if st < t.len() => {
                star = Some((sp, st + 1));
                pi = sp;
                ti = st + 1;
            }
            _ => return false,
        }
    }
}

/// The value of `wanted` in a loader.conf: one key per line, `#` comments, the
/// last one wins and a pair of quotes around the value goes, as in
/// systemd-boot.
fn loader_value(text: &str, wanted: &str) -> Option<String> {
    let mut found = None;
    for line in text.lines() {
        let line = line.trim_matches([' ', '\t', '\r']);
        if line.starts_with('#') {
            continue;
        }
        let (key, value) = line
            .split_once([' ', '\t'])
            .map_or((line, ""), |(k, v)| (k, v.trim_matches([' ', '\t'])));
        if key == wanted {
            let value = value
                .strip_prefix('"')
                .and_then(|v| v.strip_suffix('"'))
                .unwrap_or(value);
            found = (!value.is_empty()).then(|| value.to_string());
        }
    }
    found
}

/// The `default` pattern of a loader.conf.
pub fn loader_default(text: &str) -> Option<String> {
    loader_value(text, "default")
}

/// The `timeout` of a loader.conf: seconds, or systemd-boot's `menu-force`,
/// `menu-hidden` and `menu-disabled` (the last two start the default at once).
pub fn loader_timeout(text: &str) -> Option<u32> {
    match loader_value(text, "timeout")?.as_str() {
        "menu-force" => Some(TIMEOUT_NEVER),
        "menu-hidden" => Some(0),
        "menu-disabled" => Some(TIMEOUT_DISABLED),
        seconds => seconds.parse().ok().map(|s: u32| s.min(999)),
    }
}

/// The default entry, as systemd-boot picks it without EFI variables: the
/// first entry in BLS order whose id, with or without `.conf`, matches the
/// pattern, bootable or not; without a pattern or a match, the first bootable
/// entry.
pub fn default_entry(entries: &[Entry], pattern: Option<&str>) -> Option<usize> {
    pattern
        .and_then(|p| {
            entries
                .iter()
                .position(|e| glob_match(p, &e.id) || glob_match(p, &format!("{}.conf", e.id)))
        })
        .or_else(|| entries.iter().position(Entry::bootable))
}

fn fs_error<E>(path: &str, err: fatfs::Error<E>) -> String {
    match err {
        fatfs::Error::NotFound => format!("{}: missing", path),
        fatfs::Error::InvalidInput => format!("{}: invalid path", path),
        _ => format!("{}: read error", path),
    }
}

fn valid_path(path: &str) -> bool {
    path.starts_with('/')
        && path
            .split('/')
            .skip(1)
            .all(|p| !p.is_empty() && p != "." && p != "..")
}

/// Reads and checks every entry. `open(lba, blocks)` gives the disk from that
/// block on, bounded to `blocks` when it is `Some`; `devicetree` is the DTB
/// this board needs.
pub fn read_entries<IO, F>(open: F, devicetree: Wanted) -> Result<Listing, String>
where
    IO: ReadWriteSeek,
    IO::Error: core::fmt::Debug,
    F: Fn(u64, Option<u64>) -> IO,
{
    with_entries(open, devicetree, |_, listing| Ok(listing))
}

struct Partition {
    kind: Uuid,
    id: Uuid,
    /// First 4 KiB block on the disk. `None`: an LwVM partition stored in
    /// pieces, which only the kernel reads.
    first: Option<u64>,
    /// Partition length in 4 KiB blocks.
    blocks: u64,
}

/// Type, identity, first 4 KiB block and length of every partition: from the
/// GPT, or from the LwVM table Apple's 32-bit devices have in its place.
fn disk_partitions<IO, F>(open: &F) -> Result<Vec<Partition>, String>
where
    IO: ReadWriteSeek,
    IO::Error: core::fmt::Debug,
    F: Fn(u64, Option<u64>) -> IO,
{
    let mut found = Vec::new();
    if let Ok(mut table) = gpt::GPT::new(open(0, None)) {
        for i in 0..table.count().min(1024) {
            let part = table
                .index(i)
                .map_err(|_| "Partition table read error".to_string())?;
            let first = part.get_starting_lba();
            let blocks = part
                .get_ending_lba()
                .checked_sub(first)
                .and_then(|n| n.checked_add(1))
                .ok_or_else(|| "Partition table read error".to_string())?;
            found.push(Partition {
                kind: part.get_type_guid(),
                id: part.get_partition_guid(),
                first: Some(first),
                blocks,
            });
        }
        return Ok(found);
    }
    // Only the 32-bit devices have LwVM disks
    #[cfg(any(target_arch = "arm", test))]
    match lwvm::partitions(&mut open(0, None)) {
        Ok(Some(parts)) => {
            return Ok(parts
                .into_iter()
                .map(|p| Partition {
                    kind: p.kind,
                    id: p.id,
                    first: p.first_block,
                    blocks: p.blocks,
                })
                .collect())
        }
        Ok(None) => {}
        Err(()) => return Err("Partition table read error".to_string()),
    }
    Err("No GPT on this disk".to_string())
}

/// Opens the boot partition, reads and checks its entries in BLS order, picks
/// the default and hands the listing to `then` along with the partition's root
/// directory.
pub(crate) fn with_entries<IO, F, R>(
    open: F,
    devicetree: Wanted,
    then: impl FnOnce(&Dir<IO>, Listing) -> Result<R, String>,
) -> Result<R, String>
where
    IO: ReadWriteSeek,
    IO::Error: core::fmt::Debug,
    F: Fn(u64, Option<u64>) -> IO,
{
    with_entries_policy(open, devicetree, BUILD_POLICY, then)
}

fn with_entries_policy<IO, F, R>(
    open: F,
    devicetree: Wanted,
    policy: Policy,
    then: impl FnOnce(&Dir<IO>, Listing) -> Result<R, String>,
) -> Result<R, String>
where
    IO: ReadWriteSeek,
    IO::Error: core::fmt::Debug,
    F: Fn(u64, Option<u64>) -> IO,
{
    let mut boot = None;
    let mut boots = 0;
    let mut roots = Vec::new();
    let mut apple = false;
    for part in disk_partitions(&open)? {
        apple |= matches!(part.kind, APFS | HFS);
        if part.kind == XBOOTLDR {
            // m1n1 reads the boot partition, so it has to be one range
            if let Some(first) = part.first {
                boots += 1;
                boot = Some((first, part.blocks));
            }
        } else if policy.accepts_root(part.kind) {
            // The root is only named to the kernel, which reads it in pieces too
            roots.push(part.id);
        }
    }
    let boot = match (boots, boot) {
        (1, Some(partition)) => partition,
        _ => {
            return Err(format!(
                "Expected exactly one XBOOTLDR boot partition, found {}",
                boots
            ))
        }
    };

    let opts = FsOptions::new().update_accessed_date(false);
    let fs = FileSystem::new(open(boot.0, Some(boot.1)), opts)
        .map_err(|_| "Boot partition has no FAT file system".to_string())?;
    let root_dir = fs.root_dir();
    let (loader_conf, loader_problem) = match read_loader_conf(&root_dir) {
        Ok(text) => (text, None),
        Err(problem) => (String::new(), Some(problem)),
    };
    let mut listing = Listing {
        entries: Vec::new(),
        default: None,
        pattern: loader_default(&loader_conf),
        loader_problem,
        timeout: loader_timeout(&loader_conf),
        apple,
    };
    let dir = match root_dir.open_dir(ENTRIES_DIR) {
        Ok(dir) => dir,
        Err(fatfs::Error::NotFound) => return then(&root_dir, listing),
        Err(err) => return Err(fs_error(ENTRIES_DIR, err)),
    };

    let mut names = Vec::new();
    for item in dir.iter() {
        let item = item.map_err(|err| fs_error(ENTRIES_DIR, err))?;
        let name = item.file_name();
        if item.is_file() && !name.starts_with('.') && name.to_ascii_lowercase().ends_with(".conf")
        {
            names.push((name, item.len()));
        }
    }
    names.sort();

    let mut entries = Vec::new();
    for (name, size) in names.into_iter().take(MAX_ENTRIES) {
        // The suffix check is case-blind; the id keeps the name's case.
        let lower = name.to_ascii_lowercase();
        let id = &name[..entry_id(&lower).map_or(name.len() - 5, str::len)];
        let path = format!("{}/{}", ENTRIES_DIR, name);
        let text = if size > MAX_ENTRY_FILE {
            Err(format!("{}: too large", path))
        } else {
            read_file(&root_dir, &path, size as usize).and_then(|data| {
                String::from_utf8(data).map_err(|_| format!("{}: not UTF-8", path))
            })
        };
        let mut entry = match text {
            Ok(text) => {
                let mut entry = parse_entry(id, &text);
                entry.path = path.clone();
                entry
            }
            Err(problem) => {
                entries.push(Entry {
                    id: id.to_string(),
                    path,
                    keys: Vec::new(),
                    problems: vec![problem],
                });
                continue;
            }
        };
        check(&mut entry, &root_dir, &roots, devicetree, policy);
        entries.push(entry);
    }
    entries.sort_by(entry_cmp);
    listing.default = default_entry(&entries, listing.pattern.as_deref());
    listing.entries = entries;
    then(&root_dir, listing)
}

/// The text of loader.conf; empty if there is none.
fn read_loader_conf<IO: ReadWriteSeek>(dir: &Dir<IO>) -> Result<String, String> {
    let size = match dir.open_file(LOADER_CONF) {
        Ok(mut file) => file
            .seek(SeekFrom::End(0))
            .map_err(|_| format!("{}: read error", LOADER_CONF))?,
        Err(fatfs::Error::NotFound) => return Ok(String::new()),
        Err(err) => return Err(fs_error(LOADER_CONF, err)),
    };
    if size > MAX_ENTRY_FILE {
        return Err(format!("{}: too large", LOADER_CONF));
    }
    let data = read_file(dir, LOADER_CONF, size as usize)?;
    String::from_utf8(data).map_err(|_| format!("{}: not UTF-8", LOADER_CONF))
}

/// An entry's files in memory, as `P_BOOT_START` needs them.
pub struct Loaded {
    /// The kernel as stored: gzip, or an Image with room for its `image_size`
    /// at a `KERNEL_ALIGN` boundary.
    pub linux: (*mut u8, usize),
    /// All initrds, concatenated in entry order.
    pub initrd: (*mut u8, usize),
    pub devicetree: (*mut u8, usize),
    pub options: String,
    pub id: String,
    /// Exact `/loader/entries/*.conf` path selected from the FAT directory.
    pub entry_path: String,
}

pub const KERNEL_ALIGN: usize = 2 << 20;

fn read_into<IO: ReadWriteSeek>(dir: &Dir<IO>, path: &str, dst: &mut [u8]) -> Result<(), String> {
    let mut file = dir.open_file(path).map_err(|e| fs_error(path, e))?;
    file.read_exact(dst)
        .map_err(|_| format!("{}: read error", path))
}

pub const SPLASH_MAGIC: &[u8; 4] = b"OSPL";

/// Reads the entry's splash (`splash` next to its kernel): `OSPL`, width and
/// height as little-endian u32, then the pixels as b, g, r, 0.
pub(crate) fn read_splash<IO: ReadWriteSeek>(
    dir: &Dir<IO>,
    linux: &str,
) -> Result<(Vec<u8>, u32, u32), String> {
    let path = format!("{}/splash", linux.rsplit_once('/').map_or("", |(d, _)| d));
    let (size, head) = probe(dir, &path)?;
    let width = u32::from_le_bytes(head[4..8].try_into().unwrap());
    let height = u32::from_le_bytes(head[8..12].try_into().unwrap());
    if &head[..4] != SPLASH_MAGIC || size != 12 + width as u64 * height as u64 * 4 {
        return Err(format!("{}: not a splash", path));
    }
    let mut data = vec![0; size as usize];
    read_into(dir, &path, &mut data)?;
    data.drain(..12);
    Ok((data, width, height))
}

/// Whether these options keep Linux's console off the screen: `fbcon=map:9`, as
/// installs write it, or `quiet`. The kernel takes the last `map`
/// that isn't empty.
fn quiet(options: &str) -> bool {
    let words = || options.split_ascii_whitespace();
    let map = words()
        .filter_map(|word| word.strip_prefix("fbcon="))
        .flat_map(|value| value.split(','))
        .filter_map(|option| option.strip_prefix("map:"))
        .filter(|map| !map.is_empty())
        .last();
    map == Some("9") || words().any(|word| word == "quiet")
}

/// Checks the entries again and loads the bootable entry `id`, or the default
/// entry if `id` is `None`; the id it loaded is in `Loaded::id`. `alloc(size,
/// align)` gives memory that stays valid after this returns. If `paint` is
/// given, the entry's splash goes to it before anything else is loaded, unless
/// the entry shows its console on the screen; a missing or broken splash only
/// costs the picture.
pub fn load_entry<IO, F, A>(
    open: F,
    id: Option<&str>,
    devicetree: Wanted,
    mut alloc: A,
    paint: Option<&mut dyn FnMut(Result<(&[u8], u32, u32), String>)>,
) -> Result<Loaded, String>
where
    IO: ReadWriteSeek,
    IO::Error: core::fmt::Debug,
    F: Fn(u64, Option<u64>) -> IO,
    A: FnMut(usize, usize) -> *mut u8,
{
    with_entries(open, devicetree, |dir, listing| {
        let entry = match id {
            Some(id) => listing
                .entries
                .iter()
                .find(|e| e.id == id)
                .ok_or_else(|| format!("No boot entry {}", id))?,
            None => listing
                .default
                .map(|i| &listing.entries[i])
                .ok_or_else(|| "No default boot entry".to_string())?,
        };
        if let Some(problem) = entry.problems.first() {
            return Err(format!("{} is not bootable: {}", entry.id, problem));
        }
        let mut alloc_slice = |size: usize, align: usize| -> Result<&mut [u8], String> {
            let ptr = alloc(size.max(1), align);
            if ptr.is_null() {
                return Err(format!("Out of memory for {} bytes", size));
            }
            Ok(unsafe { core::slice::from_raw_parts_mut(ptr, size) })
        };

        let path = entry.get("linux").unwrap_or_default();
        if let Some(paint) = paint {
            if quiet(&entry.options()) {
                match read_splash(dir, path) {
                    Ok((pixels, width, height)) => paint(Ok((&pixels, width, height))),
                    Err(problem) => paint(Err(problem)),
                }
            } else {
                paint(Err("the console is on the screen".to_string()));
            }
        }
        let (size, head) = probe(dir, path)?;
        let size = size as usize;
        #[cfg(not(target_arch = "arm"))]
        let linux = if head[..2] == [0x1f, 0x8b] {
            alloc_slice(size, 64)?
        } else {
            let image_size = u64::from_le_bytes(head[16..24].try_into().unwrap()) as usize;
            &mut alloc_slice(size.max(image_size), KERNEL_ALIGN)?[..size]
        };
        // A zImage unpacks itself. The word behind it stays zero, so that its
        // decompressor does not take whatever follows for an appended tree.
        #[cfg(target_arch = "arm")]
        let linux = {
            let _ = (KERNEL_ALIGN, &head);
            let buf = alloc_slice(size + 8, 64)?;
            buf[size..].fill(0);
            &mut buf[..size]
        };
        read_into(dir, path, linux)?;
        let linux = (linux.as_mut_ptr(), size);

        let mut initrds = Vec::new();
        for path in entry.all("initrd") {
            initrds.push((path, probe(dir, path)?.0 as usize));
        }
        let total = initrds.iter().map(|(_, size)| size).sum();
        let initrd = alloc_slice(total, 4096)?;
        let mut at = 0;
        for (path, size) in initrds {
            read_into(dir, path, &mut initrd[at..at + size])?;
            at += size;
        }
        let initrd = (initrd.as_mut_ptr(), total);

        let path = entry.get("devicetree").unwrap_or_default();
        let size = probe(dir, path)?.0 as usize;
        let tree = alloc_slice(size, 8)?;
        read_into(dir, path, tree)?;

        Ok(Loaded {
            linux,
            initrd,
            devicetree: (tree.as_mut_ptr(), size),
            options: entry.options(),
            id: entry.id.clone(),
            entry_path: entry.path.clone(),
        })
    })
}

pub(crate) type Dir<'a, IO> =
    fatfs::Dir<'a, IO, fatfs::NullTimeProvider, fatfs::LossyOemCpConverter>;

fn read_file<IO: ReadWriteSeek>(dir: &Dir<IO>, path: &str, size: usize) -> Result<Vec<u8>, String> {
    let mut file = dir.open_file(path).map_err(|e| fs_error(path, e))?;
    let mut data = vec![0; size];
    file.read_exact(&mut data)
        .map_err(|_| format!("{}: read error", path))?;
    Ok(data)
}

/// Opens a file the entry names and returns its size and first bytes.
fn probe<IO: ReadWriteSeek>(dir: &Dir<IO>, path: &str) -> Result<(u64, [u8; 64]), String> {
    if !valid_path(path) {
        return Err(format!("{}: not an absolute path", path));
    }
    let mut file = dir.open_file(path).map_err(|e| fs_error(path, e))?;
    let size = file
        .seek(SeekFrom::End(0))
        .map_err(|_| format!("{}: read error", path))?;
    file.seek(SeekFrom::Start(0))
        .map_err(|_| format!("{}: read error", path))?;
    let mut head = [0u8; 64];
    let n = (size as usize).min(head.len());
    file.read_exact(&mut head[..n])
        .map_err(|_| format!("{}: read error", path))?;
    Ok((size, head))
}

fn check<IO: ReadWriteSeek>(
    entry: &mut Entry,
    dir: &Dir<IO>,
    roots: &[Uuid],
    devicetree: Wanted,
    policy: Policy,
) {
    let mut problems = Vec::new();
    if policy == Policy::Arm {
        if entry.path.as_bytes().len() > MAX_BOOT_EVIDENCE_PATH_BYTES {
            problems.push(format!(
                "entry path is longer than {} bytes",
                MAX_BOOT_EVIDENCE_PATH_BYTES
            ));
        }
        if entry.path.contains('\0') {
            problems.push("entry path contains NUL".to_string());
        }
    }
    let options = entry.options();
    if options.contains('\0') {
        problems.push("options contain NUL".to_string());
    }
    if policy == Policy::Arm && options.as_bytes().len() > MAX_ARM_COMMAND_LINE_BYTES {
        problems.push(format!(
            "options are longer than {} bytes",
            MAX_ARM_COMMAND_LINE_BYTES
        ));
    }
    for key in ["devicetree-overlay", "efi", "uki"] {
        if entry.get(key).is_some() {
            problems.push(format!("{} is not supported", key));
        }
    }
    let architecture = policy.architecture();
    if entry
        .get("architecture")
        .is_some_and(|a| !a.eq_ignore_ascii_case(architecture))
    {
        problems.push(format!("architecture is not {}", architecture));
    }
    for key in ["linux", "devicetree"] {
        if entry.all(key).count() != 1 {
            problems.push(format!("needs exactly one {}", key));
        }
    }
    if let Some(path) = entry.get("linux") {
        match probe(dir, path) {
            Ok((_, head)) => {
                if let Some(problem) = policy.kernel_problem(&head) {
                    problems.push(format!("{}: {}", path, problem));
                }
            }
            Err(problem) => problems.push(problem),
        }
    }
    if let Some(path) = entry.get("devicetree") {
        match probe(dir, path) {
            Ok((_, head)) if head[..4] == [0xd0, 0x0d, 0xfe, 0xed] => {}
            Ok(_) => problems.push(format!("{}: not a device tree", path)),
            Err(problem) => problems.push(problem),
        }
        let name = path.rsplit('/').next().unwrap_or(path);
        match devicetree {
            Wanted::File(wanted) if !name.eq_ignore_ascii_case(wanted) => {
                problems.push(format!("devicetree is not {}", wanted))
            }
            Wanted::Board(board)
                if !name
                    .to_ascii_lowercase()
                    .ends_with(&format!("-{}.dtb", board.to_ascii_lowercase())) =>
            {
                problems.push(format!("devicetree is not for this board ({})", board))
            }
            _ => {}
        }
    }
    for path in entry.all("initrd") {
        if let Err(problem) = probe(dir, path) {
            problems.push(problem);
        }
    }
    match entry.root() {
        None => problems.push("options lack root=PARTUUID=".to_string()),
        Some(root) if !roots.contains(&root) => problems.push(policy.root_problem().to_string()),
        Some(_) => {}
    }
    entry.problems = problems;
}

/// The keys BLS defines; only these are passed on, so an unknown key in an
/// entry file can't pose as one of the lines `render` adds.
const BLS_KEYS: &[&str] = &[
    "title",
    "version",
    "machine-id",
    "sort-key",
    "linux",
    "initrd",
    "efi",
    "options",
    "devicetree",
    "devicetree-overlay",
    "architecture",
    "uki",
];

/// The version of the text `render` writes, its first line.
pub const CONTRACT: u32 = 1;

/// The listing as text in BLS syntax, for the host: a `contract N` line, then
/// per entry an `entry ID` line, `default yes` for the default entry, its BLS
/// keys in file order, `root PARTUUID` if it has one and a `problem TEXT` line
/// per problem, then an empty line. If the disk itself can't be read, a single
/// `error TEXT` line.
pub fn render(listing: &Result<Listing, String>) -> String {
    let mut out = format!("contract {}\n", CONTRACT);
    match listing {
        Err(error) => {
            let _ = writeln!(out, "error {}", error);
        }
        Ok(listing) => {
            for (n, entry) in listing.entries.iter().enumerate() {
                let _ = writeln!(out, "entry {}", entry.id);
                if listing.default == Some(n) {
                    let _ = writeln!(out, "default yes");
                }
                for (key, value) in entry
                    .keys
                    .iter()
                    .filter(|(k, _)| BLS_KEYS.contains(&k.as_str()))
                {
                    let _ = writeln!(out, "{} {}", key, value);
                }
                if let Some(root) = entry.root() {
                    let _ = writeln!(out, "root {}", root);
                }
                for problem in &entry.problems {
                    let _ = writeln!(out, "problem {}", problem);
                }
                out.push('\n');
            }
        }
    }
    out
}

fn log(listing: &Result<Listing, String>) {
    match listing {
        Err(error) => println!("bls: {}", error),
        Ok(listing) => {
            println!("bls: {} entries", listing.entries.len());
            if let Some(problem) = &listing.loader_problem {
                println!("bls: ignoring loader.conf: {}", problem);
            } else if let Some(pattern) = &listing.pattern {
                println!("bls: loader.conf default {}", pattern);
            }
            for (n, entry) in listing.entries.iter().enumerate() {
                let title = entry.get("title").unwrap_or(&entry.id);
                let mark = if listing.default == Some(n) {
                    ", default"
                } else {
                    ""
                };
                match entry.problems.first() {
                    None => println!("bls: {}. {} ({}{})", n + 1, title, entry.id, mark),
                    Some(p) => println!(
                        "bls: {}. {} ({}{}): not bootable: {}",
                        n + 1,
                        title,
                        entry.id,
                        mark,
                        p
                    ),
                }
            }
        }
    }
}

/// The DTB to check entries against: the file name `devicetree` if it isn't
/// NULL, else the board m1n1 runs on.
pub(crate) unsafe fn wanted<'a>(devicetree: *const c_char) -> Wanted<'a> {
    let text = |p: *const c_char| unsafe { CStr::from_ptr(p) }.to_str().ok();
    if !devicetree.is_null() {
        return text(devicetree).map_or(Wanted::Any, Wanted::File);
    }
    let board = unsafe { bootmgr_board() };
    match board.is_null() {
        true => Wanted::Any,
        false => text(board).map_or(Wanted::Any, Wanted::Board),
    }
}

pub(crate) fn open_main_storage(lba: u64, blocks: Option<u64>) -> storage::MainStorage {
    match blocks {
        Some(blocks) => storage::MainStorage::bounded(lba, blocks),
        None => storage::MainStorage::new(lba),
    }
}

/// Lists the boot entries of main storage, which the caller has initialised.
/// `devicetree` may be NULL: then entries need a `*-BOARD.dtb` for this board. Returns the text of `render` (NUL-terminated,
/// `*size` without the NUL) or NULL; free it with `rust_free_boot_entries`.
#[no_mangle]
pub unsafe extern "C" fn rust_boot_entries(
    devicetree: *const c_char,
    size: *mut c_size_t,
) -> *mut c_void {
    let devicetree = unsafe { wanted(devicetree) };
    let listing = read_entries(open_main_storage, devicetree);
    log(&listing);
    let mut text = render(&listing).into_bytes();
    let len = text.len();
    text.push(0);
    unsafe { *size = len };
    text.leak().as_mut_ptr() as *mut c_void
}

#[repr(C)]
struct ChosenProperty {
    name: *const c_char,
    value: *mut c_char,
}

const BOOT_EVIDENCE_COUNT: usize = 7;
// Stable /chosen string properties for the installed-boot receipt. Counts and
// sizes use unsigned decimal text; the BLS ID is its entry file stem.
const BOOT_EVIDENCE_NAMES: [&[u8]; BOOT_EVIDENCE_COUNT] = [
    b"orchard,m1n1-bls-entry\0",
    b"orchard,m1n1-sftl-map-runs\0",
    b"orchard,m1n1-linux-bytes\0",
    b"orchard,m1n1-initrd-bytes\0",
    b"orchard,m1n1-devicetree-bytes\0",
    b"orchard,m1n1-bls-entry-path\0",
    b"orchard,m1n1-kernel-command-line\0",
];

fn c_string(value: &str) -> *mut c_char {
    let mut bytes = value.as_bytes().to_vec();
    bytes.push(0);
    bytes.leak().as_mut_ptr() as *mut c_char
}

fn boot_evidence(
    loaded: &Loaded,
    map_runs: u32,
    arm: bool,
) -> Result<[ChosenProperty; BOOT_EVIDENCE_COUNT], String> {
    if loaded.options.contains('\0')
        || (arm && (loaded.id.contains('\0') || loaded.entry_path.contains('\0')))
    {
        return Err("installed-boot evidence contains NUL".to_string());
    }
    if arm && loaded.id.as_bytes().len() > MAX_BOOT_EVIDENCE_PATH_BYTES {
        return Err(format!(
            "installed-boot entry ID is longer than {} bytes",
            MAX_BOOT_EVIDENCE_PATH_BYTES
        ));
    }
    if arm && loaded.entry_path.as_bytes().len() > MAX_BOOT_EVIDENCE_PATH_BYTES {
        return Err(format!(
            "installed-boot entry path is longer than {} bytes",
            MAX_BOOT_EVIDENCE_PATH_BYTES
        ));
    }
    if arm && loaded.options.as_bytes().len() > MAX_ARM_COMMAND_LINE_BYTES {
        return Err(format!(
            "installed-boot command line is longer than {} bytes",
            MAX_ARM_COMMAND_LINE_BYTES
        ));
    }
    let values = [
        loaded.id.clone(),
        map_runs.to_string(),
        loaded.linux.1.to_string(),
        loaded.initrd.1.to_string(),
        loaded.devicetree.1.to_string(),
        loaded.entry_path.clone(),
        loaded.options.clone(),
    ];
    Ok(core::array::from_fn(|i| ChosenProperty {
        name: BOOT_EVIDENCE_NAMES[i].as_ptr() as *const c_char,
        value: c_string(&values[i]),
    }))
}

#[repr(C)]
pub struct BootFiles {
    kernel: *mut c_void,
    kernel_size: c_size_t,
    initrd: *mut c_void,
    initrd_size: c_size_t,
    devicetree: *mut c_void,
    devicetree_size: c_size_t,
    options: *mut c_char,
    evidence: [ChosenProperty; BOOT_EVIDENCE_COUNT],
}

extern "C" {
    fn heapblock_alloc_aligned(size: c_size_t, align: c_size_t) -> *mut c_void;
    fn bootmgr_paint_splash(pixels: *const c_void, width: u32, height: u32);
    fn bootmgr_board() -> *const c_char;
}

/// Loads the bootable entry `id` of main storage, or the default entry if `id`
/// is NULL, which the caller has initialised, into heapblock memory, after
/// painting its splash with `bootmgr_paint_splash` if `splash` is set.
/// `devicetree` may be NULL, as for `rust_boot_entries`.
/// Returns 0, or -1 with the reason on the console.
#[no_mangle]
pub unsafe extern "C" fn rust_boot_entry_load(
    id: *const c_char,
    devicetree: *const c_char,
    splash: bool,
    map_runs: u32,
    files: *mut BootFiles,
) -> c_int {
    let id = match id.is_null() {
        true => None,
        false => match unsafe { CStr::from_ptr(id) }.to_str() {
            Ok(id) => Some(id),
            Err(_) => {
                println!("bls: the entry id is not UTF-8");
                return -1;
            }
        },
    };
    let devicetree = unsafe { wanted(devicetree) };
    let alloc = |size, align| unsafe { heapblock_alloc_aligned(size, align) as *mut u8 };
    let mut paint = |splash: Result<(&[u8], u32, u32), String>| match splash {
        Ok((pixels, width, height)) => unsafe {
            bootmgr_paint_splash(pixels.as_ptr() as *const c_void, width, height)
        },
        Err(problem) => println!("bls: no splash: {}", problem),
    };
    let paint: Option<&mut dyn FnMut(Result<(&[u8], u32, u32), String>)> =
        if splash { Some(&mut paint) } else { None };
    match load_entry(open_main_storage, id, devicetree, alloc, paint) {
        Err(error) => {
            println!("bls: {}", error);
            -1
        }
        Ok(loaded) => {
            println!(
                "bls: loaded {}: linux {} bytes, initrd {} bytes, devicetree {} bytes",
                loaded.id, loaded.linux.1, loaded.initrd.1, loaded.devicetree.1
            );
            let evidence = match boot_evidence(&loaded, map_runs, BUILD_POLICY == Policy::Arm) {
                Ok(evidence) => evidence,
                Err(problem) => {
                    println!("bls: {}", problem);
                    return -1;
                }
            };
            let mut options = loaded.options.into_bytes();
            options.push(0);
            unsafe {
                *files = BootFiles {
                    kernel: loaded.linux.0 as *mut c_void,
                    kernel_size: loaded.linux.1,
                    initrd: loaded.initrd.0 as *mut c_void,
                    initrd_size: loaded.initrd.1,
                    devicetree: loaded.devicetree.0 as *mut c_void,
                    devicetree_size: loaded.devicetree.1,
                    options: options.leak().as_mut_ptr() as *mut c_char,
                    evidence,
                };
            }
            0
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_free_boot_entries(data: *mut c_void, size: c_size_t) {
    if !data.is_null() {
        drop(unsafe { Vec::from_raw_parts(data as *mut u8, size + 1, size + 1) });
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use alloc::rc::Rc;
    use core::cell::RefCell;
    use fatfs::{FatType, FormatVolumeOptions, Write};

    pub(crate) const BLOCK: u64 = 4096;
    const BOOT_LBA: u64 = 16;
    const BOOT_BLOCKS: u64 = 10240; // 40 MiB: FAT32 with 512-byte clusters
    pub(crate) const ROOT: &str = "4d6c1a2b-0000-4000-8000-000000000001";

    #[test]
    fn boot_evidence_has_stable_chosen_names_and_decimal_values() {
        let loaded = Loaded {
            linux: (core::ptr::null_mut(), 7_654_321),
            initrd: (core::ptr::null_mut(), 123_456),
            devicetree: (core::ptr::null_mut(), 45_678),
            options: format!("root=PARTUUID={} rw quiet", ROOT),
            id: "orchard-armv7".to_string(),
            entry_path: "/loader/entries/orchard-armv7+3-1.conf".to_string(),
        };
        let properties = boot_evidence(&loaded, 265, true).unwrap();
        let command_line = format!("root=PARTUUID={} rw quiet", ROOT);
        let actual: Vec<(String, String)> = properties
            .iter()
            .map(|property| unsafe {
                (
                    CStr::from_ptr(property.name).to_str().unwrap().to_string(),
                    CStr::from_ptr(property.value).to_str().unwrap().to_string(),
                )
            })
            .collect();

        assert_eq!(
            actual,
            [
                ("orchard,m1n1-bls-entry", "orchard-armv7"),
                ("orchard,m1n1-sftl-map-runs", "265"),
                ("orchard,m1n1-linux-bytes", "7654321"),
                ("orchard,m1n1-initrd-bytes", "123456"),
                ("orchard,m1n1-devicetree-bytes", "45678"),
                (
                    "orchard,m1n1-bls-entry-path",
                    "/loader/entries/orchard-armv7+3-1.conf",
                ),
                ("orchard,m1n1-kernel-command-line", command_line.as_str(),),
            ]
            .map(|(name, value)| (name.to_string(), value.to_string()))
        );
    }

    #[test]
    fn boot_evidence_rejects_nul_and_obeys_arm_bounds() {
        let mut loaded = Loaded {
            linux: (core::ptr::null_mut(), 1),
            initrd: (core::ptr::null_mut(), 2),
            devicetree: (core::ptr::null_mut(), 3),
            options: "x".repeat(MAX_ARM_COMMAND_LINE_BYTES),
            id: "entry".to_string(),
            entry_path: "p".repeat(MAX_BOOT_EVIDENCE_PATH_BYTES),
        };
        assert!(boot_evidence(&loaded, 1, true).is_ok());

        loaded.options.push('x');
        assert_eq!(
            boot_evidence(&loaded, 1, true).err().as_deref(),
            Some("installed-boot command line is longer than 1023 bytes")
        );
        assert!(boot_evidence(&loaded, 1, false).is_ok());
        loaded.options = "ok\0hidden".to_string();
        assert_eq!(
            boot_evidence(&loaded, 1, true).err().as_deref(),
            Some("installed-boot evidence contains NUL")
        );
        assert_eq!(
            boot_evidence(&loaded, 1, false).err().as_deref(),
            Some("installed-boot evidence contains NUL")
        );
        loaded.options = "ok".to_string();
        loaded.entry_path.push('p');
        assert_eq!(
            boot_evidence(&loaded, 1, true).err().as_deref(),
            Some("installed-boot entry path is longer than 512 bytes")
        );
        assert!(boot_evidence(&loaded, 1, false).is_ok());
        loaded.entry_path = "path".to_string();
        loaded.id = "i".repeat(MAX_BOOT_EVIDENCE_PATH_BYTES + 1);
        assert_eq!(
            boot_evidence(&loaded, 1, true).err().as_deref(),
            Some("installed-boot entry ID is longer than 512 bytes")
        );
        assert!(boot_evidence(&loaded, 1, false).is_ok());
    }

    #[derive(Clone)]
    pub(crate) struct Mem {
        disk: Rc<RefCell<Vec<u8>>>,
        base: u64,
        limit: Option<u64>,
        pos: u64,
    }

    impl fatfs::IoBase for Mem {
        type Error = ();
    }
    impl fatfs::Read for Mem {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, ()> {
            let end = self
                .pos
                .checked_add(u64::try_from(buf.len()).map_err(|_| ())?)
                .ok_or(())?;
            if self.limit.map_or(false, |limit| end > limit) {
                return Err(());
            }
            let disk = self.disk.borrow();
            let at = (self.base + self.pos) as usize;
            let n = buf.len().min(disk.len().saturating_sub(at));
            buf[..n].copy_from_slice(&disk[at..at + n]);
            self.pos += n as u64;
            Ok(n)
        }
    }
    impl fatfs::Write for Mem {
        fn write(&mut self, buf: &[u8]) -> Result<usize, ()> {
            let end = self
                .pos
                .checked_add(u64::try_from(buf.len()).map_err(|_| ())?)
                .ok_or(())?;
            if self.limit.map_or(false, |limit| end > limit) {
                return Err(());
            }
            let mut disk = self.disk.borrow_mut();
            let at = (self.base + self.pos) as usize;
            let n = buf.len().min(disk.len().saturating_sub(at));
            disk[at..at + n].copy_from_slice(&buf[..n]);
            self.pos += n as u64;
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), ()> {
            Ok(())
        }
    }
    impl fatfs::Seek for Mem {
        fn seek(&mut self, from: SeekFrom) -> Result<u64, ()> {
            let pos = match from {
                SeekFrom::Start(n) => n,
                SeekFrom::Current(n) => self.pos.checked_add_signed(n).ok_or(())?,
                SeekFrom::End(n) => self.limit.ok_or(())?.checked_add_signed(n).ok_or(())?,
            };
            if self.limit.map_or(false, |limit| pos > limit) {
                return Err(());
            }
            self.pos = pos;
            Ok(self.pos)
        }
    }

    pub(crate) fn open_mem(disk: &Rc<RefCell<Vec<u8>>>, lba: u64, blocks: Option<u64>) -> Mem {
        Mem {
            disk: disk.clone(),
            base: lba * BLOCK,
            limit: blocks.map(|blocks| blocks.checked_mul(BLOCK).unwrap_or(0)),
            pos: 0,
        }
    }

    pub(crate) fn gpt_entry(
        disk: &mut [u8],
        index: usize,
        kind: Uuid,
        id: Uuid,
        first: u64,
        last: u64,
    ) {
        let at = 2 * BLOCK as usize + index * 128;
        disk[at..at + 16].copy_from_slice(&kind.to_bytes_le());
        disk[at + 16..at + 32].copy_from_slice(&id.to_bytes_le());
        disk[at + 32..at + 40].copy_from_slice(&first.to_le_bytes());
        disk[at + 40..at + 48].copy_from_slice(&last.to_le_bytes());
    }

    /// A disk with a GPT (XBOOTLDR + one arm64 root), a FAT32 boot partition and `files`.
    pub(crate) fn disk(files: &[(&str, &[u8])], extra_boot: bool) -> Rc<RefCell<Vec<u8>>> {
        let blocks = BOOT_LBA + BOOT_BLOCKS + 16;
        let mut raw = vec![0u8; (blocks * BLOCK) as usize];
        let hdr = BLOCK as usize;
        raw[hdr..hdr + 8].copy_from_slice(b"EFI PART");
        raw[hdr + 24..hdr + 32].copy_from_slice(&1u64.to_le_bytes());
        raw[hdr + 72..hdr + 80].copy_from_slice(&2u64.to_le_bytes());
        raw[hdr + 80..hdr + 84].copy_from_slice(&128u32.to_le_bytes());
        raw[hdr + 84..hdr + 88].copy_from_slice(&128u32.to_le_bytes());
        let boot_id = uuid!("11111111-2222-4333-8444-555555555555");
        gpt_entry(
            &mut raw,
            0,
            XBOOTLDR,
            boot_id,
            BOOT_LBA,
            BOOT_LBA + BOOT_BLOCKS - 1,
        );
        let root_lba = BOOT_LBA + BOOT_BLOCKS;
        gpt_entry(
            &mut raw,
            1,
            ROOT_ARM64,
            Uuid::parse_str(ROOT).unwrap(),
            root_lba,
            root_lba + 15,
        );
        if extra_boot {
            gpt_entry(&mut raw, 2, XBOOTLDR, boot_id, root_lba, root_lba + 15);
        }
        let disk = Rc::new(RefCell::new(raw));
        let part = Mem {
            disk: disk.clone(),
            base: BOOT_LBA * BLOCK,
            limit: Some(BOOT_BLOCKS * BLOCK),
            pos: 0,
        };
        {
            let mut fmt = part.clone();
            // fatfs formats into a slice of the disk; bound it to the partition.
            let opts = FormatVolumeOptions::new()
                .fat_type(FatType::Fat32)
                .bytes_per_cluster(512)
                .total_sectors((BOOT_BLOCKS * BLOCK / 512) as u32);
            fatfs::format_volume(&mut fmt, opts).unwrap();
        }
        let fs = FileSystem::new(part, FsOptions::new()).unwrap();
        for (path, data) in files {
            let mut dir = fs.root_dir();
            let parts: Vec<&str> = path.trim_matches('/').split('/').collect();
            for name in &parts[..parts.len() - 1] {
                dir = match dir.open_dir(name) {
                    Ok(d) => d,
                    Err(_) => dir.create_dir(name).unwrap(),
                };
            }
            let mut file = dir.create_file(parts[parts.len() - 1]).unwrap();
            file.write_all(data).unwrap();
        }
        drop(fs);
        disk
    }

    fn list(disk: &Rc<RefCell<Vec<u8>>>, dt: Wanted) -> Result<Listing, String> {
        read_entries(|lba, blocks| open_mem(disk, lba, blocks), dt)
    }

    fn list_policy(
        disk: &Rc<RefCell<Vec<u8>>>,
        dt: Wanted,
        policy: Policy,
    ) -> Result<Listing, String> {
        with_entries_policy(
            |lba, blocks| open_mem(disk, lba, blocks),
            dt,
            policy,
            |_, listing| Ok(listing),
        )
    }

    pub(crate) fn image() -> Vec<u8> {
        let mut img = vec![0u8; 128];
        img[56..60].copy_from_slice(b"ARM\x64");
        img
    }

    fn zimage() -> Vec<u8> {
        let mut image = vec![0u8; 128];
        image[36..40].copy_from_slice(&ZIMAGE_MAGIC);
        image
    }

    const DTB: &[u8] = &[0xd0, 0x0d, 0xfe, 0xed, 0, 0, 0, 0];

    pub(crate) fn entry_text(title: &str, version: &str) -> String {
        format!(
            "# Orchard\ntitle {}\nversion {}\nsort-key omarchy\nlinux /tok/{v}/linux\n\
             initrd /tok/{v}/initrd\ndevicetree /tok/{v}/t8010-j71b.dtb\n\
             options root=PARTUUID={} rw\noptions quiet\n",
            title,
            version,
            ROOT,
            v = version
        )
    }

    #[test]
    fn versions() {
        use Ordering::*;
        let cases = [
            ("6.18.2", "6.18.10", Less),
            ("6.18", "6.18.0", Less),
            ("1.0~rc1", "1.0", Less),
            ("1.0", "1.0^1", Less),
            ("1.0-1", "1.0.1", Less),
            ("007", "7", Equal),
            ("a", "1", Less),
            ("abc", "abcd", Less),
            ("6.18.2-orchard", "6.18.2-orchard", Equal),
            ("", "1", Less),
        ];
        for (a, b, want) in cases {
            assert_eq!(version_cmp(a, b), want, "{} vs {}", a, b);
            assert_eq!(version_cmp(b, a), want.reverse(), "{} vs {}", b, a);
        }
    }

    #[test]
    fn ids_and_parsing() {
        assert_eq!(entry_id("omarchy-6.18.conf"), Some("omarchy-6.18"));
        assert_eq!(entry_id("omarchy+3-1.conf"), Some("omarchy"));
        assert_eq!(entry_id("omarchy+3.conf"), Some("omarchy"));
        assert_eq!(entry_id("a+b.conf"), Some("a+b"));
        assert_eq!(entry_id("x.txt"), None);
        let e = parse_entry(
            "x",
            "title\tHello  World \r\n  options a=1\noptions b\nempty\n",
        );
        assert_eq!(e.get("title"), Some("Hello  World"));
        assert_eq!(e.options(), "a=1 b");
        assert_eq!(e.get("empty"), Some(""));
    }

    #[test]
    fn lists_and_checks() {
        let img = image();
        let a = entry_text("Omarchy", "6.18.2-orchard");
        let b = entry_text("Omarchy", "6.18.10-orchard");
        let broken = format!("title Broken\nproblem none\nroot x\nlinux /tok/6.18.2-orchard/initrd\nlinux /x\noptions root=PARTUUID=00000000-0000-4000-8000-000000000000\nefi /e\n");
        let files: Vec<(&str, &[u8])> = vec![
            (
                "/loader/entries/omarchy-4d6c1a2b-6.18.2-orchard.conf",
                a.as_bytes(),
            ),
            (
                "/loader/entries/omarchy-4d6c1a2b-6.18.10-orchard+2-1.conf",
                b.as_bytes(),
            ),
            ("/loader/entries/zz-broken.conf", broken.as_bytes()),
            ("/loader/entries/notes.txt", b"ignored"),
            ("/tok/6.18.2-orchard/linux", &img),
            ("/tok/6.18.2-orchard/initrd", b"070701"),
            ("/tok/6.18.2-orchard/t8010-j71b.dtb", DTB),
        ];
        let d = disk(&files, false);
        let listing = list(&d, Wanted::File("t8010-j71b.dtb")).unwrap();
        let ids: Vec<&str> = listing.entries.iter().map(|e| e.id.as_str()).collect();
        // sort-key entries first, newest version first; then the rest by id.
        assert_eq!(
            ids,
            [
                "omarchy-4d6c1a2b-6.18.10-orchard",
                "omarchy-4d6c1a2b-6.18.2-orchard",
                "zz-broken"
            ]
        );
        let [newer, good, broken] = &listing.entries[..] else {
            panic!()
        };
        assert!(good.bootable(), "{:?}", good.problems);
        assert_eq!(good.root(), Uuid::try_parse(ROOT).ok());
        assert_eq!(good.options(), format!("root=PARTUUID={} rw quiet", ROOT));
        assert!(
            newer.problems.iter().all(|p| p.ends_with(": missing")),
            "{:?}",
            newer.problems
        );
        assert_eq!(newer.problems.len(), 3);
        assert_eq!(
            broken.problems,
            [
                "efi is not supported",
                "needs exactly one linux",
                "needs exactly one devicetree",
                "/tok/6.18.2-orchard/initrd: not an arm64 Image",
                "root=PARTUUID is not an arm64 root partition on this disk",
            ]
        );

        let other = list(&d, Wanted::File("t8015-d22.dtb")).unwrap();
        let good = other
            .entries
            .iter()
            .find(|e| e.id.ends_with("6.18.2-orchard"))
            .unwrap();
        assert_eq!(good.problems, ["devicetree is not t8015-d22.dtb"]);

        let text = render(&Ok(listing));
        assert!(
            text.starts_with("contract 1\nentry omarchy-4d6c1a2b-6.18.10-orchard\ntitle Omarchy\n"),
            "{}",
            text
        );
        assert!(text.contains(&format!("\nroot {}\n", ROOT)));
        assert!(text.contains("\nproblem efi is not supported\n"));
        assert!(!text.contains("problem none") && !text.contains("\nroot x\n"));
        assert!(
            text.contains("\nentry omarchy-4d6c1a2b-6.18.2-orchard\ndefault yes\ntitle Omarchy\n")
        );
        assert_eq!(text.matches("default yes").count(), 1);
        assert!(text.ends_with("\n\n"));

        // Without a file name: any *-BOARD.dtb of the board m1n1 runs on.
        let board = list(&d, Wanted::Board("J71b")).unwrap();
        assert!(
            board.entries[1].bootable(),
            "{:?}",
            board.entries[1].problems
        );
        let board = list(&d, Wanted::Board("j71")).unwrap();
        assert_eq!(
            board.entries[1].problems,
            ["devicetree is not for this board (j71)"]
        );
    }

    #[test]
    fn loads_an_entry() {
        let mut img = image();
        img[16..24].copy_from_slice(&4096u64.to_le_bytes()); // image_size beyond the file
        let a = entry_text("Omarchy", "6.18.2-orchard").replace(
            "initrd /tok/6.18.2-orchard/initrd\n",
            "initrd /tok/6.18.2-orchard/initrd\ninitrd /tok/6.18.2-orchard/extra\n",
        );
        let files: Vec<(&str, &[u8])> = vec![
            ("/loader/entries/a+3-1.conf", a.as_bytes()),
            ("/loader/entries/bad.conf", b"title Bad\n"),
            ("/tok/6.18.2-orchard/linux", &img),
            ("/tok/6.18.2-orchard/initrd", b"070701"),
            ("/tok/6.18.2-orchard/extra", b"XYZ"),
            (
                "/tok/6.18.2-orchard/splash",
                b"OSPL\x02\0\0\0\x01\0\0\0\x01\x02\x03\0\x04\x05\x06\0",
            ),
            ("/tok/6.18.2-orchard/t8010-j71b.dtb", DTB),
        ];
        let d = disk(&files, false);
        let mut allocs = Vec::new();
        let alloc = |size: usize, align: usize| {
            let block = vec![0u8; size + align].leak();
            let at = block.as_ptr().align_offset(align);
            allocs.push((size, align));
            block[at..].as_mut_ptr()
        };
        let open = |lba, blocks| open_mem(&d, lba, blocks);
        let mut painted = Vec::new();
        let mut paint = |s: Result<(&[u8], u32, u32), String>| {
            let (p, w, h) = s.unwrap();
            painted.push((p.to_vec(), w, h))
        };
        let loaded = load_entry(
            open,
            Some("a"),
            Wanted::File("t8010-j71b.dtb"),
            alloc,
            Some(&mut paint),
        )
        .unwrap();
        assert_eq!(painted, [(vec![1, 2, 3, 0, 4, 5, 6, 0], 2, 1)]);
        let bytes =
            |(p, n): (*mut u8, usize)| unsafe { core::slice::from_raw_parts(p, n) }.to_vec();
        assert_eq!(bytes(loaded.linux), img);
        assert_eq!(loaded.linux.0 as usize % KERNEL_ALIGN, 0);
        assert_eq!(bytes(loaded.initrd), b"070701XYZ");
        assert_eq!(bytes(loaded.devicetree), DTB);
        assert_eq!(loaded.options, format!("root=PARTUUID={} rw quiet", ROOT));
        assert_eq!(loaded.entry_path, "/loader/entries/a+3-1.conf");
        assert_eq!(allocs[0], (4096, KERNEL_ALIGN));

        let open = |lba, blocks| open_mem(&d, lba, blocks);
        let err = load_entry(
            open,
            Some("bad"),
            Wanted::Any,
            |_, _| core::ptr::null_mut(),
            None,
        )
        .err()
        .unwrap();
        assert!(
            err.starts_with("bad is not bootable: needs exactly one linux"),
            "{}",
            err
        );
        let open = |lba, blocks| open_mem(&d, lba, blocks);
        let err = load_entry(
            open,
            Some("nope"),
            Wanted::Any,
            |_, _| core::ptr::null_mut(),
            None,
        )
        .err()
        .unwrap();
        assert_eq!(err, "No boot entry nope");
    }

    #[test]
    fn only_a_quiet_entry_paints_its_splash() {
        let img = image();
        // What installs write, and what people change it to
        for (options, painted) in [
            ("rw rootwait fbcon=map:9 vt.global_cursor_default=0", true),
            ("rw fbcon=map:9 fbcon=font:TER16x32", true),
            ("rw fbcon=font:TER16x32,map:9", true),
            ("rw quiet", true),
            ("rw", false),
            ("rw console=tty0 loglevel=7", false),
            ("rw fbcon=map:9 console=tty0 fbcon=map:0", false),
            ("rw fbcon=map:9 fbcon=map:", true),
            ("rw systemd.show_status=quiet", false),
        ] {
            let entry = entry_text("Omarchy", "7.4.0")
                .replace(" rw\noptions quiet\n", &format!(" {}\n", options));
            let files: Vec<(&str, &[u8])> = vec![
                ("/loader/entries/a.conf", entry.as_bytes()),
                ("/tok/7.4.0/linux", &img),
                ("/tok/7.4.0/initrd", b"070701"),
                (
                    "/tok/7.4.0/splash",
                    b"OSPL\x01\0\0\0\x01\0\0\0\x01\x02\x03\0",
                ),
                ("/tok/7.4.0/t8010-j71b.dtb", DTB),
            ];
            let d = disk(&files, false);
            let mut seen = Vec::new();
            let mut paint = |s: Result<(&[u8], u32, u32), String>| seen.push(s.is_ok());
            let loaded = load_entry(
                |lba, blocks| open_mem(&d, lba, blocks),
                Some("a"),
                Wanted::File("t8010-j71b.dtb"),
                |size, align| {
                    let block = vec![0u8; size + align].leak();
                    let at = block.as_ptr().align_offset(align);
                    block[at..].as_mut_ptr()
                },
                Some(&mut paint),
            )
            .unwrap();
            assert_eq!(seen, [painted], "{}", options);
            assert!(loaded.options.ends_with(options));
        }
    }

    #[test]
    fn globs() {
        let cases = [
            (
                "omarchy-4d6c1a2b-*",
                "omarchy-4d6c1a2b-6.18.2-orchard",
                true,
            ),
            (
                "omarchy-4d6c1a2b-*",
                "omarchy-4d6c1a2c-6.18.2-orchard",
                false,
            ),
            ("omarchy-4d6c1a2b-*", "omarchy-4d6c1a2b-", true),
            ("*", "", true),
            ("", "", true),
            ("", "a", false),
            ("a*b*c", "aXbYbZc", true),
            ("a*b*c", "aXbYbZ", false),
            ("a?c", "abc", true),
            ("a?c", "ac", false),
            ("OMARCHY-*", "omarchy-1", true),
            ("[a-c]x", "bx", true),
            ("[!a-c]x", "bx", false),
            ("[^a-c]x", "dx", true),
            ("[]]", "]", true),
            ("[a", "[a", true),
            ("a\\*", "a*", true),
            ("a\\*", "ab", false),
            ("*.conf", "x.conf", true),
        ];
        for (pattern, text, want) in cases {
            assert_eq!(glob_match(pattern, text), want, "{} vs {}", pattern, text);
        }
    }

    #[test]
    fn loader_conf() {
        assert_eq!(loader_default("timeout 3\n"), None);
        assert_eq!(
            loader_default("# default x\ndefault a-*\ntimeout 0\n\tdefault  \"b-*\" \r\n"),
            Some("b-*".to_string())
        );
        assert_eq!(loader_default("default a\ndefault\n"), None);
    }

    #[test]
    fn picks_the_default() {
        let img = image();
        let entry = |title: &str, version: &str, key: &str| {
            entry_text(title, version).replace("sort-key omarchy", &format!("sort-key {}", key))
        };
        let (a1, a2) = (entry("A", "6.18.2", "a"), entry("A", "6.18.3", "a"));
        let b = entry("B", "6.18.2", "b");
        let base: Vec<(&str, &[u8])> = vec![
            ("/loader/entries/a-1111-6.18.2.conf", a1.as_bytes()),
            ("/loader/entries/a-1111-6.18.3.conf", a2.as_bytes()),
            ("/loader/entries/b-2222-6.18.2.conf", b.as_bytes()),
            ("/tok/6.18.2/linux", &img),
            ("/tok/6.18.2/initrd", b"070701"),
            ("/tok/6.18.2/t8010-j71b.dtb", DTB),
        ];
        let pick = |conf: Option<&str>| {
            let mut files = base.clone();
            if let Some(conf) = conf {
                files.push(("/loader/loader.conf", conf.as_bytes()));
            }
            let listing = list(&disk(&files, false), Wanted::File("t8010-j71b.dtb")).unwrap();
            let default = listing.default.map(|i| listing.entries[i].id.clone());
            (default, render(&Ok(listing)))
        };
        // No loader.conf: the first bootable entry (a-1111-6.18.3 lacks its files).
        let (default, text) = pick(None);
        assert_eq!(default.as_deref(), Some("a-1111-6.18.2"));
        assert!(text.contains("\nentry a-1111-6.18.2\ndefault yes\n"));
        // A pattern picks the first match in BLS order, bootable or not.
        let (default, text) = pick(Some("timeout 3\ndefault a-1111-*\n"));
        assert_eq!(default.as_deref(), Some("a-1111-6.18.3"));
        assert!(text.starts_with("contract 1\nentry a-1111-6.18.3\ndefault yes\n"));
        let (default, _) = pick(Some("default b-2222-*.conf\n"));
        assert_eq!(default.as_deref(), Some("b-2222-6.18.2"));
        // No match: the first bootable entry.
        let (default, _) = pick(Some("default gone-*\n"));
        assert_eq!(default.as_deref(), Some("a-1111-6.18.2"));
        let mut bad = base.clone();
        bad.push(("/loader/loader.conf", b"default \xff\n"));
        let listing = list(&disk(&bad, false), Wanted::Any).unwrap();
        assert_eq!(listing.default, Some(1));
        assert_eq!(
            listing.loader_problem.as_deref(),
            Some("/loader/loader.conf: not UTF-8")
        );
        // Only the console hears of it; the text stays as hosts know it.
        assert!(!render(&Ok(listing)).contains("loader"));

        // Loading without an id loads the default; an unbootable default is refused.
        let files = {
            let mut files = base.clone();
            files.push(("/loader/loader.conf", b"default a-1111-*"));
            files
        };
        let d = disk(&files, false);
        let open = |lba, blocks| open_mem(&d, lba, blocks);
        let err = load_entry(open, None, Wanted::Any, |_, _| core::ptr::null_mut(), None)
            .err()
            .unwrap();
        assert!(
            err.starts_with("a-1111-6.18.3 is not bootable: "),
            "{}",
            err
        );
        let d = disk(&base, false);
        let open = |lba, blocks| open_mem(&d, lba, blocks);
        let alloc = |size: usize, align: usize| {
            let block = vec![0u8; size + align].leak();
            let at = block.as_ptr().align_offset(align);
            block[at..].as_mut_ptr()
        };
        let loaded = load_entry(open, None, Wanted::Any, alloc, None).unwrap();
        assert_eq!(loaded.id, "a-1111-6.18.2");
        let empty = disk(&[], false);
        let open = |lba, blocks| open_mem(&empty, lba, blocks);
        let err = load_entry(open, None, Wanted::Any, |_, _| core::ptr::null_mut(), None)
            .err()
            .unwrap();
        assert_eq!(err, "No default boot entry");
    }

    /// The same disk partitioned the way iOS does on the 32-bit devices: no
    /// GPT, an LwVM header naming the boot partition and a Linux root.
    fn lwvm_disk_with_root(
        files: &[(&str, &[u8])],
        scattered: bool,
        boot_blocks: u64,
        root_kind: Uuid,
    ) -> Rc<RefCell<Vec<u8>>> {
        let d = disk(files, false);
        {
            let mut raw = d.borrow_mut();
            let media = raw.len() as u64;
            let chunk = media.div_ceil(1024).next_power_of_two();
            assert_eq!(chunk, 16 * BLOCK);
            raw[BLOCK as usize..2 * BLOCK as usize].fill(0);
            let mut h = vec![0u8; BLOCK as usize];
            h[..16].copy_from_slice(&[
                0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a, 0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0,
                0xb9, 0x8b,
            ]);
            h[0x20..0x28].copy_from_slice(&media.to_le_bytes());
            h[0x28..0x2c].copy_from_slice(&2u32.to_le_bytes());
            let mut part = |index: usize, kind: Uuid, id: Uuid, blocks: u64| {
                let at = 0x200 + index * 0x80;
                h[at..at + 16].copy_from_slice(kind.as_bytes());
                h[at + 16..at + 32].copy_from_slice(id.as_bytes());
                h[at + 40..at + 48].copy_from_slice(&(blocks * BLOCK).to_le_bytes());
            };
            part(
                0,
                XBOOTLDR,
                uuid!("11111111-2222-4333-8444-555555555555"),
                boot_blocks,
            );
            part(1, root_kind, Uuid::parse_str(ROOT).unwrap(), 16);
            let boot_chunks = boot_blocks.div_ceil(16) as usize;
            for i in 0..1024usize {
                let entry: u16 = if i >= 1 && i <= boot_chunks {
                    (i - 1) as u16
                } else if i == boot_chunks + 1 {
                    1 << 12
                } else {
                    0xf000
                };
                h[0x800 + i * 2..0x802 + i * 2].copy_from_slice(&entry.to_le_bytes());
            }
            if scattered {
                // The boot partition's second chunk says it is its third
                h[0x804..0x806].copy_from_slice(&2u16.to_le_bytes());
            }
            let mut crc = !0u32;
            for byte in h.iter() {
                crc ^= *byte as u32;
                for _ in 0..8 {
                    crc = (crc >> 1) ^ (0xedb88320 & 0u32.wrapping_sub(crc & 1));
                }
            }
            h[0x2c..0x30].copy_from_slice(&(!crc).to_le_bytes());
            raw[..BLOCK as usize].copy_from_slice(&h);
        }
        d
    }

    fn lwvm_disk(
        files: &[(&str, &[u8])],
        scattered: bool,
        boot_blocks: u64,
    ) -> Rc<RefCell<Vec<u8>>> {
        lwvm_disk_with_root(files, scattered, boot_blocks, LINUX_DATA)
    }

    #[test]
    fn arm_policy_checks_bls_architecture_zimage_dtb_and_linux_data_root() {
        let entry = |architecture: &str, linux: &str, devicetree: &str| {
            format!(
                "title Test\narchitecture {}\nlinux {}\ndevicetree {}\n\
                 options root=PARTUUID={} rw\n",
                architecture, linux, devicetree, ROOT
            )
        };
        let good = entry("arm", "/arm/zImage", "/arm/t8010-p105.dtb");
        let bad_architecture = entry("aa64", "/arm/zImage", "/arm/t8010-p105.dtb");
        let bad_magic = entry("arm", "/arm/Image", "/arm/t8010-p105.dtb");
        let bad_dtb = entry("arm", "/arm/zImage", "/arm/t8010-p104.dtb");
        let too_long = format!(
            "title Test\narchitecture arm\nlinux /arm/zImage\n\
             devicetree /arm/t8010-p105.dtb\noptions root=PARTUUID={} {}\n",
            ROOT,
            "x".repeat(MAX_ARM_COMMAND_LINE_BYTES)
        );
        let nul_options = format!(
            "title Test\narchitecture arm\nlinux /arm/zImage\n\
             devicetree /arm/t8010-p105.dtb\noptions root=PARTUUID={} rw\0hidden\n",
            ROOT
        );
        let zimage = zimage();
        let image = vec![0u8; 128];
        let files: Vec<(&str, &[u8])> = vec![
            ("/loader/entries/good.conf", good.as_bytes()),
            (
                "/loader/entries/bad-architecture.conf",
                bad_architecture.as_bytes(),
            ),
            ("/loader/entries/bad-magic.conf", bad_magic.as_bytes()),
            ("/loader/entries/bad-dtb.conf", bad_dtb.as_bytes()),
            ("/loader/entries/too-long.conf", too_long.as_bytes()),
            ("/loader/entries/nul-options.conf", nul_options.as_bytes()),
            ("/arm/zImage", &zimage),
            ("/arm/Image", &image),
            ("/arm/t8010-p105.dtb", DTB),
            ("/arm/t8010-p104.dtb", DTB),
        ];

        let d = lwvm_disk(&files, false, BOOT_BLOCKS);
        let listing = list_policy(&d, Wanted::Board("p105"), Policy::Arm).unwrap();
        let get = |id: &str| listing.entries.iter().find(|entry| entry.id == id).unwrap();
        assert!(get("good").bootable(), "{:?}", get("good").problems);
        assert_eq!(get("good").root(), Uuid::try_parse(ROOT).ok());
        assert_eq!(
            get("bad-architecture").problems,
            ["architecture is not arm"]
        );
        assert_eq!(
            get("bad-magic").problems,
            ["/arm/Image: not a 32-bit zImage"]
        );
        assert_eq!(
            get("bad-dtb").problems,
            ["devicetree is not for this board (p105)"]
        );
        assert_eq!(
            get("too-long").problems,
            ["options are longer than 1023 bytes"]
        );
        assert_eq!(get("nul-options").problems, ["options contain NUL"]);

        let aa64 = list_policy(&d, Wanted::Board("p105"), Policy::Aa64).unwrap();
        let under_aa64 = aa64
            .entries
            .iter()
            .find(|entry| entry.id == "good")
            .unwrap();
        assert_eq!(
            under_aa64.problems,
            [
                "architecture is not aa64",
                "/arm/zImage: not an arm64 Image",
                "root=PARTUUID is not an arm64 root partition on this disk",
            ]
        );

        let wrong_root = lwvm_disk_with_root(
            &files,
            false,
            BOOT_BLOCKS,
            uuid!("11111111-1111-4111-8111-111111111111"),
        );
        let listing = list_policy(&wrong_root, Wanted::Board("p105"), Policy::Arm).unwrap();
        let good = listing
            .entries
            .iter()
            .find(|entry| entry.id == "good")
            .unwrap();
        assert_eq!(
            good.problems,
            ["root=PARTUUID is not an ARM root partition on this disk"]
        );
    }

    #[test]
    fn aa64_policy_accepts_entry_paths_beyond_arm_evidence_limit() {
        let text = format!(
            "title Test\narchitecture aa64\nlinux /arm/Image\n\
             devicetree /arm/t8010-p105.dtb\noptions root=PARTUUID={} rw\n",
            ROOT
        );
        let image = image();
        let files: Vec<(&str, &[u8])> = vec![("/arm/Image", &image), ("/arm/t8010-p105.dtb", DTB)];
        let d = disk(&files, false);
        let fs =
            FileSystem::new(open_mem(&d, BOOT_LBA, Some(BOOT_BLOCKS)), FsOptions::new()).unwrap();
        let mut entry = parse_entry(&"\u{754c}".repeat(180), &text);
        entry.path = format!("{}/{}.conf", ENTRIES_DIR, entry.id);
        assert!(entry.id.as_bytes().len() > MAX_BOOT_EVIDENCE_PATH_BYTES);
        check(
            &mut entry,
            &fs.root_dir(),
            &[Uuid::parse_str(ROOT).unwrap()],
            Wanted::Board("p105"),
            Policy::Aa64,
        );
        assert!(entry.bootable(), "{:?}", entry.problems);
    }

    #[test]
    fn lwvm_disks() {
        let img = zimage();
        let a = entry_text("Omarchy", "6.18.2-orchard");
        let files: Vec<(&str, &[u8])> = vec![
            (
                "/loader/entries/omarchy-4d6c1a2b-6.18.2-orchard.conf",
                a.as_bytes(),
            ),
            ("/tok/6.18.2-orchard/linux", &img),
            ("/tok/6.18.2-orchard/initrd", b"070701"),
            ("/tok/6.18.2-orchard/t8010-j71b.dtb", DTB),
        ];
        let d = lwvm_disk(&files, false, BOOT_BLOCKS);
        let listing = list_policy(&d, Wanted::File("t8010-j71b.dtb"), Policy::Arm).unwrap();
        let [good] = &listing.entries[..] else {
            panic!()
        };
        // The root is found by the identity its LwVM entry carries
        assert!(good.bootable(), "{:?}", good.problems);
        assert_eq!(good.root(), Uuid::try_parse(ROOT).ok());

        // A root iOS stored in pieces (the 16 GB iPad mini 1 after its Data
        // shrank) is no range m1n1 could read, and it need not be: its entry
        // still names it for the kernel.
        let pieces = lwvm_disk(&files, false, BOOT_BLOCKS);
        {
            let mut raw = pieces.borrow_mut();
            let boot_chunks = BOOT_BLOCKS.div_ceil(16) as usize;
            // Two more chunks of disk; the root's second chunk is the last
            // one, with a free chunk between it and the first
            let media = raw.len() as u64 + 32 * BLOCK;
            raw.resize(media as usize, 0);
            raw[0x20..0x28].copy_from_slice(&media.to_le_bytes());
            raw[0x200 + 0x80 + 40..0x200 + 0x80 + 48].copy_from_slice(&(32 * BLOCK).to_le_bytes());
            let at = 0x800 + (boot_chunks + 3) * 2;
            raw[at..at + 2].copy_from_slice(&((1u16 << 12) | 1).to_le_bytes());
            raw[0x2c..0x30].fill(0);
            let mut crc = !0u32;
            for byte in raw[..BLOCK as usize].iter() {
                crc ^= *byte as u32;
                for _ in 0..8 {
                    crc = (crc >> 1) ^ (0xedb88320 & 0u32.wrapping_sub(crc & 1));
                }
            }
            raw[0x2c..0x30].copy_from_slice(&(!crc).to_le_bytes());
        }
        let listing = list_policy(&pieces, Wanted::File("t8010-j71b.dtb"), Policy::Arm).unwrap();
        let [good] = &listing.entries[..] else {
            panic!()
        };
        assert!(good.bootable(), "{:?}", good.problems);
        assert_eq!(good.root(), Uuid::try_parse(ROOT).ok());

        // A boot partition scattered over the disk is not one range: not listed
        let scattered = lwvm_disk(&files, true, BOOT_BLOCKS);
        assert_eq!(
            list(&scattered, Wanted::Any).err().unwrap(),
            "Expected exactly one XBOOTLDR boot partition, found 0"
        );

        // The map and descriptor expose one contiguous chunk while the FAT
        // volume still describes the original 40 MiB partition. Its metadata
        // must not escape that LwVM range.
        let short = lwvm_disk(&[], false, 16);
        assert_eq!(
            list(&short, Wanted::Any).err().unwrap(),
            "/loader/entries: read error"
        );

        // A header that fails its checksum, with no good copy, is no table
        let damaged = lwvm_disk(&files, false, BOOT_BLOCKS);
        damaged.borrow_mut()[0x30] ^= 1;
        assert_eq!(
            list(&damaged, Wanted::Any).err().unwrap(),
            "No GPT on this disk"
        );
    }

    #[test]
    fn disk_errors() {
        let empty = disk(&[], false);
        assert!(list(&empty, Wanted::Any).unwrap().entries.is_empty());

        // The FAT boot sector still describes the full formatted volume, but
        // the partition table exposes only two 4 KiB blocks. FAT metadata
        // beyond that boundary must not be read from the following partition.
        let short = disk(&[], false);
        gpt_entry(
            &mut short.borrow_mut(),
            0,
            XBOOTLDR,
            uuid!("11111111-2222-4333-8444-555555555555"),
            BOOT_LBA,
            BOOT_LBA + 1,
        );
        assert_eq!(
            list(&short, Wanted::Any).err().unwrap(),
            "/loader/entries: read error"
        );

        let reversed = disk(&[], false);
        gpt_entry(
            &mut reversed.borrow_mut(),
            0,
            XBOOTLDR,
            uuid!("11111111-2222-4333-8444-555555555555"),
            BOOT_LBA,
            BOOT_LBA - 1,
        );
        assert_eq!(
            list(&reversed, Wanted::Any).err().unwrap(),
            "Partition table read error"
        );

        let two = disk(&[], true);
        let err = list(&two, Wanted::Any).err().unwrap();
        assert_eq!(err, "Expected exactly one XBOOTLDR boot partition, found 2");
        assert_eq!(
            render(&Err(err)),
            "contract 1\nerror Expected exactly one XBOOTLDR boot partition, found 2\n"
        );
        let blank = Rc::new(RefCell::new(vec![0u8; 64 * 1024]));
        assert_eq!(
            list(&blank, Wanted::Any).err().unwrap(),
            "No GPT on this disk"
        );
    }
}
