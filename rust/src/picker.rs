// SPDX-License-Identifier: MIT
//! The boot picker: one row per installed system, and iOS if it is still there.
//!
//! The volume keys choose, the power key starts, and the default starts by
//! itself after a few seconds unless something is chosen. On a device whose
//! touch screen is known (touch/), a tap starts a system, too. A system's logo
//! is its boot splash, scaled down, so a system needs nothing new to be listed.
//! This module holds the list, the logic and the drawing; the C side
//! (bootmgr.c) reads the keys and starts what was chosen.
#![deny(unsafe_op_in_unsafe_fn)]

use crate::bls::{self, Listing, Wanted};
#[cfg(not(test))]
use crate::println;
use crate::touch;
use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::ffi::{c_char, c_int, c_void, CStr};
use fatfs::ReadWriteSeek;
use fontdue::{Font, FontSettings};

static FONT: &[u8] = include_bytes!("../../font/bootpicker.ttf");
const APPLE_LOGO: char = '\u{f8ff}';

/// Seconds until the default starts, unless loader.conf's `timeout` says otherwise.
const TIMEOUT: u32 = 5;

const BACKGROUND: u32 = 0x000000;
const SELECTED: u32 = 0x262626;
const TEXT: u32 = 0xffffff;
const NAME_IDLE: u32 = 0xb4b4b4;
const MUTED: u32 = 0x8a8a8a;
const PROBLEM: u32 = 0xf7768e;

/// The largest touch program taken from the boot partition.
const TOUCH_FILE_MOST: usize = 1024 * 1024;

pub const KEY_UP: u32 = 1;
pub const KEY_DOWN: u32 = 2;
pub const KEY_START: u32 = 4;

/// Milliseconds a volume key is held before it repeats, and between repeats.
const REPEAT_DELAY: u64 = 500;
const REPEAT_EVERY: u64 = 150;

/// Sizes in points, `scale` pixels each, as in the design (boot-picker.pen).
#[derive(Clone, Copy)]
struct Layout {
    scale: usize,
    width: usize,
    height: usize,
    list_width: usize,
    row: usize,
    help: usize,
    mark_x: usize,
    mark: usize,
    /// The box a logo is fitted in: a freely shaped one, and a full square,
    /// which looks bigger at the same size.
    logo: usize,
    logo_square: usize,
    apple: usize,
    name_x: usize,
    end: usize,
    name_size: usize,
    small_size: usize,
}

impl Layout {
    /// `None` for a screen with no room for a list, such as a Touch Bar.
    fn new(width: usize, height: usize) -> Option<Layout> {
        let (short, long) = (width.min(height), width.max(height));
        if short < 600 {
            return None;
        }
        // Tablets are 4:3, or 1.43:1; the squarest phone (iPhone 4) is 3:2.
        if short * 100 >= long * 68 {
            return Some(Layout {
                scale: if short >= 1200 { 2 } else { 1 },
                width,
                height,
                list_width: 420,
                row: 76,
                help: 72,
                mark_x: 18,
                mark: 56,
                logo: 47,
                logo_square: 39,
                apple: 44,
                name_x: 94,
                end: 22,
                name_size: 24,
                small_size: 16,
            });
        }
        let scale = (short + 187) / 375;
        Some(Layout {
            scale,
            width,
            height,
            list_width: width / scale - 32,
            row: 58,
            help: 48,
            mark_x: 12,
            mark: 44,
            logo: 36,
            logo_square: 30,
            apple: 34,
            name_x: 70,
            end: 16,
            name_size: 18,
            small_size: 13,
        })
    }

    fn px(&self, points: usize) -> usize {
        points * self.scale
    }

    fn list_height(&self) -> usize {
        self.height - self.px(self.help)
    }
}

/// A logo as it looks on black, 0x00RRGGBB.
struct Logo {
    width: usize,
    height: usize,
    pixels: Vec<u32>,
}

fn channels(c: u32) -> [u32; 3] {
    [c >> 16 & 0xff, c >> 8 & 0xff, c & 0xff]
}

fn brightest(c: u32) -> u32 {
    let [r, g, b] = channels(c);
    r.max(g).max(b)
}

/// `color` over `under`, `alpha` of 255.
fn mix(under: u32, color: u32, alpha: u32) -> u32 {
    let (u, c) = (channels(under), channels(color));
    (0..3).fold(0, |out, i| {
        out << 8 | (c[i] * alpha + u[i] * (255 - alpha) + 127) / 255
    })
}

/// Trims a splash (b, g, r, 0 per pixel, on black) to its mark and scales that
/// down to `fit` pixels, or `fit_square` if it fills its corners.
fn logo_from_splash(
    pixels: &[u8],
    width: usize,
    height: usize,
    fit: usize,
    fit_square: usize,
) -> Option<Logo> {
    let at = |x: usize, y: usize| {
        let p = &pixels[(y * width + x) * 4..];
        (p[2] as u32) << 16 | (p[1] as u32) << 8 | p[0] as u32
    };
    let ink = |x: usize, y: usize| brightest(at(x, y)) > 8;
    let (mut x0, mut y0, mut x1, mut y1) = (width, height, 0, 0);
    for y in 0..height {
        for x in 0..width {
            if ink(x, y) {
                x0 = x0.min(x);
                y0 = y0.min(y);
                x1 = x1.max(x + 1);
                y1 = y1.max(y + 1);
            }
        }
    }
    if x0 >= x1 {
        return None;
    }
    let (w, h) = (x1 - x0, y1 - y0);
    // A corner counts as filled if there is ink within a sixteenth of it.
    let (cw, ch) = ((w / 16).max(1), (h / 16).max(1));
    let corners = [(x0, y0), (x1 - cw, y0), (x0, y1 - ch), (x1 - cw, y1 - ch)];
    let filled = corners
        .iter()
        .filter(|&&(cx, cy)| (cy..cy + ch).any(|y| (cx..cx + cw).any(|x| ink(x, y))))
        .count();
    let fit = if filled >= 3 { fit_square } else { fit };

    let long = w.max(h);
    let (out_w, out_h) = ((w * fit / long).max(1), (h * fit / long).max(1));
    let mut out = Vec::with_capacity(out_w * out_h);
    for oy in 0..out_h {
        let (sy0, sy1) = (oy * h / out_h, ((oy + 1) * h).div_ceil(out_h));
        for ox in 0..out_w {
            let (sx0, sx1) = (ox * w / out_w, ((ox + 1) * w).div_ceil(out_w));
            let mut sum = [0u32; 3];
            for y in sy0..sy1 {
                for x in sx0..sx1 {
                    let c = channels(at(x0 + x, y0 + y));
                    (0..3).for_each(|i| sum[i] += c[i]);
                }
            }
            let n = ((sy1 - sy0) * (sx1 - sx0)) as u32;
            out.push(sum.iter().fold(0, |v, s| v << 8 | (s + n / 2) / n));
        }
    }
    Some(Logo {
        width: out_w,
        height: out_h,
        pixels: out,
    })
}

struct Glyph {
    letter: char,
    size: usize,
    left: i32,
    /// Rows from the baseline up to the glyph's top
    top: i32,
    width: usize,
    height: usize,
    advance: f32,
    coverage: Vec<u8>,
}

/// The list's column of the screen.
struct Canvas {
    width: usize,
    height: usize,
    pixels: Vec<u32>,
}

impl Canvas {
    fn fill(&mut self, y: i32, height: usize, clip: usize, color: u32) {
        let from = y.max(0) as usize;
        let to = ((y + height as i32).max(0) as usize).min(clip);
        if from < to {
            self.pixels[from * self.width..to * self.width].fill(color);
        }
    }

    fn put(&mut self, x: i32, y: i32, clip: usize, color: impl Fn(u32) -> u32) {
        if x >= 0 && (x as usize) < self.width && y >= 0 && (y as usize) < clip {
            let p = &mut self.pixels[y as usize * self.width + x as usize];
            *p = color(*p);
        }
    }

    fn logo(&mut self, logo: &Logo, x: i32, y: i32, clip: usize) {
        for (i, &c) in logo.pixels.iter().enumerate() {
            let (dx, dy) = ((i % logo.width) as i32, (i / logo.width) as i32);
            // It was drawn on black: its brightness is how much it covers.
            let through = 255 - brightest(c);
            self.put(x + dx, y + dy, clip, |under| {
                let (u, c) = (channels(under), channels(c));
                (0..3).fold(0, |v, i| v << 8 | (c[i] + u[i] * through / 255).min(255))
            });
        }
    }
}

struct Type {
    font: Font,
    glyphs: Vec<Glyph>,
}

impl Type {
    fn new() -> Option<Type> {
        let font = Font::from_bytes(FONT, FontSettings::default()).ok()?;
        Some(Type {
            font,
            glyphs: Vec::new(),
        })
    }

    fn glyph(&mut self, letter: char, size: usize) -> &Glyph {
        let known = |g: &Glyph| g.letter == letter && g.size == size;
        let at = match self.glyphs.iter().position(known) {
            Some(at) => at,
            None => {
                let (m, coverage) = self.font.rasterize(letter, size as f32);
                self.glyphs.push(Glyph {
                    letter,
                    size,
                    left: m.xmin,
                    top: m.ymin + m.height as i32,
                    width: m.width,
                    height: m.height,
                    advance: m.advance_width,
                    coverage,
                });
                self.glyphs.len() - 1
            }
        };
        &self.glyphs[at]
    }

    fn width(&mut self, text: &str, size: usize) -> usize {
        text.chars()
            .map(|c| self.glyph(c, size).advance)
            .sum::<f32>() as usize
    }

    /// `text`, shortened to `room` pixels with an ellipsis.
    fn fit(&mut self, text: &str, size: usize, room: usize) -> String {
        if self.width(text, size) <= room {
            return text.to_string();
        }
        let mut out = text.to_string();
        while out.pop().is_some() {
            let short = format!("{}…", out.trim_end());
            if self.width(&short, size) <= room {
                return short;
            }
        }
        out
    }

    /// Draws `text` in a line whose top is at `y`.
    fn draw(
        &mut self,
        canvas: &mut Canvas,
        text: &str,
        (x, y): (usize, i32),
        size: usize,
        clip: usize,
        color: u32,
    ) {
        // The font's ascent is 0.984 em
        let baseline = y + (size * 984 / 1000) as i32;
        let mut pen = x as f32;
        for letter in text.chars() {
            let g = self.glyph(letter, size);
            let left = (pen + 0.5) as i32 + g.left;
            for (i, &alpha) in g.coverage.iter().enumerate() {
                if alpha != 0 {
                    let (dx, dy) = ((i % g.width) as i32, (i / g.width) as i32);
                    canvas.put(left + dx, baseline - g.top + dy, clip, |under| {
                        mix(under, color, alpha as u32)
                    });
                }
            }
            pen += g.advance;
        }
    }

    /// The Apple logo, `size` pixels high.
    fn apple(&mut self, size: usize) -> Logo {
        let g = self.glyph(APPLE_LOGO, size);
        Logo {
            width: g.width,
            height: g.height,
            pixels: g.coverage.iter().map(|&a| a as u32 * 0x010101).collect(),
        }
    }
}

/// The height of a line of text (the font's is 1.257 em).
fn line(size: usize) -> usize {
    (size * 1257 + 500) / 1000
}

struct Row {
    /// The boot entry; `None` for iOS.
    entry: Option<String>,
    name: String,
    logo: Option<Logo>,
    /// Why it can't start.
    problem: Option<&'static str>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    None,
    /// Start the selected system.
    Start,
    /// Restart the device, into iOS.
    Restart,
}

/// What the finger on the screen does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Finger {
    None,
    /// It came down on this row and is still there: lifting it starts it.
    On(usize),
    /// It came down elsewhere, or has left its row: it does nothing more.
    Lost,
}

pub struct Picker {
    layout: Layout,
    rows: Vec<Row>,
    selected: usize,
    /// The row that a key has moved the selection to: a long list turns around
    /// it. A touch doesn't move the rows under the finger.
    around: Option<usize>,
    /// The touch screen can be used.
    touch: bool,
    finger: Finger,
    /// The touch chip's program, if the boot partition has it.
    touch_file: Option<Vec<u8>>,
    /// When the default starts, in milliseconds, set by the first poll.
    deadline: Option<u64>,
    seconds: Option<u32>,
    /// The device's keys work, so there is something to explain.
    help: bool,
    keys: u32,
    sample: u32,
    repeat_at: u64,
    dirty: bool,
    shown_seconds: Option<u32>,
    text: Type,
    canvas: Canvas,
}

/// What an entry's row says when it can't start.
fn reason(entry: &bls::Entry) -> Option<&'static str> {
    let problem = entry.problems.first()?;
    let about = |path: &str| {
        problem
            .strip_prefix(path)
            .is_some_and(|rest| !path.is_empty() && rest.starts_with(": "))
    };
    let missing = problem.ends_with(": missing");
    let pick = |gone, damaged| Some(if missing { gone } else { damaged });
    if entry.get("linux").is_some_and(about) {
        pick("Kernel file missing", "Kernel file damaged")
    } else if entry.get("devicetree").is_some_and(about) {
        pick("Device file missing", "Device file damaged")
    } else if entry.all("initrd").any(about) {
        pick("Startup file missing", "Startup file damaged")
    } else if problem.starts_with("devicetree is not") || problem.starts_with("architecture") {
        Some("Made for another device")
    } else if problem.starts_with("root=") {
        Some("System partition missing")
    } else {
        Some("Boot entry damaged")
    }
}

/// The system an entry belongs to: the directory its kernel is in, one per
/// system (docs/boot-contract.md in orchard).
fn system(entry: &bls::Entry) -> &str {
    entry
        .get("linux")
        .and_then(|path| path.strip_prefix('/')?.split_once('/'))
        .map_or(&entry.id, |(token, _)| token)
}

/// One entry per system, by index: the default's system first, then in BLS
/// order. The default stands for its system, else the newest kernel does.
fn systems(listing: &Listing) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    for i in listing.default.into_iter().chain(0..listing.entries.len()) {
        let token = system(&listing.entries[i]);
        if !out.iter().any(|&j| system(&listing.entries[j]) == token) {
            out.push(i);
        }
    }
    out
}

/// What the caller knows before the picker opens.
#[derive(Clone, Copy, Default)]
pub struct Start {
    /// The device's keys can be read.
    pub keys: bool,
    /// A volume key is held: the person asks for the picker.
    pub held: bool,
    /// The default was started without the picker, and didn't load.
    pub failed: bool,
    /// The touch chip's program on the boot partition, if this device needs it.
    pub touch_file: Option<&'static str>,
}

/// Whether the picker opens, and the seconds until the default starts by
/// itself (`None`: it waits for a choice). Nobody has to configure anything:
/// with no `timeout` in loader.conf one Linux system starts at once, as on a
/// PC, and iOS next to it is a key away.
fn shown(
    timeout: Option<u32>,
    linux: usize,
    apple: bool,
    broken: bool,
    start: Start,
) -> Option<Option<u32>> {
    if linux == 0 || timeout == Some(bls::TIMEOUT_DISABLED) {
        return None;
    }
    if broken || start.failed {
        return Some(None);
    }
    if linux + (apple as usize) < 2 {
        return None;
    }
    if start.held {
        return Some(None);
    }
    match timeout {
        Some(0) => None,
        Some(bls::TIMEOUT_NEVER) => Some(None),
        Some(seconds) => Some(Some(seconds)),
        None => (linux > 1).then_some(Some(TIMEOUT)),
    }
}

impl Picker {
    /// Reads the systems on the disk. `None` if the picker has no reason to
    /// open: the caller then starts the default. `apple` is what this device's
    /// own system is called.
    pub fn open<IO, F>(
        open: F,
        devicetree: Wanted,
        (width, height): (usize, usize),
        apple: &str,
        start: Start,
    ) -> Result<Option<Picker>, String>
    where
        IO: ReadWriteSeek,
        IO::Error: core::fmt::Debug,
        F: Fn(u64, Option<u64>) -> IO,
    {
        let Some(layout) = Layout::new(width, height) else {
            return Ok(None);
        };
        let mut text = Type::new().ok_or("The picker's font is damaged")?;
        let opened = bls::with_entries(open, devicetree, |dir, listing| {
            let chosen = systems(&listing);
            let broken = chosen
                .first()
                .is_some_and(|&i| reason(&listing.entries[i]).is_some());
            let count = chosen.len();
            let Some(seconds) = shown(listing.timeout, count, listing.apple, broken, start) else {
                return Ok(None);
            };
            let mut rows = Vec::with_capacity(count + 1);
            for i in chosen {
                let entry = &listing.entries[i];
                let splash = bls::read_splash(dir, entry.get("linux").unwrap_or_default());
                let logo = splash.ok().and_then(|(pixels, w, h)| {
                    let (fit, square) = (layout.px(layout.logo), layout.px(layout.logo_square));
                    logo_from_splash(&pixels, w as usize, h as usize, fit, square)
                });
                rows.push(Row {
                    entry: Some(entry.id.clone()),
                    name: entry.get("title").unwrap_or(&entry.id).to_string(),
                    logo,
                    problem: reason(entry),
                });
            }
            if listing.apple {
                rows.push(Row {
                    entry: None,
                    name: apple.to_string(),
                    logo: Some(text.apple(layout.px(layout.apple))),
                    problem: None,
                });
            }
            let touch_file = start.touch_file.and_then(|path| {
                bls::read_whole(dir, path, TOUCH_FILE_MOST)
                    .map_err(|problem| println!("picker: no touch: {}", problem))
                    .ok()
            });
            Ok(Some((rows, seconds, touch_file)))
        })?;
        let Some((rows, seconds, touch_file)) = opened else {
            return Ok(None);
        };
        let column = layout.px(layout.list_width);
        let mut picker = Picker {
            layout,
            rows,
            selected: 0,
            around: None,
            touch: false,
            // A finger that is there from the start counts once lifted
            finger: Finger::Lost,
            touch_file,
            deadline: None,
            seconds,
            help: start.keys,
            // A key held since before (DFU mode takes two) counts once released.
            keys: !0,
            sample: !0,
            repeat_at: u64::MAX,
            dirty: true,
            shown_seconds: None,
            text,
            canvas: Canvas {
                width: column,
                height,
                pixels: vec![BACKGROUND; column * height],
            },
        };
        if start.failed {
            picker.failed();
        }
        Ok(Some(picker))
    }

    /// The entry to start; `None` for iOS.
    pub fn entry(&self) -> Option<&str> {
        self.rows[self.selected].entry.as_deref()
    }

    pub fn counting(&self) -> bool {
        self.seconds.is_some()
    }

    /// The chosen system didn't start.
    pub fn failed(&mut self) {
        self.rows[self.selected].problem = Some("Couldn't be started");
        self.dirty = true;
    }

    fn select(&mut self, row: usize) {
        self.selected = row;
        self.seconds = None;
        self.dirty = true;
    }

    fn choose(&mut self, step: usize) {
        self.select((self.selected + step) % self.rows.len());
        self.around = Some(self.selected);
    }

    /// Whether the touch screen can be used.
    pub fn set_touch(&mut self, ready: bool) {
        self.dirty |= self.touch != ready;
        self.touch = ready;
        if !ready {
            self.finger = Finger::Lost;
        }
    }

    /// One look at the finger: the pixel under it, if there is one. A row is
    /// selected as soon as it is touched, and starts when the finger leaves
    /// the glass without having left the row. A finger that misses the rows
    /// stops the countdown, too: somebody is there to choose.
    pub fn touch(&mut self, at: Option<(usize, usize)>) -> Action {
        let row = at.and_then(|at| self.row_at(at));
        let (before, touching) = (self.finger, at.is_some());
        self.finger = match (before, row) {
            _ if !touching => Finger::None,
            (Finger::None, Some(row)) => {
                self.select(row);
                Finger::On(row)
            }
            (Finger::None, None) => {
                self.dirty |= self.seconds.take().is_some();
                Finger::Lost
            }
            (Finger::On(old), Some(row)) if old == row => before,
            _ => Finger::Lost,
        };
        match before {
            Finger::On(row) if !touching && row == self.selected => self.start(),
            _ => Action::None,
        }
    }

    fn row_at(&self, (x, y): (usize, usize)) -> Option<usize> {
        let l = self.layout;
        let left = (l.width - self.canvas.width) / 2;
        if y >= l.list_height() || !(left..left + self.canvas.width).contains(&x) {
            return None;
        }
        let under = |top: i32| (top..top + l.px(l.row) as i32).contains(&(y as i32));
        self.places().iter().find(|p| under(p.1)).map(|p| p.0)
    }

    /// The rows on the screen, and where their tops are.
    fn places(&self) -> Vec<(usize, i32)> {
        let l = self.layout;
        let (area, row) = (l.list_height(), l.px(l.row));
        let count = self.rows.len();
        if count * row <= area {
            let top = (area - count * row) / 2;
            return (0..count).map(|i| (i, (top + i * row) as i32)).collect();
        }
        let Some(around) = self.around else {
            // A long list opens with the default at the top
            let tops = (l.px(16)..area).step_by(row).map(|y| y as i32);
            return (0..count).zip(tops).collect();
        };
        // and then turns around the selection.
        let middle = (area - row) as i32 / 2;
        let before = (middle as usize).div_ceil(row);
        (0..=2 * before)
            .map(|k| {
                let i = (around + k + count * before - before) % count;
                (i, middle + (k as i32 - before as i32) * row as i32)
            })
            .collect()
    }

    fn start(&mut self) -> Action {
        if self.rows[self.selected].problem.is_some() {
            return Action::None;
        }
        self.seconds = None;
        match self.entry() {
            Some(_) => Action::Start,
            None => Action::Restart,
        }
    }

    /// One look at the keys (`KEY_*` bits), every few milliseconds.
    pub fn poll(&mut self, now: u64, sample: u32) -> Action {
        // Two equal samples in a row are a key that has stopped bouncing.
        let stable = if sample == self.sample {
            sample
        } else {
            self.keys
        };
        self.sample = sample;
        let pressed = stable & !self.keys;
        self.keys = stable;

        let up = self.rows.len() - 1;
        for (key, step) in [(KEY_UP, up), (KEY_DOWN, 1)] {
            if pressed & key != 0 {
                self.choose(step);
                self.repeat_at = now + REPEAT_DELAY;
            } else if stable & key != 0 && now >= self.repeat_at {
                self.choose(step);
                self.repeat_at = now + REPEAT_EVERY;
            }
        }
        if stable & (KEY_UP | KEY_DOWN) == 0 {
            self.repeat_at = u64::MAX;
        }

        let mut start = pressed & KEY_START != 0;
        if let Some(seconds) = self.seconds {
            let deadline = *self.deadline.get_or_insert(now + seconds as u64 * 1000);
            let left = deadline.saturating_sub(now).div_ceil(1000) as u32;
            if self.shown_seconds != Some(left) {
                self.shown_seconds = Some(left);
                self.dirty = true;
            }
            start |= left == 0;
        }
        if start {
            self.start()
        } else {
            Action::None
        }
    }

    /// The column to paint, if it changed: its left edge, width and pixels.
    pub fn draw(&mut self) -> Option<(usize, usize, &[u32])> {
        if !core::mem::take(&mut self.dirty) {
            return None;
        }
        let l = self.layout;
        self.canvas.pixels.fill(BACKGROUND);
        for (i, y) in self.places() {
            self.draw_row(i, y);
        }

        if self.help || self.touch {
            let keys = self.help_text();
            let size = l.px(l.small_size);
            let x = self
                .canvas
                .width
                .saturating_sub(self.text.width(keys, size))
                / 2;
            let y = l.list_height() + (l.px(l.help) - line(size)) / 2;
            let clip = self.canvas.height;
            self.text
                .draw(&mut self.canvas, keys, (x, y as i32), size, clip, MUTED);
        }
        let left = (l.width - self.canvas.width) / 2;
        Some((left, self.canvas.width, &self.canvas.pixels))
    }

    fn help_text(&self) -> &'static str {
        match (self.touch, self.rows[self.selected].problem) {
            (true, _) => "Tap a system, or use the buttons",
            (false, None) => "Volume: choose   Power: start",
            (false, Some(_)) => "Volume: choose",
        }
    }

    fn draw_row(&mut self, i: usize, y: i32) {
        let l = self.layout;
        let (clip, height) = (l.list_height(), l.px(l.row));
        let selected = i == self.selected;
        let row = &self.rows[i];
        if selected {
            self.canvas.fill(y, height, clip, SELECTED);
        }
        if let Some(logo) = &row.logo {
            let x = l.px(l.mark_x) + l.px(l.mark).saturating_sub(logo.width) / 2;
            let top = y + (height.saturating_sub(logo.height) / 2) as i32;
            self.canvas.logo(logo, x as i32, top, clip);
        }

        let (name_size, small) = (l.px(l.name_size), l.px(l.small_size));
        let end = self.canvas.width - l.px(l.end);
        let mut room = end - l.px(l.name_x);
        let seconds = self
            .shown_seconds
            .filter(|_| selected && self.seconds.is_some());
        let line_y = y + (height - line(name_size)) as i32 / 2;
        if let Some(seconds) = seconds {
            let text = seconds.to_string();
            let width = self.text.width(&text, name_size);
            let at = (end - width, line_y);
            self.text
                .draw(&mut self.canvas, &text, at, name_size, clip, TEXT);
            room -= width + l.px(14);
        }
        let name = self.text.fit(&row.name, name_size, room);
        let color = if selected { TEXT } else { NAME_IDLE };
        let x = l.px(l.name_x);
        match row.problem {
            None => self
                .text
                .draw(&mut self.canvas, &name, (x, line_y), name_size, clip, color),
            Some(problem) => {
                let gap = l.px(2);
                let y = y + (height - line(name_size) - gap - line(small)) as i32 / 2;
                self.text
                    .draw(&mut self.canvas, &name, (x, y), name_size, clip, color);
                let y = y + (line(name_size) + gap) as i32;
                self.text
                    .draw(&mut self.canvas, problem, (x, y), small, clip, PROBLEM);
            }
        }
    }
}

extern "C" {
    fn bootmgr_paint_picker(x: u32, width: u32, height: u32, pixels: *const c_void);
}

/// The picker and, if the device has one we know, its touch screen.
pub struct Open {
    picker: Picker,
    touch: touch::Screen,
}

/// Opens the picker on main storage, which the caller has initialised. `apple`
/// is the name of the device's own system; the rest is `Start`. Returns NULL if
/// the picker has no reason to open.
#[no_mangle]
pub unsafe extern "C" fn rust_picker_open(
    width: u32,
    height: u32,
    apple: *const c_char,
    keys: bool,
    held: bool,
    failed: bool,
) -> *mut Open {
    let apple = unsafe { CStr::from_ptr(apple) }.to_str().unwrap_or("iOS");
    let devicetree = unsafe { bls::wanted(core::ptr::null()) };
    let screen = (width as usize, height as usize);
    let start = Start {
        keys,
        held,
        failed,
        touch_file: touch::file(),
    };
    match Picker::open(bls::open_main_storage, devicetree, screen, apple, start) {
        Ok(Some(mut picker)) => {
            let touch = touch::Screen::new(picker.touch_file.take(), screen);
            Box::into_raw(Box::new(Open { picker, touch }))
        }
        Ok(None) => core::ptr::null_mut(),
        Err(problem) => {
            println!("picker: {}", problem);
            core::ptr::null_mut()
        }
    }
}

/// Handles the keys and touches and paints what changed. Returns 0, 1 to start the entry
/// `rust_picker_entry` names, or 2 to restart into iOS.
#[no_mangle]
pub unsafe extern "C" fn rust_picker_poll(open: *mut Open, now: u64, keys: u32) -> c_int {
    let Open { picker, touch } = unsafe { &mut *open };
    let finger = touch.poll();
    picker.set_touch(touch.ready());
    let mut action = picker.poll(now, keys);
    if action == Action::None && touch.ready() {
        action = picker.touch(finger);
    }
    if action != Action::None {
        // Linux and iOS expect the chip without power
        touch.shutdown();
    }
    let height = picker.canvas.height as u32;
    if let Some((x, width, pixels)) = picker.draw() {
        let pixels = pixels.as_ptr() as *const c_void;
        unsafe { bootmgr_paint_picker(x as u32, width as u32, height, pixels) };
    }
    match action {
        Action::None => 0,
        Action::Start => 1,
        Action::Restart => 2,
    }
}

/// Whether the default is about to start by itself.
#[no_mangle]
pub unsafe extern "C" fn rust_picker_counting(open: *const Open) -> bool {
    unsafe { &*open }.picker.counting()
}

/// Copies the selected entry's id into `id`; false if it doesn't fit.
#[no_mangle]
pub unsafe extern "C" fn rust_picker_entry(open: *const Open, id: *mut u8, size: usize) -> bool {
    let picker = &unsafe { &*open }.picker;
    let entry = picker.entry().unwrap_or_default().as_bytes();
    if entry.is_empty() || entry.len() >= size {
        return false;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(entry.as_ptr(), id, entry.len());
        *id.add(entry.len()) = 0;
    }
    true
}

#[no_mangle]
pub unsafe extern "C" fn rust_picker_failed(open: *mut Open) {
    let open = unsafe { &mut *open };
    open.picker.failed();
    open.touch.restart();
}

#[no_mangle]
pub unsafe extern "C" fn rust_picker_free(open: *mut Open) {
    drop(unsafe { Box::from_raw(open) });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bls::tests::{disk, entry_text, gpt_entry, image, open_mem, BLOCK, ROOT};
    use alloc::rc::Rc;
    use core::cell::RefCell;
    use uuid::uuid;

    const DTB: &[u8] = &[0xd0, 0x0d, 0xfe, 0xed, 0, 0, 0, 0];
    const IPOD: (usize, usize) = (640, 1136);
    const IPAD: (usize, usize) = (1536, 2048);

    /// An OSPL splash: a `mark` pixels wide square on black.
    fn square(size: u32, mark: u32) -> Vec<u8> {
        let mut out = b"OSPL".to_vec();
        out.extend(size.to_le_bytes());
        out.extend(size.to_le_bytes());
        let inside = |v: u32| v.abs_diff(size / 2) < mark / 2;
        for y in 0..size {
            for x in 0..size {
                let on = inside(x) && inside(y);
                out.extend(if on { [0x6a, 0xce, 0x9e, 0] } else { [0; 4] });
            }
        }
        out
    }

    struct System {
        title: &'static str,
        splash: Vec<u8>,
        kernel: bool,
    }

    fn installed(title: &'static str) -> System {
        System {
            title,
            splash: square(64, 40),
            kernel: true,
        }
    }

    /// A disk with `systems`, two kernels each, in BLS order as given.
    fn systems_disk(systems: &[System], conf: &str, ios: bool) -> Rc<RefCell<Vec<u8>>> {
        let mut files: Vec<(String, Vec<u8>)> = Vec::new();
        for (n, system) in systems.iter().enumerate() {
            for version in ["7.3.0", "7.4.0"] {
                let token = format!("s{:02}", n);
                let text = entry_text(system.title, version)
                    .replace("/tok/", &format!("/{}/", token))
                    .replace("sort-key omarchy", &format!("sort-key {}", token));
                let entry = format!("/loader/entries/{}-{}.conf", token, version);
                files.push((entry, text.into_bytes()));
                let dir = format!("/{}/{}", token, version);
                if system.kernel {
                    files.push((format!("{}/linux", dir), image()));
                }
                files.push((format!("{}/initrd", dir), b"070701".to_vec()));
                files.push((format!("{}/t8010-j71b.dtb", dir), DTB.to_vec()));
                if version == "7.4.0" {
                    files.push((format!("{}/splash", dir), system.splash.clone()));
                }
            }
        }
        files.push(("/loader/loader.conf".to_string(), conf.as_bytes().to_vec()));
        let files: Vec<(&str, &[u8])> = files.iter().map(|(p, d)| (&p[..], &d[..])).collect();
        let disk = disk(&files, false);
        if ios {
            let id = uuid!("99999999-2222-4333-8444-555555555555");
            gpt_entry(&mut disk.borrow_mut(), 3, bls::APFS, id, 8, 15);
        }
        disk
    }

    fn open(disk: &Rc<RefCell<Vec<u8>>>, screen: (usize, usize), apple: &str) -> Option<Picker> {
        open_as(disk, screen, apple, false, false)
    }

    fn open_as(
        disk: &Rc<RefCell<Vec<u8>>>,
        screen: (usize, usize),
        apple: &str,
        held: bool,
        failed: bool,
    ) -> Option<Picker> {
        assert!(ROOT.len() == 36 && BLOCK == 4096);
        let open = |lba, blocks| open_mem(disk, lba, blocks);
        let start = Start {
            keys: true,
            held,
            failed,
            touch_file: Some("/apple/touch.z2fw"),
        };
        Picker::open(open, Wanted::Board("j71b"), screen, apple, start).unwrap()
    }

    fn names(picker: &Picker) -> Vec<&str> {
        picker.rows.iter().map(|r| r.name.as_str()).collect()
    }

    /// Presses and releases `key` at `now`; the action of the press.
    fn press(picker: &mut Picker, now: u64, key: u32) -> Action {
        for sample in [0, 0, key] {
            assert_eq!(picker.poll(now, sample), Action::None);
        }
        let action = picker.poll(now, key);
        picker.poll(now, 0);
        picker.poll(now, 0);
        action
    }

    #[test]
    fn lists_one_row_per_system_the_default_first_and_ios_last() {
        let systems = [installed("Debian"), installed("Omarchy A")];
        let disk = systems_disk(&systems, "default s01-*\n", true);
        let picker = open(&disk, IPOD, "iOS").unwrap();
        assert_eq!(names(&picker), ["Omarchy A", "Debian", "iOS"]);
        // The newest kernel stands for its system, unless the default is older.
        assert_eq!(picker.entry(), Some("s01-7.4.0"));
        let disk = systems_disk(&systems, "default s01-7.3.0\n", true);
        let picker = open(&disk, IPOD, "iOS").unwrap();
        assert_eq!(picker.entry(), Some("s01-7.3.0"));
        assert_eq!(names(&picker), ["Omarchy A", "Debian", "iOS"]);
    }

    /// What people get who never touched loader.conf: installs write only
    /// its `default` line.
    #[test]
    fn opens_only_with_a_reason_by_default() {
        let conf = "default s00-*\n";
        let one = [installed("Omarchy A")];
        let two = [installed("Omarchy A"), installed("Debian")];
        let plain = |disk: &_| open(disk, IPOD, "iOS");
        let held = |disk: &_| open_as(disk, IPOD, "iOS", true, false);
        let failed = |disk: &_| open_as(disk, IPOD, "iOS", false, true);

        // One Linux system starts at once, with iOS or without, also with no
        // loader.conf settings at all
        for conf in [conf, ""] {
            assert!(plain(&systems_disk(&one, conf, true)).is_none());
            assert!(plain(&systems_disk(&one, conf, false)).is_none());
        }
        // A held volume key opens the picker, which then waits
        let mut picker = held(&systems_disk(&one, conf, true)).unwrap();
        assert_eq!(names(&picker), ["Omarchy A", "iOS"]);
        assert!(!picker.counting());
        assert_eq!(picker.poll(60_000, KEY_UP), Action::None);
        assert_eq!(picker.selected, 0);
        assert!(!held(&systems_disk(&two, conf, true)).unwrap().counting());
        assert!(held(&systems_disk(&one, conf, false)).is_none());
        // Two Linux systems are a choice
        for ios in [true, false] {
            let picker = plain(&systems_disk(&two, conf, ios)).unwrap();
            assert_eq!(picker.seconds, Some(5));
        }
        // A default that can't start says so
        let mut broken = installed("Omarchy A");
        broken.kernel = false;
        let picker = plain(&systems_disk(&[broken], conf, true)).unwrap();
        assert!(!picker.counting() && picker.rows[0].problem.is_some());
        let picker = failed(&systems_disk(&one, conf, true)).unwrap();
        assert!(!picker.counting());
        assert_eq!(picker.rows[0].problem, Some("Couldn't be started"));
        // Nothing to show
        assert!(held(&systems_disk(&[], conf, true)).is_none());
        assert!(open_as(
            &systems_disk(&two, conf, true),
            (2170, 60),
            "iOS",
            true,
            false
        )
        .is_none());
    }

    #[test]
    fn loader_conf_can_hide_the_picker() {
        let two = [installed("A"), installed("B")];
        for (conf, by_key) in [
            ("timeout 0\n", true),
            ("timeout menu-hidden\n", true),
            ("timeout menu-disabled\n", false),
        ] {
            let disk = systems_disk(&two, conf, true);
            assert!(open(&disk, IPOD, "iOS").is_none(), "{}", conf);
            assert_eq!(
                open_as(&disk, IPOD, "iOS", true, false).is_some(),
                by_key,
                "{}",
                conf
            );
        }
    }

    #[test]
    fn the_default_starts_after_the_countdown() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let mut picker = open(&systems_disk(&systems, "", true), IPOD, "iOS").unwrap();
        for (now, left) in [(100, 5), (1099, 5), (1100, 4), (5099, 1)] {
            assert_eq!(picker.poll(now, 0), Action::None);
            assert_eq!(picker.shown_seconds, Some(left), "at {}", now);
        }
        assert_eq!(picker.poll(5100, 0), Action::Start);
        assert_eq!(picker.entry(), Some("s00-7.4.0"));
        // Only once
        assert_eq!(picker.poll(5200, 0), Action::None);
    }

    #[test]
    fn volume_chooses_and_stops_the_countdown_and_power_starts() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let mut picker = open(&systems_disk(&systems, "", true), IPOD, "iOS").unwrap();
        assert_eq!(press(&mut picker, 100, KEY_DOWN), Action::None);
        assert!(!picker.counting());
        assert_eq!(picker.poll(60_000, 0), Action::None);
        assert_eq!(picker.entry(), Some("s01-7.4.0"));
        assert_eq!(press(&mut picker, 60_100, KEY_START), Action::Start);
        press(&mut picker, 60_200, KEY_DOWN);
        assert_eq!(picker.entry(), None);
        assert_eq!(press(&mut picker, 60_300, KEY_START), Action::Restart);
        press(&mut picker, 60_400, KEY_DOWN);
        assert_eq!(picker.selected, 0);
        press(&mut picker, 60_500, KEY_UP);
        assert_eq!(picker.selected, 2);
    }

    /// The middle of a row on the screen.
    fn middle(picker: &Picker, i: usize) -> Option<(usize, usize)> {
        let l = picker.layout;
        let place = picker.places().into_iter().find(|p| p.0 == i && p.1 >= 0);
        let (_, top) = place.unwrap_or_else(|| panic!("{} is not on the screen", i));
        Some((l.width / 2, top as usize + l.px(l.row) / 2))
    }

    fn tap(picker: &mut Picker, i: usize) -> Action {
        assert_eq!(picker.touch(None), Action::None);
        assert_eq!(picker.touch(middle(picker, i)), Action::None);
        assert_eq!(picker.selected, i);
        picker.touch(None)
    }

    fn open_touch(systems: &[System], screen: (usize, usize)) -> Picker {
        let mut picker = open(&systems_disk(systems, "", true), screen, "iPadOS").unwrap();
        assert!(picker.touch_file.is_none());
        picker.set_touch(true);
        picker
    }

    #[test]
    fn a_tap_starts_the_system_under_it() {
        for screen in [IPAD, IPOD] {
            let mut picker = open_touch(&[installed("Omarchy A"), installed("Debian")], screen);
            assert_eq!(tap(&mut picker, 1), Action::Start);
            assert_eq!(picker.entry(), Some("s01-7.4.0"));
            assert!(!picker.counting());
            assert_eq!(tap(&mut picker, 2), Action::Restart);
            assert_eq!(tap(&mut picker, 0), Action::Start);
        }
    }

    #[test]
    fn a_finger_that_slides_away_or_was_there_before_starts_nothing() {
        let mut picker = open_touch(&[installed("Omarchy A"), installed("Debian")], IPAD);
        let (first, second) = (middle(&picker, 0), middle(&picker, 1));
        // There since before the picker opened
        assert_eq!(picker.touch(second), Action::None);
        assert_eq!((picker.touch(None), picker.selected), (Action::None, 0));
        assert!(picker.counting());
        // A finger beside the rows stops the countdown, but chooses nothing
        assert_eq!(picker.touch(Some((768, 2047))), Action::None);
        assert!(!picker.counting());
        assert_eq!((picker.touch(None), picker.selected), (Action::None, 0));
        // Onto another row, and back
        for at in [first, second, first, None] {
            assert_eq!(picker.touch(at), Action::None);
        }
        // Beside the list
        for at in [Some((0, 1000)), Some((768, 2047)), Some((768, 10)), None] {
            assert_eq!(picker.touch(at), Action::None);
        }
        // The chip fails while the finger is down
        picker.touch(first);
        picker.set_touch(false);
        picker.set_touch(true);
        assert_eq!(picker.touch(None), Action::None);
        // A key chooses another one meanwhile
        picker.touch(first);
        press(&mut picker, 0, KEY_DOWN);
        assert_eq!(picker.touch(None), Action::None);
    }

    #[test]
    fn a_tapped_system_that_cannot_start_says_why() {
        let mut broken = installed("Omarchy A");
        broken.kernel = false;
        let mut picker = open_touch(&[installed("Debian"), broken], IPAD);
        assert_eq!(tap(&mut picker, 1), Action::None);
        assert!(picker.rows[1].problem.is_some());
    }

    #[test]
    fn a_touch_never_moves_a_long_list() {
        let systems: Vec<System> = (0..30).map(|_| installed("System")).collect();
        for moved in [false, true] {
            let mut picker = open_touch(&systems, IPAD);
            if moved {
                press(&mut picker, 0, KEY_DOWN);
            }
            let before = picker.places();
            assert_eq!(tap(&mut picker, 4), Action::Start);
            assert_eq!(picker.places(), before);
            // The keys go on from the row touched
            press(&mut picker, 0, KEY_DOWN);
            assert_eq!((picker.selected, picker.around), (5, Some(5)));
        }
    }

    #[test]
    fn keys_held_since_before_and_bounces_do_not_count() {
        let mut picker = open(
            &systems_disk(&[installed("A"), installed("B")], "", true),
            IPOD,
            "iOS",
        )
        .unwrap();
        for now in 0..100 {
            assert_eq!(picker.poll(now, KEY_START | KEY_DOWN), Action::None);
        }
        assert!(picker.counting());
        picker.poll(100, 0);
        picker.poll(101, 0);
        for now in 102..120 {
            let bounce = if now % 2 == 0 { KEY_START } else { 0 };
            assert_eq!(picker.poll(now, bounce), Action::None);
        }
        assert_eq!(picker.selected, 0);
    }

    #[test]
    fn a_held_volume_key_repeats() {
        let systems: Vec<System> = (0..15).map(|_| installed("S")).collect();
        let mut picker = open(&systems_disk(&systems, "", false), IPOD, "iOS").unwrap();
        picker.poll(0, 0);
        picker.poll(1, 0);
        for now in 10..=1000 {
            picker.poll(now, KEY_DOWN);
        }
        // At 11, 511, 661, 811 and 961
        assert_eq!(picker.selected, 5);
    }

    #[test]
    fn a_system_that_cannot_start_says_why_and_stays() {
        let mut broken = installed("Debian");
        broken.kernel = false;
        let systems = [broken, installed("Omarchy A")];
        let mut picker = open(
            &systems_disk(&systems, "default s00-*\n", true),
            IPOD,
            "iOS",
        )
        .unwrap();
        assert_eq!(picker.rows[0].problem, Some("Kernel file missing"));
        assert!(!picker.counting());
        assert_eq!(picker.poll(60_000, 0), Action::None);
        assert_eq!(press(&mut picker, 60_100, KEY_START), Action::None);
        press(&mut picker, 60_200, KEY_DOWN);
        assert_eq!(press(&mut picker, 60_300, KEY_START), Action::Start);
        picker.failed();
        assert_eq!(press(&mut picker, 60_400, KEY_START), Action::None);
    }

    #[test]
    fn loader_conf_sets_the_timeout() {
        let one = [installed("A")];
        let never = systems_disk(&one, "timeout menu-force\n", true);
        assert!(!open(&never, IPOD, "iOS").unwrap().counting());
        let mut picker = open(&systems_disk(&one, "timeout 2\n", true), IPOD, "iOS").unwrap();
        assert_eq!(picker.poll(0, 0), Action::None);
        assert_eq!(picker.poll(2000, 0), Action::Start);
    }

    #[test]
    fn every_screen_has_room() {
        // Every iPhone, iPod touch and iPad with a chip m1n1 runs on
        for (screen, scale) in [
            ((640, 960), 2),
            (IPOD, 2),
            ((750, 1334), 2),
            ((828, 1792), 2),
            ((1080, 1920), 3),
            ((1125, 2436), 3),
            ((1242, 2688), 3),
            ((768, 1024), 1),
            (IPAD, 2),
            ((1620, 2160), 2),
            ((1668, 2224), 2),
            ((2388, 1668), 2),
            ((2048, 2732), 2),
        ] {
            let layout = Layout::new(screen.0, screen.1).unwrap();
            assert_eq!(layout.scale, scale, "{:?}", screen);
            let systems: Vec<System> = (0..20)
                .map(|_| installed("A system with quite a long name indeed"))
                .collect();
            let mut picker = open(&systems_disk(&systems, "", true), screen, "iOS").unwrap();
            for step in 0..23 {
                let (x, width, pixels) = picker.draw().unwrap();
                assert!(x + width <= screen.0 && pixels.len() == width * screen.1);
                press(&mut picker, 1000 * step, KEY_UP);
            }
        }
    }

    #[test]
    fn a_logo_is_trimmed_and_fitted() {
        let splash = square(600, 300);
        let logo = logo_from_splash(&splash[12..], 600, 600, 72, 60).unwrap();
        assert_eq!((logo.width, logo.height), (60, 60));
        assert!(logo.pixels.iter().all(|&p| p == 0x9ece6a));
        assert!(logo_from_splash(&[0; 400], 10, 10, 72, 60).is_none());
    }

    /// Draws the design's screens as PPM files, to compare by eye:
    /// PICKER_PREVIEW=DIR cargo test previews -- --ignored. DIR/NAME.splash is
    /// the splash of the system NAME.
    #[test]
    #[ignore]
    fn previews() {
        let dir = std::env::var("PICKER_PREVIEW").unwrap();
        let system = |title: &'static str| System {
            splash: std::fs::read(format!("{}/{}.splash", dir, title)).unwrap(),
            ..installed(title)
        };
        let save = |picker: &mut Picker, name: &str| {
            let (w, h) = (picker.layout.width, picker.layout.height);
            let mut out = format!("P6 {} {} 255\n", w, h).into_bytes();
            let (left, width, pixels) = picker.draw().unwrap();
            for i in 0..w * h {
                let (x, y) = ((i % w).wrapping_sub(left), i / w);
                let p = if x < width { pixels[y * width + x] } else { 0 };
                out.extend(channels(p).map(|c| c as u8));
            }
            std::fs::write(format!("{}/{}.ppm", dir, name), out).unwrap();
        };
        let two = [system("Omarchy A"), system("Debian")];
        for (screen, apple, name) in [(IPOD, "iOS", "ipod"), (IPAD, "iPadOS", "ipad")] {
            let mut picker = open(&systems_disk(&two, "", true), screen, apple).unwrap();
            picker.poll(0, 0);
            save(&mut picker, &format!("{}-default", name));
            press(&mut picker, 10, KEY_DOWN);
            save(&mut picker, &format!("{}-chosen", name));
            picker.rows[1].problem = Some("Kernel file missing");
            picker.dirty = true;
            save(&mut picker, &format!("{}-problem", name));
        }
        let many = [
            "Omarchy A",
            "Debian",
            "Ubuntu",
            "NixOS",
            "Arch Linux ARM",
            "Alpine",
            "Gentoo",
            "openSUSE",
            "Void",
        ]
        .map(system);
        let mut picker = open(&systems_disk(&many, "", true), IPOD, "iOS").unwrap();
        picker.poll(0, 0);
        save(&mut picker, "ipod-many");
        (0..3).for_each(|_| assert_eq!(press(&mut picker, 10, KEY_DOWN), Action::None));
        save(&mut picker, "ipod-many-moved");
    }
}
