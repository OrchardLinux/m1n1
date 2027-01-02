// SPDX-License-Identifier: MIT
//! The boot picker: one large tile per installed system, and iOS if it is still
//! there. Below them are smaller tiles for recovery mode and for switching off.
//!
//! A tap starts a system. The volume keys choose and the power key starts, too,
//! and the default starts by itself after a few seconds unless something is
//! chosen. A system's logo is its boot splash, scaled down, so a system needs
//! nothing new to be listed. This module holds the list, the logic and the
//! drawing; the C side (bootmgr.c) reads the keys and starts what was chosen.
#![deny(unsafe_op_in_unsafe_fn)]

use crate::bls::{self, Listing, Wanted};
use crate::power;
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
const TILE: u32 = 0x1c1c1e;
const SELECTED: u32 = 0x3a3a3c;
const TEXT: u32 = 0xffffff;
const NAME_IDLE: u32 = 0xc8c8c8;
const MUTED: u32 = 0x9a9a9a;
const PROBLEM: u32 = 0xf7768e;

/// The largest touch program taken from the boot partition.
const TOUCH_FILE_MOST: usize = 1024 * 1024;

pub const KEY_UP: u32 = 1;
pub const KEY_DOWN: u32 = 2;
pub const KEY_START: u32 = 4;

/// Milliseconds a volume key is held before it repeats, and between repeats.
const REPEAT_DELAY: u64 = 500;
const REPEAT_EVERY: u64 = 150;

/// Milliseconds after a page was opened or closed in which a finger counts for
/// nothing: the second of two quick taps is meant for the page before.
const PAGE_SETTLES: u64 = 400;

/// Sizes in points, `scale` pixels each.
#[derive(Clone, Copy)]
struct Layout {
    scale: usize,
    width: usize,
    height: usize,
    /// Around and between the tiles.
    margin: usize,
    gap: usize,
    tile_width: usize,
    tile_height: usize,
    radius: usize,
    /// The box a logo is fitted in: a freely shaped one, and a full square,
    /// which looks bigger at the same size.
    logo: usize,
    logo_square: usize,
    apple: usize,
    /// Within a tile: the logo's middle, and the top of the name and of what
    /// is below it.
    logo_y: usize,
    name_y: usize,
    note_y: usize,
    title_size: usize,
    name_size: usize,
    small_size: usize,
    /// The bottom of the screen: the help line and the small tiles.
    footer: usize,
    bar_y: usize,
    bar_height: usize,
    bar_width: usize,
    bar_icon: usize,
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
                margin: 32,
                gap: 24,
                tile_width: 216,
                tile_height: 236,
                radius: 20,
                logo: 104,
                logo_square: 88,
                apple: 96,
                logo_y: 88,
                name_y: 156,
                note_y: 188,
                title_size: 28,
                name_size: 20,
                small_size: 14,
                footer: 164,
                bar_y: 44,
                bar_height: 72,
                bar_width: 216,
                bar_icon: 24,
            });
        }
        let scale = (short + 187) / 375;
        let points = short / scale;
        Some(Layout {
            scale,
            width,
            height,
            margin: 16,
            gap: 12,
            tile_width: (points - 2 * 16 - 12) / 2,
            tile_height: 156,
            radius: 14,
            logo: 60,
            logo_square: 50,
            apple: 56,
            logo_y: 50,
            name_y: 90,
            note_y: 114,
            title_size: 20,
            name_size: 16,
            small_size: 13,
            footer: 120,
            bar_y: 32,
            bar_height: 60,
            bar_width: (points - 2 * 16 - 2 * 12) / 3,
            bar_icon: 0,
        })
    }

    fn px(&self, points: usize) -> usize {
        points * self.scale
    }

    /// Where the tiles end and the help line begins.
    fn footer_top(&self) -> usize {
        self.height - self.px(self.footer)
    }

    /// How many tiles of `size` fit in `room` pixels, at least one.
    fn fits(&self, room: usize, size: usize) -> usize {
        let gap = self.px(self.gap);
        ((room - 2 * self.px(self.margin) + gap) / (self.px(size) + gap)).max(1)
    }

    /// The most tiles side by side, and below each other.
    fn grid(&self) -> (usize, usize) {
        let columns = self.fits(self.width, self.tile_width).min(4);
        (columns, self.fits(self.footer_top(), self.tile_height))
    }

    /// `count` boxes of this size in points, centred next to each other.
    fn across(&self, count: usize, width: usize, height: usize, top: usize) -> Vec<Area> {
        let (w, h, gap) = (self.px(width), self.px(height), self.px(self.gap));
        let left = (self.width + gap).saturating_sub(count * (w + gap)) / 2;
        let at = |i| Area {
            x: left + i * (w + gap),
            y: top,
            width: w,
            height: h,
        };
        (0..count).map(at).collect()
    }
}

/// A box on the screen, in pixels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Area {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
}

impl Area {
    fn contains(&self, (x, y): (usize, usize)) -> bool {
        (self.x..self.x + self.width).contains(&x) && (self.y..self.y + self.height).contains(&y)
    }

    fn inset(&self, by: usize) -> Area {
        Area {
            x: self.x + by,
            y: self.y + by,
            width: self.width - 2 * by,
            height: self.height - 2 * by,
        }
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

/// The whole screen.
struct Canvas {
    width: usize,
    height: usize,
    pixels: Vec<u32>,
}

/// How much of a pixel, of 255, `inside` covers; it gets sixteen points of the
/// pixel, in eighths of a pixel.
fn coverage(x: usize, y: usize, inside: impl Fn(i32, i32) -> bool) -> u32 {
    let at = |i: usize, k: usize| (8 * i + 2 * k + 1) as i32;
    let hits = (0..16)
        .filter(|k| inside(at(x, k % 4), at(y, k / 4)))
        .count();
    hits as u32 * 255 / 16
}

impl Canvas {
    fn put(&mut self, x: i32, y: i32, color: impl Fn(u32) -> u32) {
        if x >= 0 && (x as usize) < self.width && y >= 0 && (y as usize) < self.height {
            let p = &mut self.pixels[y as usize * self.width + x as usize];
            *p = color(*p);
        }
    }

    /// Fills `area`, its corners rounded with `radius`.
    fn tile(&mut self, area: Area, radius: usize, color: u32) {
        let (w, h) = (area.width, area.height);
        for y in 0..h {
            let start = (area.y + y) * self.width + area.x;
            // Rows from the corner's middle, if this row has corners
            let from_edge = y.min(h - 1 - y);
            if from_edge >= radius {
                self.pixels[start..start + w].fill(color);
                continue;
            }
            self.pixels[start + radius..start + w - radius].fill(color);
            let r = 8 * radius as i32;
            for x in 0..radius {
                let alpha = coverage(x, from_edge, |sx, sy| {
                    (r - sx) * (r - sx) + (r - sy) * (r - sy) <= r * r
                });
                for at in [start + x, start + w - 1 - x] {
                    self.pixels[at] = mix(self.pixels[at], color, alpha);
                }
            }
        }
    }

    fn logo(&mut self, logo: &Logo, x: usize, y: usize) {
        for (i, &c) in logo.pixels.iter().enumerate() {
            let (dx, dy) = (i % logo.width, i / logo.width);
            // It was drawn on black: its brightness is how much it covers.
            let through = 255 - brightest(c);
            self.put((x + dx) as i32, (y + dy) as i32, |under| {
                let (u, c) = (channels(under), channels(c));
                (0..3).fold(0, |v, i| v << 8 | (c[i] + u[i] * through / 255).min(255))
            });
        }
    }

    /// A drawing in a square of `size` pixels; `inside` gets positions of
    /// -1000 to 1000 from its middle.
    fn icon(
        &mut self,
        (x, y): (usize, usize),
        size: usize,
        color: u32,
        inside: fn(i32, i32) -> bool,
    ) {
        let place = |v: i32| v * 250 / size as i32 - 1000;
        for dy in 0..size {
            for dx in 0..size {
                let alpha = coverage(dx, dy, |sx, sy| inside(place(sx), place(sy)));
                self.put((x + dx) as i32, (y + dy) as i32, |under| {
                    mix(under, color, alpha)
                });
            }
        }
    }
}

/// The usual sign for on and off: a ring, open at the top, with a line in it.
fn power_icon(x: i32, y: i32) -> bool {
    let line = x.abs() <= 100 && (-950..=50).contains(&y);
    let distance = x * x + (y - 80) * (y - 80);
    let ring = (680 * 680..=870 * 870).contains(&distance);
    line || ring && !(y < 80 && x.abs() < 330)
}

/// An arrow down to a line: something is put onto the device.
fn recovery_icon(x: i32, y: i32) -> bool {
    let line = x.abs() <= 100 && (-900..=300).contains(&y);
    let head = (-50..=450).contains(&y) && x.abs() <= 450 - y;
    line || head || x.abs() <= 750 && (700..=880).contains(&y)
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
        (x, y): (usize, usize),
        size: usize,
        color: u32,
    ) {
        // The font's ascent is 0.984 em
        let baseline = (y + size * 984 / 1000) as i32;
        let mut pen = x as f32;
        for letter in text.chars() {
            let g = self.glyph(letter, size);
            let left = (pen + 0.5) as i32 + g.left;
            for (i, &alpha) in g.coverage.iter().enumerate() {
                if alpha != 0 {
                    let (dx, dy) = ((i % g.width) as i32, (i / g.width) as i32);
                    canvas.put(left + dx, baseline - g.top + dy, |under| {
                        mix(under, color, alpha as u32)
                    });
                }
            }
            pen += g.advance;
        }
    }

    /// Draws `text` around `middle`, shortened to `room` pixels.
    fn centred(
        &mut self,
        canvas: &mut Canvas,
        text: &str,
        (middle, y): (usize, usize),
        room: usize,
        size: usize,
        color: u32,
    ) {
        let text = self.fit(text, size, room);
        let x = middle.saturating_sub(self.width(&text, size) / 2);
        self.draw(canvas, &text, (x, y), size, color);
    }

    /// `text` in lines of at most `room` pixels, broken at spaces.
    fn wrap(&mut self, text: &str, size: usize, room: usize) -> Vec<String> {
        let mut lines: Vec<String> = Vec::new();
        for word in text.split(' ') {
            if let Some(last) = lines.last_mut() {
                let longer = format!("{} {}", last, word);
                if self.width(&longer, size) <= room {
                    *last = longer;
                    continue;
                }
            }
            lines.push(word.to_string());
        }
        lines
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
    /// The same, for somebody who holds the Home button for recovery mode.
    Recovery,
    PowerOff,
}

/// What can be chosen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Item {
    System(usize),
    /// Shows the systems that didn't fit.
    More,
    Recovery,
    PowerOff,
    /// On the pages behind the last two: do it, or go back.
    Confirm,
    Back,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Page {
    /// The systems, `More` of them each time.
    Systems(usize),
    Recovery,
    PowerOff,
}

impl Page {
    /// Title, text and what the button says. The longest line has to fit an
    /// iPod's screen.
    fn text(&self) -> Option<(&'static str, &'static [&'static str], &'static str)> {
        match self {
            Page::Systems(_) => None,
            Page::Recovery => Some((
                "Restart into recovery",
                &[
                    "1. Connect the iPad to a computer.",
                    "2. Hold the Home button.",
                    "3. Keep holding it and tap Restart.",
                    "4. Let go when a cable appears.",
                    "",
                    "This changes nothing on the iPad.",
                ],
                "Restart",
            )),
            Page::PowerOff => Some((
                "Switch the iPad off?",
                &[
                    "The top button starts it again.",
                    "",
                    "Connecting a cable later can",
                    "start it, too.",
                ],
                "Power off",
            )),
        }
    }
}

/// What the finger on the screen does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Finger {
    None,
    /// It came down on this tile and is still there: lifting it starts it.
    On(Item),
    /// It came down elsewhere, or has left its tile: it does nothing more.
    Lost,
}

pub struct Picker {
    layout: Layout,
    rows: Vec<Row>,
    page: Page,
    selected: Item,
    /// The system chosen last.
    system: usize,
    recovery: bool,
    power_off: bool,
    /// The touch screen can be used.
    touch: bool,
    finger: Finger,
    /// The time of the last poll, and from when on a finger counts again.
    now: u64,
    touch_from: u64,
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
    /// What the screen shows, to paint only what changed.
    shown: Vec<u32>,
}

/// A part of the screen to paint; the first of `pixels` is its top left one,
/// and the next row is `stride` pixels further.
pub struct Paint<'a> {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
    stride: usize,
    pixels: &'a [u32],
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
    /// Holding the Home button in a restart leads to recovery mode.
    pub recovery: bool,
    /// The device can be switched off from here.
    pub power_off: bool,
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
        let mut picker = Picker {
            layout,
            rows,
            page: Page::Systems(0),
            selected: Item::System(0),
            system: 0,
            recovery: start.recovery,
            power_off: start.power_off,
            touch: false,
            // A finger that is there from the start counts once lifted
            finger: Finger::Lost,
            now: 0,
            touch_from: 0,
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
                width,
                height,
                pixels: vec![BACKGROUND; width * height],
            },
            shown: vec![BACKGROUND; width * height],
        };
        if start.failed {
            picker.failed();
        }
        Ok(Some(picker))
    }

    /// The entry to start; `None` for iOS.
    pub fn entry(&self) -> Option<&str> {
        self.rows[self.system].entry.as_deref()
    }

    pub fn counting(&self) -> bool {
        self.seconds.is_some()
    }

    /// The chosen system didn't start.
    pub fn failed(&mut self) {
        self.rows[self.system].problem = Some("Couldn't be started");
        self.dirty = true;
    }

    /// What the volume keys go through.
    fn choices(&self) -> Vec<Item> {
        if self.page.text().is_some() {
            return vec![Item::Confirm, Item::Back];
        }
        let extra = [
            (self.recovery, Item::Recovery),
            (self.power_off, Item::PowerOff),
        ];
        let extra = extra.into_iter().filter(|e| e.0).map(|e| e.1);
        (0..self.rows.len())
            .map(Item::System)
            .chain(extra)
            .collect()
    }

    fn select(&mut self, item: Item) {
        self.selected = item;
        if let Item::System(i) = item {
            self.system = i;
            self.page = Page::Systems(i / self.per_page());
        }
        self.seconds = None;
        self.dirty = true;
    }

    fn step(&mut self, back: bool) {
        let choices = self.choices();
        let at = choices.iter().position(|&c| c == self.selected);
        let step = if back { choices.len() - 1 } else { 1 };
        // From "More", down to the first system that it showed
        let at = at.map_or(self.system, |at| (at + step) % choices.len());
        self.select(choices[at]);
    }

    fn turn_to(&mut self, page: Page, selected: Item) {
        self.touch_from = self.now + PAGE_SETTLES;
        self.page = page;
        self.select(selected);
    }

    /// One look at the keys (`KEY_*` bits), every few milliseconds.
    pub fn poll(&mut self, now: u64, sample: u32) -> Action {
        self.now = now;
        // Two equal samples in a row are a key that has stopped bouncing.
        let stable = if sample == self.sample {
            sample
        } else {
            self.keys
        };
        self.sample = sample;
        let pressed = stable & !self.keys;
        self.keys = stable;

        for (key, back) in [(KEY_UP, true), (KEY_DOWN, false)] {
            if pressed & key != 0 {
                self.step(back);
                self.repeat_at = now + REPEAT_DELAY;
            } else if stable & key != 0 && now >= self.repeat_at {
                self.step(back);
                self.repeat_at = now + REPEAT_EVERY;
            }
        }
        if stable & (KEY_UP | KEY_DOWN) == 0 {
            self.repeat_at = u64::MAX;
        }

        let start = pressed & KEY_START != 0;
        if let Some(seconds) = self.seconds {
            let deadline = *self.deadline.get_or_insert(now + seconds as u64 * 1000);
            let left = deadline.saturating_sub(now).div_ceil(1000) as u32;
            if self.shown_seconds != Some(left) {
                self.shown_seconds = Some(left);
                self.dirty = true;
            }
            if left == 0 && !start {
                return self.act(true);
            }
        }
        self.act(start)
    }

    fn act(&mut self, start: bool) -> Action {
        if !start {
            return Action::None;
        }
        match self.selected {
            Item::System(i) if self.rows[i].problem.is_some() => return Action::None,
            Item::System(i) => {
                self.seconds = None;
                return match self.rows[i].entry {
                    Some(_) => Action::Start,
                    None => Action::Restart,
                };
            }
            Item::Confirm if self.page == Page::PowerOff => return Action::PowerOff,
            Item::Confirm => return Action::Recovery,
            Item::More => {
                let first = (self.system / self.per_page() + 1) * self.per_page();
                let first = if first < self.rows.len() { first } else { 0 };
                self.select(Item::System(first));
            }
            Item::Recovery => self.turn_to(Page::Recovery, Item::Back),
            Item::PowerOff => self.turn_to(Page::PowerOff, Item::Back),
            Item::Back => {
                let from = match self.page {
                    Page::PowerOff => Item::PowerOff,
                    _ => Item::Recovery,
                };
                self.turn_to(Page::Systems(self.system / self.per_page()), from);
            }
        }
        Action::None
    }

    /// Whether the touch screen can be used, for the help line.
    pub fn set_touch(&mut self, ready: bool) {
        self.dirty |= self.touch != ready;
        self.touch = ready;
        if !ready {
            self.finger = Finger::Lost;
        }
    }

    /// One look at the finger: the pixel under it, if there is one. A tile is
    /// selected as soon as it is touched, and starts when the finger leaves
    /// the glass without having left the tile. A finger that misses the tiles
    /// stops the countdown, too: somebody is there to choose.
    pub fn touch(&mut self, at: Option<(usize, usize)>) -> Action {
        let item = at.and_then(|at| self.item_at(at));
        let (before, touching) = (self.finger, at.is_some());
        self.finger = match (before, item) {
            _ if !touching => Finger::None,
            (Finger::None, _) if self.now < self.touch_from => Finger::Lost,
            (Finger::None, Some(item)) => {
                self.select(item);
                Finger::On(item)
            }
            (Finger::None, None) => {
                self.dirty |= self.seconds.take().is_some();
                Finger::Lost
            }
            (Finger::On(old), Some(item)) if old == item => before,
            _ => Finger::Lost,
        };
        match before {
            Finger::On(item) if !touching && item == self.selected => self.act(true),
            _ => Action::None,
        }
    }

    fn item_at(&self, at: (usize, usize)) -> Option<Item> {
        let places = self.places();
        places.iter().find(|p| p.1.contains(at)).map(|p| p.0)
    }

    fn per_page(&self) -> usize {
        let (columns, rows) = self.layout.grid();
        columns * rows
    }

    /// Everything on the screen that can be chosen, and where it is.
    fn places(&self) -> Vec<(Item, Area)> {
        let l = self.layout;
        let Page::Systems(page) = self.page else {
            let y = (l.footer_top() + self.page_height()) / 2 - l.px(l.bar_height);
            let width = l.bar_width.max(120);
            let areas = l.across(2, width, l.bar_height, y);
            return [Item::Confirm, Item::Back].into_iter().zip(areas).collect();
        };
        let (count, per_page) = (self.rows.len(), self.per_page());
        let first = page * per_page;
        let on_page = (count - first).min(per_page);
        // Four look better as two and two
        let columns = match (count, l.grid()) {
            (4, (3, 2..)) => 2,
            (_, (columns, _)) => columns,
        };
        let (row, gap) = (l.px(l.tile_height), l.px(l.gap));
        let height = on_page.div_ceil(columns) * (row + gap) - gap;
        let mut top = l.footer_top().saturating_sub(height) / 2;
        let mut out = Vec::new();
        for from in (first..first + on_page).step_by(columns) {
            let items = from..(from + columns).min(first + on_page);
            let areas = l.across(items.len(), l.tile_width, l.tile_height, top);
            out.extend(items.map(Item::System).zip(areas));
            top += row + gap;
        }
        let bar: Vec<Item> = [
            (count > per_page, Item::More),
            (self.recovery, Item::Recovery),
            (self.power_off, Item::PowerOff),
        ]
        .into_iter()
        .filter(|b| b.0)
        .map(|b| b.1)
        .collect();
        let y = l.footer_top() + l.px(l.bar_y);
        let areas = l.across(bar.len(), l.bar_width, l.bar_height, y);
        out.extend(bar.into_iter().zip(areas));
        out
    }

    /// The height of a page's title, text and buttons.
    fn page_height(&self) -> usize {
        let l = self.layout;
        let lines = self.page.text().map_or(0, |t| t.1.len());
        line(l.px(l.title_size)) + l.px(24 + 32 + l.bar_height) + lines * self.page_line()
    }

    fn page_line(&self) -> usize {
        let l = self.layout;
        line(l.px(self.page_size())) + l.px(6)
    }

    /// The size of a page's text.
    fn page_size(&self) -> usize {
        (self.layout.name_size - 2).min(self.layout.small_size + 4)
    }

    /// The part of the screen to paint, if something changed.
    pub fn draw(&mut self) -> Option<Paint<'_>> {
        if !core::mem::take(&mut self.dirty) {
            return None;
        }
        let l = self.layout;
        self.canvas.pixels.fill(BACKGROUND);
        for (item, area) in self.places() {
            self.draw_item(item, area);
        }
        self.draw_page();
        if self.help {
            let help = self.help_text();
            let size = l.px(l.small_size);
            let at = (l.width / 2, l.footer_top() + l.px(4));
            self.text
                .centred(&mut self.canvas, help, at, l.width, size, MUTED);
        }

        let (new, old) = (&self.canvas.pixels, &mut self.shown);
        let (mut left, mut right) = (l.width, 0);
        let (mut top, mut bottom) = (l.height, 0);
        for y in 0..l.height {
            let row = y * l.width..(y + 1) * l.width;
            let (new, old) = (&new[row.clone()], &mut old[row]);
            let differs = |x: &usize| new[*x] != old[*x];
            let Some(first) = (0..l.width).find(differs) else {
                continue;
            };
            let last = (0..l.width).rev().find(differs).unwrap_or(first);
            left = left.min(first);
            right = right.max(last + 1);
            top = top.min(y);
            bottom = y + 1;
            old.copy_from_slice(new);
        }
        (top < bottom).then(|| Paint {
            x: left,
            y: top,
            width: right - left,
            height: bottom - top,
            stride: l.width,
            pixels: &self.shown[top * l.width + left..],
        })
    }

    /// The screen was cleared.
    fn cleared(&mut self) {
        self.shown.fill(BACKGROUND);
        self.dirty = true;
    }

    fn help_text(&self) -> &'static str {
        let startable = match self.selected {
            Item::System(i) => self.rows[i].problem.is_none(),
            _ => true,
        };
        match (self.touch, self.page, startable) {
            (true, Page::Systems(_), _) => "Tap a system, or use the buttons",
            (true, _, _) => "Tap, or use the buttons",
            (false, _, true) => "Volume: choose   Power: start",
            (false, _, false) => "Volume: choose",
        }
    }

    fn draw_page(&mut self) {
        let l = self.layout;
        let Some((title, lines, _)) = self.page.text() else {
            return;
        };
        let mut y = l.footer_top().saturating_sub(self.page_height()) / 2;
        let (size, middle) = (l.px(l.title_size), l.width / 2);
        self.text
            .centred(&mut self.canvas, title, (middle, y), l.width, size, TEXT);
        y += line(size) + l.px(24);
        let size = l.px(self.page_size());
        // As one block, so that the numbers are below each other
        let widths = lines.iter().map(|t| self.text.width(t, size));
        let x = middle.saturating_sub(widths.max().unwrap_or(0) / 2);
        for text in lines {
            self.text
                .draw(&mut self.canvas, text, (x, y), size, NAME_IDLE);
            y += self.page_line();
        }
    }

    fn draw_item(&mut self, item: Item, area: Area) {
        let l = self.layout;
        let selected = item == self.selected;
        let radius = l.px(l.radius);
        if selected {
            // A light edge, so that it is not told by its grey alone
            let edge = l.px(2);
            self.canvas.tile(area, radius, TEXT);
            self.canvas.tile(area.inset(edge), radius - edge, SELECTED);
        } else {
            self.canvas.tile(area, radius, TILE);
        }
        let color = if selected { TEXT } else { NAME_IDLE };
        let small: (&str, Option<fn(i32, i32) -> bool>) = match item {
            Item::System(i) => return self.draw_system(i, area, color),
            Item::More => ("More", None),
            Item::Recovery => ("Recovery", Some(recovery_icon)),
            Item::PowerOff => ("Power off", Some(power_icon)),
            Item::Confirm => (self.page.text().map_or("", |t| t.2), None),
            Item::Back => ("Back", None),
        };
        self.draw_small(small, area, color);
    }

    /// A small tile: an icon, if there is room for it, and a word.
    fn draw_small(
        &mut self,
        (name, icon): (&str, Option<fn(i32, i32) -> bool>),
        area: Area,
        color: u32,
    ) {
        let l = self.layout;
        let size = match l.bar_icon {
            0 => l.px(l.small_size),
            _ => l.px(l.name_size - 2),
        };
        let icon = icon.filter(|_| l.bar_icon > 0);
        let icon_size = l.px(l.bar_icon);
        let before = icon.map_or(0, |_| icon_size + l.px(12));
        let name = self.text.fit(name, size, area.width - l.px(8) - before);
        let width = before + self.text.width(&name, size);
        let x = area.x + (area.width - width) / 2;
        if let Some(icon) = icon {
            let y = area.y + (area.height - icon_size) / 2;
            self.canvas.icon((x, y), icon_size, color, icon);
        }
        let at = (x + before, area.y + (area.height - line(size)) / 2);
        self.text.draw(&mut self.canvas, &name, at, size, color);
    }

    fn draw_system(&mut self, i: usize, area: Area, color: u32) {
        let l = self.layout;
        let row = &self.rows[i];
        if let Some(logo) = &row.logo {
            let x = area.x + area.width.saturating_sub(logo.width) / 2;
            let y = area.y + l.px(l.logo_y).saturating_sub(logo.height / 2);
            self.canvas.logo(logo, x, y);
        }
        let (name_size, small) = (l.px(l.name_size), l.px(l.small_size));
        let (middle, room) = (area.x + area.width / 2, area.width - l.px(8));
        let at = (middle, area.y + l.px(l.name_y));
        self.text
            .centred(&mut self.canvas, &row.name, at, room, name_size, color);

        let counting = Item::System(i) == self.selected && self.seconds.is_some();
        let (note, color) = match (row.problem, self.shown_seconds) {
            (Some(problem), _) => (problem.to_string(), PROBLEM),
            (None, Some(left)) if counting => (format!("Starts in {} s", left), MUTED),
            _ => return,
        };
        let mut y = area.y + l.px(l.note_y);
        for text in self.text.wrap(&note, small, room) {
            self.text
                .centred(&mut self.canvas, &text, (middle, y), room, small, color);
            y += line(small);
        }
    }
}

extern "C" {
    fn bootmgr_paint_picker(
        x: u32,
        y: u32,
        width: u32,
        height: u32,
        stride: u32,
        pixels: *const c_void,
    );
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
        // So far only for the devices that power.rs knows
        recovery: power::known(),
        power_off: power::known(),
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

/// Handles the keys and touches and paints what changed. Returns 0, 1 to start
/// the entry `rust_picker_entry` names, 2 to restart into iOS, 3 the same for
/// recovery mode, or 4 to switch the device off.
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
    if let Some(p) = picker.draw() {
        let [x, y, width, height, stride] =
            [p.x, p.y, p.width, p.height, p.stride].map(|v| v as u32);
        let pixels = p.pixels.as_ptr() as *const c_void;
        unsafe { bootmgr_paint_picker(x, y, width, height, stride, pixels) };
    }
    match action {
        Action::None => 0,
        Action::Start => 1,
        Action::Restart => 2,
        Action::Recovery => 3,
        Action::PowerOff => 4,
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
    let entry = unsafe { &*open }
        .picker
        .entry()
        .unwrap_or_default()
        .as_bytes();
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
    open.picker.cleared();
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
            ..Start::default()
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
        assert_eq!(picker.selected, Item::System(0));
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
        assert_eq!(picker.selected, Item::System(0));
        press(&mut picker, 60_500, KEY_UP);
        assert_eq!(picker.selected, Item::System(2));
    }

    /// The middle of a tile.
    fn middle(picker: &Picker, item: Item) -> Option<(usize, usize)> {
        let place = picker.places().into_iter().find(|p| p.0 == item);
        let (_, area) = place.unwrap_or_else(|| panic!("{:?} is not on the screen", item));
        Some((area.x + area.width / 2, area.y + area.height / 2))
    }

    fn tap_item(picker: &mut Picker, item: Item) -> Action {
        let now = picker.now + PAGE_SETTLES;
        assert_eq!(picker.poll(now, 0), Action::None);
        assert_eq!(picker.touch(None), Action::None);
        assert_eq!(picker.touch(middle(picker, item)), Action::None);
        assert_eq!(picker.selected, item);
        picker.touch(None)
    }

    fn tap(picker: &mut Picker, i: usize) -> Action {
        tap_item(picker, Item::System(i))
    }

    /// With touch, and with the tiles for recovery and off.
    fn open_full(systems: &[System], screen: (usize, usize)) -> Picker {
        let mut picker = open(&systems_disk(systems, "", true), screen, "iPadOS").unwrap();
        picker.set_touch(true);
        picker.recovery = true;
        picker.power_off = true;
        picker
    }

    /// Every iPhone, iPod touch and iPad with a chip m1n1 runs on.
    const SCREENS: [((usize, usize), usize); 13] = [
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
    ];

    #[test]
    fn power_off_and_recovery_ask_first() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        for (item, action) in [
            (Item::Recovery, Action::Recovery),
            (Item::PowerOff, Action::PowerOff),
        ] {
            let mut picker = open_full(&systems, IPAD);
            assert_eq!(tap_item(&mut picker, item), Action::None);
            assert!(!picker.counting() && picker.page.text().is_some());
            assert_eq!(tap_item(&mut picker, Item::Back), Action::None);
            assert_eq!((picker.page, picker.selected), (Page::Systems(0), item));
            // No tile of the first screen lies under the button that does it,
            // or two quick taps would be enough
            let first = middle(&picker, item).unwrap();
            assert_eq!(tap_item(&mut picker, item), Action::None);
            assert_eq!(picker.item_at(first), None);
            assert_eq!(tap_item(&mut picker, Item::Confirm), action);
        }
    }

    #[test]
    fn a_second_quick_tap_starts_nothing() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let mut picker = open_full(&systems, IPAD);
        tap_item(&mut picker, Item::PowerOff);
        let back = middle(&picker, Item::Back);
        assert_eq!(tap_item(&mut picker, Item::Back), Action::None);
        // Wherever Back was: every place of the systems' page is as deaf
        let places = picker.places();
        for item in places.iter().map(|p| p.0) {
            for at in [back, middle(&picker, item)] {
                assert_eq!(picker.touch(at), Action::None);
                assert_eq!(picker.touch(None), Action::None);
            }
        }
        assert_eq!(picker.page, Page::Systems(0));
        // Also if it comes in time and stays
        picker.touch(middle(&picker, Item::System(0)));
        let now = picker.now + PAGE_SETTLES;
        picker.poll(now, 0);
        picker.finger = Finger::Lost;
        picker.touch(middle(&picker, Item::System(0)));
        assert_eq!(picker.touch(None), Action::None);
        assert_eq!(tap_item(&mut picker, Item::System(0)), Action::Start);
    }

    #[test]
    fn a_held_volume_key_does_not_take_a_tap_away() {
        let mut picker = open_full(&[installed("Omarchy A"), installed("Debian")], IPAD);
        let debian = middle(&picker, Item::System(1)).unwrap();
        for now in 0..200 {
            picker.poll(now * 10, KEY_DOWN);
            picker.touch(None);
        }
        assert_eq!(picker.touch(Some(debian)), Action::None);
        for now in 200..400 {
            picker.poll(now * 10, KEY_DOWN);
            assert_eq!(picker.touch(Some(debian)), Action::None);
        }
        assert_eq!(picker.touch(None), Action::Start);
        assert_eq!(picker.selected, Item::System(1));
    }

    #[test]
    fn the_keys_reach_everything() {
        let mut picker = open_full(&[installed("Omarchy A"), installed("Debian")], IPAD);
        press(&mut picker, 0, KEY_UP);
        assert_eq!(picker.selected, Item::PowerOff);
        // Two quick presses only go there and back
        assert_eq!(press(&mut picker, 10, KEY_START), Action::None);
        assert_eq!(picker.selected, Item::Back);
        assert_eq!(press(&mut picker, 20, KEY_START), Action::None);
        assert_eq!(picker.selected, Item::PowerOff);
        for (item, action) in [
            (Item::PowerOff, Action::PowerOff),
            (Item::Recovery, Action::Recovery),
        ] {
            while picker.selected != item {
                press(&mut picker, 30, KEY_UP);
            }
            assert_eq!(press(&mut picker, 40, KEY_START), Action::None);
            press(&mut picker, 50, KEY_UP);
            assert_eq!(picker.selected, Item::Confirm);
            assert_eq!(press(&mut picker, 60, KEY_START), action);
            press(&mut picker, 70, KEY_DOWN);
            assert_eq!(press(&mut picker, 80, KEY_START), Action::None);
        }
        // Held keys never go through both steps
        let mut picker = open_full(&[installed("Omarchy A"), installed("Debian")], IPAD);
        press(&mut picker, 0, KEY_UP);
        for now in 100..5000 {
            assert_eq!(picker.poll(now, KEY_START), Action::None);
        }
    }

    #[test]
    fn devices_without_them_offer_neither() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let picker = open(&systems_disk(&systems, "", true), IPAD, "iPadOS").unwrap();
        let items: Vec<Item> = picker.places().iter().map(|p| p.0).collect();
        assert_eq!(items, [0, 1, 2].map(Item::System));
        assert_eq!(picker.choices(), items);
    }

    #[test]
    fn tiles_are_apart_and_on_the_screen() {
        for (screen, _) in SCREENS {
            for count in [1, 2, 3, 4, 5, 8, 9, 20] {
                let systems: Vec<System> = (0..count).map(|_| installed("System")).collect();
                let Some(mut picker) = open_as(
                    &systems_disk(&systems, "", true),
                    screen,
                    "iOS",
                    true,
                    false,
                ) else {
                    panic!("does not open");
                };
                picker.recovery = true;
                picker.power_off = true;
                let mut seen = Vec::new();
                loop {
                    let places = picker.places();
                    for (n, (item, a)) in places.iter().enumerate() {
                        let inside = a.x + a.width <= screen.0 && a.y + a.height <= screen.1;
                        assert!(inside, "{:?} {:?} {:?}", screen, item, a);
                        // A fingertip is about 44 points
                        assert!(a.width.min(a.height) >= picker.layout.px(44));
                        for (other, b) in &places[..n] {
                            let apart = a.x >= b.x + b.width
                                || b.x >= a.x + a.width
                                || a.y >= b.y + b.height
                                || b.y >= a.y + a.height;
                            assert!(apart, "{:?} {:?} {:?}", screen, item, other);
                        }
                        if let Item::System(i) = item {
                            seen.push(*i);
                        }
                    }
                    if seen.len() > count || !places.iter().any(|p| p.0 == Item::More) {
                        break;
                    }
                    tap_item(&mut picker, Item::More);
                }
                // iOS is the last one
                assert_eq!(seen, (0..=count).collect::<Vec<_>>(), "{:?}", screen);
                for page in [Page::Recovery, Page::PowerOff] {
                    picker.turn_to(page, Item::Back);
                    let top = picker.places()[0].1;
                    assert!(top.y + top.height <= picker.layout.footer_top());
                    assert!(picker.page_height() <= picker.layout.footer_top());
                }
            }
        }
    }

    #[test]
    fn texts_fit() {
        for (screen, _) in SCREENS {
            let mut picker = open_full(&[installed("A"), installed("B")], screen);
            let l = picker.layout;
            for page in [Page::Recovery, Page::PowerOff] {
                picker.page = page;
                let (title, lines, _) = page.text().unwrap();
                assert!(picker.text.width(title, l.px(l.title_size)) <= l.width);
                let size = l.px(picker.page_size());
                for text in lines {
                    assert!(
                        picker.text.width(text, size) <= l.width,
                        "{:?} {}",
                        screen,
                        text
                    );
                }
            }
            let (small, room) = (l.px(l.small_size), l.px(l.tile_width - 8));
            for note in [
                "Kernel file damaged",
                "Startup file damaged",
                "Made for another device",
                "System partition missing",
                "Couldn't be started",
                "Starts in 5 s",
            ] {
                let lines = picker.text.wrap(note, small, room);
                let bottom = l.px(l.note_y) + lines.len() * line(small);
                assert!(bottom <= l.px(l.tile_height), "{:?} {}", screen, note);
                assert!(lines.iter().all(|t| picker.text.width(t, small) <= room));
            }
            let small = if l.bar_icon == 0 {
                l.small_size
            } else {
                l.name_size - 2
            };
            let before = if l.bar_icon == 0 { 0 } else { l.bar_icon + 12 };
            let word = picker.text.width("Power off", l.px(small));
            assert!(word + l.px(before + 8) <= l.px(l.bar_width), "{:?}", screen);
        }
    }

    #[test]
    fn only_what_changed_is_painted() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let mut picker = open_full(&systems, IPAD);
        picker.poll(0, 0);
        let mut screen = vec![BACKGROUND; IPAD.0 * IPAD.1];
        let mut paint = |picker: &mut Picker| {
            let p = picker.draw()?;
            for y in 0..p.height {
                let row = &p.pixels[y * p.stride..][..p.width];
                screen[(p.y + y) * IPAD.0 + p.x..][..p.width].copy_from_slice(row);
            }
            let size = p.width * p.height;
            assert!(screen == picker.canvas.pixels);
            Some(size)
        };
        paint(&mut picker).unwrap();
        assert!(paint(&mut picker).is_none());
        // A second less: a few digits
        picker.poll(1500, 0);
        assert!(paint(&mut picker).unwrap() < 5_000);
        press(&mut picker, 1600, KEY_DOWN);
        assert!(paint(&mut picker).unwrap() < IPAD.0 * IPAD.1 / 4);
        // After another picture was on the screen, everything
        picker.cleared();
        assert!(picker.draw().unwrap().height > IPAD.1 / 2);
    }

    #[test]
    fn a_tap_starts_the_system_under_it() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        for screen in [IPAD, IPOD] {
            let mut picker = open(&systems_disk(&systems, "", true), screen, "iPadOS").unwrap();
            assert!(picker.touch_file.is_none());
            picker.set_touch(true);
            assert_eq!(tap(&mut picker, 1), Action::Start);
            assert_eq!(picker.entry(), Some("s01-7.4.0"));
            assert!(!picker.counting());
            assert_eq!(tap(&mut picker, 2), Action::Restart);
            assert_eq!(tap(&mut picker, 0), Action::Start);
        }
    }

    #[test]
    fn the_help_line_fits() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        for screen in [IPAD, IPOD, (750, 1334), (1125, 2436), (768, 1024)] {
            let mut picker = open(&systems_disk(&systems, "", true), screen, "iOS").unwrap();
            for touch in [false, true] {
                picker.set_touch(touch);
                let size = picker.layout.px(picker.layout.small_size);
                let width = picker.text.width(picker.help_text(), size);
                assert!(width <= screen.0, "{:?} {}", screen, touch);
            }
        }
    }

    #[test]
    fn a_finger_that_slides_away_or_was_there_before_starts_nothing() {
        let systems = [installed("Omarchy A"), installed("Debian")];
        let mut picker = open(&systems_disk(&systems, "", true), IPAD, "iPadOS").unwrap();
        picker.set_touch(true);
        let (first, second) = (
            middle(&picker, Item::System(0)),
            middle(&picker, Item::System(1)),
        );
        // There since before the picker opened
        assert_eq!(picker.touch(second), Action::None);
        assert_eq!(
            (picker.touch(None), picker.selected),
            (Action::None, Item::System(0))
        );
        assert!(picker.counting());
        // A finger beside the tiles stops the countdown, but chooses nothing
        assert_eq!(picker.touch(Some((768, 2047))), Action::None);
        assert!(!picker.counting());
        assert_eq!(
            (picker.touch(None), picker.selected),
            (Action::None, Item::System(0))
        );
        // Onto another tile, and back
        for at in [first, second, first, None] {
            assert_eq!(picker.touch(at), Action::None);
        }
        // Beside the list
        for at in [Some((0, 900)), Some((768, 2047)), Some((768, 10)), None] {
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
        let disk = systems_disk(&[installed("Debian"), broken], "", true);
        let mut picker = open(&disk, IPAD, "iPadOS").unwrap();
        picker.set_touch(true);
        assert_eq!(tap(&mut picker, 1), Action::None);
        assert!(picker.rows[1].problem.is_some());
    }

    #[test]
    fn a_long_list_has_pages() {
        let systems: Vec<System> = (0..30).map(|_| installed("System")).collect();
        let mut picker = open_full(&systems, IPAD);
        let per_page = picker.per_page();
        assert!(per_page >= 9);
        // A touch never moves the tiles
        let before = picker.places();
        assert_eq!(tap(&mut picker, 4), Action::Start);
        assert_eq!(picker.places(), before);
        assert_eq!(tap_item(&mut picker, Item::More), Action::None);
        assert_eq!(picker.selected, Item::System(per_page));
        assert_eq!(tap(&mut picker, per_page + 1), Action::Start);
        assert_eq!(picker.entry(), Some("s10-7.4.0"));
        // The keys turn the page by themselves, both ways
        for _ in 0..3 {
            press(&mut picker, 0, KEY_UP);
        }
        assert_eq!(picker.page, Page::Systems(0));
        // After the last page comes the first
        for _ in 0..31usize.div_ceil(per_page) {
            tap_item(&mut picker, Item::More);
        }
        assert_eq!(picker.selected, Item::System(0));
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
        assert_eq!(picker.selected, Item::System(0));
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
        assert_eq!(picker.selected, Item::System(5));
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
        for (screen, scale) in SCREENS {
            let layout = Layout::new(screen.0, screen.1).unwrap();
            assert_eq!(layout.scale, scale, "{:?}", screen);
            let systems: Vec<System> = (0..20)
                .map(|_| installed("A system with quite a long name indeed"))
                .collect();
            let mut picker = open(&systems_disk(&systems, "", true), screen, "iOS").unwrap();
            for step in 0..23 {
                let p = picker.draw().unwrap();
                assert!(p.x + p.width <= screen.0 && p.y + p.height <= screen.1);
                assert!(p.pixels.len() >= (p.height - 1) * p.stride + p.width);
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

    /// The whole screen as a PPM file.
    fn picture(picker: &mut Picker) -> Vec<u8> {
        picker.dirty = true;
        picker.draw();
        let (w, h) = (picker.canvas.width, picker.canvas.height);
        let mut out = format!("P6 {} {} 255\n", w, h).into_bytes();
        for &p in &picker.canvas.pixels {
            out.extend(channels(p).map(|c| c as u8));
        }
        out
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
            std::fs::write(format!("{}/{}.ppm", dir, name), picture(picker)).unwrap();
        };
        let two = [system("Omarchy A"), system("Debian")];
        for (screen, apple, name) in [(IPOD, "iOS", "ipod"), (IPAD, "iPadOS", "ipad")] {
            let mut picker = open(&systems_disk(&two, "", true), screen, apple).unwrap();
            picker.recovery = true;
            picker.power_off = true;
            picker.set_touch(true);
            picker.poll(0, 0);
            save(&mut picker, &format!("{}-default", name));
            press(&mut picker, 10, KEY_DOWN);
            save(&mut picker, &format!("{}-chosen", name));
            picker.rows[1].problem = Some("Kernel file missing");
            picker.dirty = true;
            save(&mut picker, &format!("{}-problem", name));
            for (page, end) in [(Page::Recovery, "recovery"), (Page::PowerOff, "off")] {
                picker.turn_to(page, Item::Back);
                save(&mut picker, &format!("{}-{}", name, end));
            }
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
