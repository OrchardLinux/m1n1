// SPDX-License-Identifier: MIT
//! Talking to the touch chip's program once it runs. Numbers are
//! little-endian; a command has 16 bytes, the last two their sum.

use super::{Chip, Error, FAST, SLOW};
use alloc::{vec, vec::Vec};

const COMMAND: usize = 16;
/// More than any report or frame has.
const MOST: usize = 4096;
const TRIES: usize = 5;
/// The program sleeps unless it was woken this recently.
const AWAKE_MS: u64 = 100;

fn sum(bytes: &[u8]) -> u16 {
    bytes
        .iter()
        .fold(0, |sum, &byte| sum.wrapping_add(byte as u16))
}

fn u16_at(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

fn command(head: &[u8]) -> [u8; COMMAND] {
    let mut out = [0; COMMAND];
    out[..head.len()].copy_from_slice(head);
    let sum = sum(&out).to_le_bytes();
    out[14..].copy_from_slice(&sum);
    out
}

/// Whether the last two bytes are the sum of those before.
fn intact(bytes: &[u8]) -> bool {
    bytes.len() >= 2 && sum(&bytes[..bytes.len() - 2]) == u16_at(bytes, bytes.len() - 2)
}

/// The length in the short answer to `EB`. On this iPad it can come a byte
/// late, and then ends with half its sum.
fn frame_length(answer: &[u8; COMMAND]) -> Option<usize> {
    if answer[0] == 0xe1 && intact(answer) {
        return Some(u16_at(answer, 1) as usize);
    }
    (answer[0] <= 3 && answer[1] == 0xe1 && sum(&answer[1..15]) as u8 == answer[15])
        .then(|| u16_at(answer, 2) as usize)
}

pub struct Program {
    woken: Option<u64>,
    /// 1 or 2, and changes after each good frame.
    tag: u8,
    buf: Vec<u8>,
}

impl Program {
    pub fn new() -> Program {
        Program {
            woken: None,
            tag: 1,
            buf: vec![0; MOST],
        }
    }

    pub fn wake<C: Chip>(&mut self, chip: &mut C) -> Result<(), Error> {
        chip.transfer(&command(&[0xee]), &mut [], FAST)?;
        chip.delay_us(2000);
        self.woken = Some(chip.now_ms());
        Ok(())
    }

    fn keep_awake<C: Chip>(&mut self, chip: &mut C) -> Result<(), Error> {
        let now = chip.now_ms();
        match self.woken {
            Some(woken) if now - woken < AWAKE_MS => Ok(()),
            _ => self.wake(chip),
        }
    }

    /// Sends a command twice; the second answer counts.
    fn twice<C: Chip>(&mut self, chip: &mut C, head: &[u8]) -> Result<[u8; COMMAND], Error> {
        let command = command(head);
        let mut answer = [0; COMMAND];
        self.keep_awake(chip)?;
        for _ in 0..2 {
            chip.transfer(&command, &mut answer, FAST)?;
            chip.delay_us(25);
        }
        if answer[0] != head[0] || !intact(&answer) {
            return Err(Error::Damaged);
        }
        Ok(answer)
    }

    /// Whether the program runs and speaks the language used here.
    pub fn greet<C: Chip>(&mut self, chip: &mut C) -> Result<(), Error> {
        for _ in 0..4 {
            if let Ok(answer) = self.twice(chip, &[0xe2]) {
                return match answer[2] {
                    1 => Ok(()),
                    _ => Err(Error::Unknown),
                };
            }
            chip.delay_us(3000);
        }
        Err(Error::Damaged)
    }

    fn report_once<C: Chip>(&mut self, chip: &mut C, id: u8) -> Result<Vec<u8>, Error> {
        let info = self.twice(chip, &[0xe3, id])?;
        let len = u16_at(&info, 3) as usize;
        if info[2] != 0 || len + 5 > MOST {
            return Err(Error::Damaged);
        }
        let short = len < 12;
        let kind = if short { 0xe6 } else { 0xe7 };
        let [low, high] = (len as u16).to_le_bytes();
        let mut ask = command(&[kind, id, 0, low, high]);
        self.keep_awake(chip)?;
        chip.transfer(&ask, &mut [], FAST)?;
        chip.delay_us(25);
        // The second one keeps the first one's sum.
        ask[2] = 1;
        let (size, speed) = if short {
            (COMMAND, FAST)
        } else {
            (len + 5, SLOW)
        };
        let mut second = vec![0; size];
        second[..5].copy_from_slice(&ask[..5]);
        second[size - 2..].copy_from_slice(&ask[14..]);
        let answer = &mut self.buf[..size];
        chip.transfer(&second, answer, speed)?;
        chip.delay_us(25);
        if answer[0] != kind || !intact(answer) {
            return Err(Error::Damaged);
        }
        Ok(answer[3..3 + len].to_vec())
    }

    pub fn report<C: Chip>(&mut self, chip: &mut C, id: u8) -> Result<Vec<u8>, Error> {
        for _ in 0..TRIES {
            chip.delay_us(2000);
            match self.report_once(chip, id) {
                Err(Error::Damaged) => continue,
                result => return result,
            }
        }
        Err(Error::Damaged)
    }

    /// The next touch report, if there is one.
    pub fn frame<C: Chip>(&mut self, chip: &mut C) -> Result<Option<&[u8]>, Error> {
        let mut answer = [0; COMMAND];
        chip.transfer(&command(&[0xeb, self.tag]), &mut answer, FAST)?;
        chip.delay_us(25);
        let size = match frame_length(&answer) {
            None => return Err(Error::Damaged),
            Some(0) => return Ok(None),
            Some(len) => len + 5,
        };
        if size > MOST || size < 7 {
            return Err(Error::Damaged);
        }
        let mut ask = vec![0; size];
        ask[..3].copy_from_slice(&[0xeb, self.tag, 1]);
        let ask_sum = sum(&ask[..3]).to_le_bytes();
        ask[size - 2..].copy_from_slice(&ask_sum);
        let frame = &mut self.buf[..size];
        chip.transfer(&ask, frame, SLOW)?;
        chip.delay_us(25);
        if !matches!(frame[0], 0xea | 0xeb)
            || u16_at(frame, 2) as usize + 5 != size
            || sum(&frame[..5]) as u8 != 0
            || !intact(&frame[5..])
        {
            return Err(Error::Damaged);
        }
        self.tag = 3 - self.tag;
        Ok(Some(&frame[5..size - 2]))
    }
}

/// A finger on the glass, in the chip's own units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Finger {
    pub id: u8,
    pub x: i16,
    pub y: i16,
}

/// The fingers that touch, or `None` if this isn't a touch report.
pub fn fingers(report: &[u8]) -> Option<Vec<Finger>> {
    if !matches!(report.first()?, 0x43..=0x45) || report.len() < 22 {
        return None;
    }
    let (header, other) = (report[2] as usize, u16_at(report, 14) as usize);
    let (count, size) = (report[16] as usize, report[17] as usize);
    if header < 22 {
        return None;
    }
    if count == 0 {
        return Some(Vec::new());
    }
    if size < 20 {
        return None;
    }
    let start = header + other;
    let all = report.get(start..start + count * size)?;
    let touching = all.chunks_exact(size).filter(|f| matches!(f[1], 3 | 4));
    let finger = |f: &[u8]| Finger {
        id: f[0],
        x: u16_at(f, 4) as i16,
        y: u16_at(f, 6) as i16,
    };
    Some(touching.map(finger).collect())
}

/// The chip's positions at the edges of the screen, from report `D9`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Area {
    low: (i32, i32),
    high: (i32, i32),
}

impl Area {
    /// `None` while the chip doesn't know yet, which it says with zeros.
    pub fn new(report: &[u8]) -> Option<Area> {
        if report.len() < 16 {
            return None;
        }
        let limit = |at| u16_at(report, at) as i16 as i32;
        let area = Area {
            low: (limit(8), limit(10)),
            high: (limit(12), limit(14)),
        };
        (area.low.0 < area.high.0 && area.low.1 < area.high.1).then_some(area)
    }

    /// The pixel under a finger; the chip counts y from the bottom.
    pub fn pixel(&self, finger: Finger, (width, height): (usize, usize)) -> (usize, usize) {
        let scale = |at: i16, low: i32, high: i32, size: usize| {
            let last = size as i64 - 1;
            let pixel = (at as i64 - low as i64) * last / (high - low) as i64;
            pixel.clamp(0, last) as usize
        };
        let x = scale(finger.x, self.low.0, self.high.0, width);
        let y = scale(finger.y, self.low.1, self.high.1, height);
        (x, height - 1 - y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::touch::sim;

    #[test]
    fn late_answers_are_understood() {
        let mut plain = [0u8; 16];
        plain[..3].copy_from_slice(&[0xe1, 0x40, 0x01]);
        let total = sum(&plain[..14]).to_le_bytes();
        plain[14..].copy_from_slice(&total);
        assert_eq!(frame_length(&plain), Some(0x140));
        let mut late = [2u8; 16];
        late[1..].copy_from_slice(&plain[..15]);
        assert_eq!(frame_length(&late), Some(0x140));
        late[5] ^= 1;
        assert_eq!(frame_length(&late), None);
        assert_eq!(frame_length(&[0; 16]), None);
        assert_eq!(frame_length(&[0xff; 16]), None);
    }

    #[test]
    fn no_report_makes_it_read_outside() {
        let good = sim::report(&[(1, 4, 100, 200), (2, 4, -5, 6)], 8);
        let found = fingers(&good).unwrap();
        assert_eq!(found[1], Finger { id: 2, x: -5, y: 6 });
        for len in 0..good.len() {
            let _ = fingers(&good[..len]);
        }
        assert_eq!(fingers(&good[..good.len() - 1]), None);
        for at in 0..30 {
            for value in [0, 1, 0x7f, 0xff] {
                let mut bad = good.clone();
                bad[at] = value;
                let _ = fingers(&bad);
            }
        }
    }

    #[test]
    fn corners_are_corners() {
        let area = Area::new(&sim::limits(-100, -50, 14600, 19500)).unwrap();
        let at = |x, y| area.pixel(Finger { id: 0, x, y }, (1536, 2048));
        assert_eq!(at(-100, 19500), (0, 0));
        assert_eq!(at(14600, -50), (1535, 2047));
        assert_eq!(at(-3000, 32000), (0, 0));
        assert_eq!(at(7250, 9725), (767, 1024));
        assert_eq!(Area::new(&[0; 16]), None);
        assert_eq!(Area::new(&[1; 15]), None);
    }
}
