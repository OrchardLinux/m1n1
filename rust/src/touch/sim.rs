// SPDX-License-Identifier: MIT
//! A touch chip for the tests, which follows its description strictly: it
//! panics where the real one would stay silent for no visible reason.

use super::{Chip, Error, Line, FAST};
use alloc::{collections::VecDeque, rc::Rc, vec, vec::Vec};
use core::cell::{RefCell, RefMut};

const CALIBRATION_AT: u32 = 0x1000_9000;
const PROGRAM_AT: u32 = 0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    LoadRefused(u32),
    LimitsMissing(u32),
    DamagedReports(u32),
    DamagedFrames(u32),
    NoChip,
    NoChipOnce,
    Bus,
}

#[derive(Default)]
pub struct State {
    us: u64,
    reset: bool,
    analog: bool,
    digital: bool,
    clock: bool,
    selected: bool,
    off_since: Option<u64>,
    released: u64,
    pub power_ons: u32,
    fault: Option<Fault>,
    late: bool,
    // The loader
    answer: Vec<u8>,
    asked_at: u64,
    pub loaded_calibration: Vec<u8>,
    program: Vec<u8>,
    registers: Vec<(u32, u32)>,
    calibrated: bool,
    pub running: bool,
    // The program
    running_since: u64,
    woken: u64,
    last: Vec<u8>,
    tag: u8,
    frames: VecDeque<Vec<u8>>,
}

impl State {
    pub fn is_off(&self) -> bool {
        self.reset && !self.analog && !self.digital && !self.clock
    }

    fn forget(&mut self) {
        self.running = false;
        self.loaded_calibration.clear();
        self.program.clear();
        self.registers.clear();
        self.calibrated = false;
        self.last.clear();
        self.frames.clear();
        self.tag = 1;
    }

    fn count(&mut self, wanted: fn(u32) -> Fault) -> bool {
        let left = match self.fault {
            Some(
                Fault::LoadRefused(n)
                | Fault::LimitsMissing(n)
                | Fault::DamagedReports(n)
                | Fault::DamagedFrames(n),
            ) => n,
            _ => return false,
        };
        if self.fault != Some(wanted(left)) {
            return false;
        }
        self.fault = (left > 1).then(|| wanted(left - 1));
        true
    }
}

#[derive(Clone)]
pub struct Sim(Rc<RefCell<State>>);

fn be32(bytes: &[u8]) -> u32 {
    let half = |at: usize| u16::from_be_bytes([bytes[at], bytes[at + 1]]) as u32;
    half(2) << 16 | half(0)
}

fn sum(bytes: &[u8]) -> u32 {
    bytes.iter().map(|&b| b as u32).sum()
}

fn seal(bytes: &mut [u8]) {
    let at = bytes.len() - 2;
    let total = (sum(&bytes[..at]) as u16).to_le_bytes();
    bytes[at..].copy_from_slice(&total);
}

/// A load command, built independently of the driver's.
fn load(address: u32, data: &[u8]) -> Vec<u8> {
    let mut head = ((data.len() / 4) as u16).to_be_bytes().to_vec();
    head.extend((address as u16).to_be_bytes());
    head.extend(((address >> 16) as u16).to_be_bytes());
    let check = sum(&head) as u16;
    let mut out = vec![0x18, 0xe1, 0x30, 0x01];
    out.extend(head);
    out.extend(check.to_be_bytes());
    out.extend(data.chunks(2).flat_map(|p| [p[1], p[0]]));
    let total = sum(data);
    out.extend((total as u16).to_be_bytes());
    out.extend(((total >> 16) as u16).to_be_bytes());
    out
}

fn program() -> Vec<u8> {
    (0..59_272u32).map(|i| (i * 31 >> 3) as u8).collect()
}

pub fn calibration() -> Vec<u8> {
    (0..1024u32).map(|i| (i * 13 + 5) as u8).collect()
}

/// A made-up file in the real one's form.
pub fn firmware() -> Vec<u8> {
    let mut out = b"Z2FW\x01\0\0\0".to_vec();
    let mut record = |kind: u32, content: &[u8]| {
        out.extend(kind.to_le_bytes());
        out.extend((content.len() as u32).to_le_bytes());
        out.extend(content);
    };
    record(4, &[0; 44]);
    let mut ask = CALIBRATION_AT.to_le_bytes().to_vec();
    ask.extend(1024u32.to_le_bytes());
    ask.extend(0u32.to_le_bytes());
    record(6, &ask);
    record(1, &load(PROGRAM_AT, &program()));
    out
}

pub fn limits(low_x: i16, low_y: i16, high_x: i16, high_y: i16) -> Vec<u8> {
    let mut out = 14745u32.to_le_bytes().to_vec();
    out.extend(19657u32.to_le_bytes());
    for limit in [low_x, low_y, high_x, high_y] {
        out.extend(limit.to_le_bytes());
    }
    out
}

/// A touch report with `other` bytes between header and fingers.
pub fn report(fingers: &[(u8, u8, i16, i16)], other: usize) -> Vec<u8> {
    let mut out = vec![0u8; 24 + other];
    out[0] = 0x44;
    out[2] = 24;
    out[14] = other as u8;
    out[16] = fingers.len() as u8;
    out[17] = 28;
    for &(id, state, x, y) in fingers {
        let mut finger = [0u8; 28];
        finger[..2].copy_from_slice(&[id, state]);
        finger[4..6].copy_from_slice(&x.to_le_bytes());
        finger[6..8].copy_from_slice(&y.to_le_bytes());
        out.extend(finger);
    }
    out
}

impl Sim {
    pub fn new() -> Sim {
        Sim(Rc::new(RefCell::new(State {
            // As Linux may leave it
            analog: true,
            digital: true,
            clock: true,
            us: 5_000_000,
            ..Default::default()
        })))
    }

    pub fn state(&self) -> RefMut<'_, State> {
        self.0.borrow_mut()
    }

    pub fn fault(&self, fault: Fault) {
        self.state().fault = Some(fault);
    }

    pub fn late(&self, late: bool) {
        self.state().late = late;
    }

    pub fn touches(&self, fingers: &[(u8, u8, i16, i16)]) {
        let report = report(fingers, 8);
        let mut frame = vec![0xea, 0];
        frame.extend((report.len() as u16 + 2).to_le_bytes());
        frame.push(0u8.wrapping_sub(sum(&frame) as u8));
        frame.extend(&report);
        frame.extend((sum(&report) as u16).to_le_bytes());
        self.state().frames.push_back(frame);
    }
}

fn answer_loader(s: &mut State, tx: &[u8]) -> Vec<u8> {
    let mut rx = vec![0; tx.len()];
    let dead = matches!(s.fault, Some(Fault::NoChip | Fault::NoChipOnce));
    if dead {
        return rx;
    }
    let mut reply: Vec<u8> = Vec::new();
    match tx[..2] {
        [0x1a, 0xa1] => {
            assert!(s.us - s.asked_at >= 500, "asked too early");
            let n = s.answer.len().min(rx.len());
            rx[..n].copy_from_slice(&s.answer[..n]);
            s.answer.clear();
            return rx;
        }
        [0x19, 0xc1] => {}
        [0x1c, 0x73] => {
            assert_eq!(tx.len(), 8);
            assert_eq!(be32(&tx[2..]), 0x1000_8ffc);
            assert_eq!(sum(&tx[2..6]) as u16, u16::from_be_bytes([tx[6], tx[7]]));
            reply = vec![0x18, 0xe1, 0x11, 0xa1, 0x43, 0x4d, 0, 0];
        }
        [0x1e, 0x33] => {
            assert_eq!(tx.len(), 16);
            assert_eq!(sum(&tx[2..14]) as u16, u16::from_be_bytes([tx[14], tx[15]]));
            assert_eq!(be32(&tx[6..]), !0);
            s.registers.push((be32(&tx[2..]), be32(&tx[10..])));
            reply = vec![0x4a, 0xd1];
        }
        [0x18, 0xe1] => {
            assert_eq!(tx[2..4], [0x30, 0x01]);
            let words = u16::from_be_bytes([tx[4], tx[5]]) as usize;
            assert_eq!(tx.len(), 12 + 4 * words + 4);
            assert_eq!(sum(&tx[4..10]) as u16, u16::from_be_bytes([tx[10], tx[11]]));
            let swapped = &tx[12..tx.len() - 4];
            let data: Vec<u8> = swapped.chunks(2).flat_map(|p| [p[1], p[0]]).collect();
            assert_eq!(sum(&data), be32(&tx[tx.len() - 4..]));
            if s.count(Fault::LoadRefused) {
                reply = vec![0x49, 0x69];
            } else {
                match be32(&tx[6..]) {
                    PROGRAM_AT => {
                        assert_eq!(s.loaded_calibration, calibration(), "its order");
                        s.program = data;
                    }
                    address => {
                        assert!(data.len() <= 1008);
                        let at = (address - CALIBRATION_AT) as usize;
                        assert_eq!(at, s.loaded_calibration.len());
                        s.loaded_calibration.extend(data);
                    }
                }
                reply = vec![0x4b, 0xc1];
            }
        }
        [0x1f, 0x01] => {
            s.calibrated = true;
            reply = vec![0x1f, 0x01];
        }
        [0x1d, 0x53] => {
            assert_eq!(be32(&tx[2..]), 0x1000_3400);
            assert_eq!(tx[6..10], [0, 1, 0, 0]);
            assert_eq!(sum(&tx[2..10]) as u16, u16::from_be_bytes([tx[10], tx[11]]));
            assert!(s.calibrated && s.program == program());
            let wanted = [
                (0x1000_3060, 6068),
                (0x1000_305c, 0x20),
                (0x1000_3058, 6),
                (0x1000_3000, 3),
                (0x1000_3518, 1),
            ];
            assert_eq!(s.registers, wanted);
            s.running = true;
            s.running_since = s.us;
        }
        _ => panic!("the loader doesn't know {:02x?}", &tx[..2]),
    }
    s.answer = reply;
    s.asked_at = s.us;
    rx
}

fn content(s: &mut State, id: u8) -> Vec<u8> {
    match id {
        0xd1 => vec![22],
        0xd3 => vec![1, 40, 30, 1, 2],
        0xd0 | 0xa1 => vec![7; 30],
        0xd9 if s.count(Fault::LimitsMissing) => vec![0; 16],
        0xd9 => limits(0, 0, 14745, 19657),
        _ => panic!("no report {:#x}", id),
    }
}

fn answer_program(s: &mut State, tx: &[u8], hz: u32) -> Vec<u8> {
    assert!(s.us - s.running_since >= 42_000, "it isn't up yet");
    let mut rx = vec![0u8; tx.len()];
    let first = tx.len() == 16 && sum(&tx[..14]) as u16 == u16::from_le_bytes([tx[14], tx[15]]);
    if tx[0] != 0xeb && tx[0] != 0xee {
        assert!(s.us - s.woken < 110_000, "it sleeps");
    }
    let last = core::mem::replace(&mut s.last, tx.to_vec());
    match tx[0] {
        0xee => s.woken = s.us,
        0xe2 | 0xe3 => {
            assert!(first);
            rx[0] = tx[0];
            if last == tx {
                if tx[0] == 0xe2 {
                    rx[2..5].copy_from_slice(&[1, 0, 8]);
                } else {
                    let len = match tx[1] {
                        0xd9 => 16,
                        id => content(s, id).len(),
                    };
                    rx[3] = len as u8;
                }
                seal(&mut rx);
                if s.count(Fault::DamagedReports) {
                    rx[5] ^= 0x40;
                }
                s.last.clear();
            }
        }
        0xe6 | 0xe7 if first && tx[2] == 0 => {}
        0xe6 | 0xe7 => {
            assert_eq!((tx[2], last[2]), (1, 0));
            assert_eq!((&tx[..2], &tx[3..5]), (&last[..2], &last[3..5]));
            assert_eq!(tx[tx.len() - 2..], last[14..]);
            let data = content(s, tx[1]);
            assert_eq!(tx[0] == 0xe6, data.len() < 12);
            let size = if tx[0] == 0xe6 { 16 } else { data.len() + 5 };
            assert_eq!(tx.len(), size);
            assert_eq!(hz == FAST, tx[0] == 0xe6);
            rx[0] = tx[0];
            rx[3..3 + data.len()].copy_from_slice(&data);
            seal(&mut rx);
        }
        0xeb if first && tx[2] == 0 => {
            assert_eq!(tx[1], s.tag);
            rx[0] = 0xe1;
            if let Some(frame) = s.frames.front() {
                let len = (frame.len() as u16 - 5).to_le_bytes();
                rx[1..3].copy_from_slice(&len);
            }
            seal(&mut rx);
            if s.late {
                rx.rotate_right(1);
                rx[0] = 3;
            }
        }
        0xeb => {
            assert_eq!((tx[1], tx[2], hz), (s.tag, 1, super::SLOW));
            let check = u16::from_le_bytes([tx[tx.len() - 2], tx[tx.len() - 1]]);
            assert_eq!(check, sum(&tx[..3]) as u16);
            let frame = s.frames.front().unwrap().clone();
            assert_eq!(frame.len(), tx.len());
            rx = frame;
            if s.count(Fault::DamagedFrames) {
                rx[9] ^= 0x10;
            } else {
                s.frames.pop_front();
                s.tag = 3 - s.tag;
            }
        }
        _ => panic!("the program doesn't know {:#x}", tx[0]),
    }
    rx
}

impl Chip for Sim {
    fn set(&mut self, line: Line, on: bool) -> Result<(), Error> {
        let mut s = self.state();
        match line {
            Line::Reset => {
                if s.reset && !on {
                    assert!(s.analog && s.digital && s.clock && s.selected);
                    s.released = s.us;
                    s.forget();
                }
                s.reset = on;
            }
            Line::AnalogSupply => {
                if on && !s.analog {
                    assert!(s.reset);
                    let off = s.off_since.expect("it was never off");
                    assert!(s.us - off >= 200_000, "off for {} us", s.us - off);
                    s.power_ons += 1;
                    if s.fault == Some(Fault::NoChipOnce) && s.power_ons == 2 {
                        s.fault = None;
                    }
                }
                s.analog = on;
            }
            Line::DigitalSupply => {
                assert!(!on || s.analog, "analog comes first");
                s.digital = on;
            }
            Line::Clock => s.clock = on,
            Line::Select => s.selected = on,
        }
        if s.is_off() {
            let now = s.us;
            s.off_since.get_or_insert(now);
            s.forget();
        } else if s.analog && s.reset {
            s.off_since = None;
        }
        Ok(())
    }

    fn attention(&mut self) -> bool {
        !self.state().frames.is_empty()
    }

    fn transfer(&mut self, tx: &[u8], rx: &mut [u8], hz: u32) -> Result<(), Error> {
        let mut s = self.state();
        if s.fault == Some(Fault::Bus) {
            return Err(Error::Bus(crate::spi::Error::Timeout));
        }
        assert!(s.selected && s.analog && s.digital && s.clock);
        let answer = if s.reset {
            assert!(matches!(tx[0], 0x19 | 0x1a), "it is held in reset");
            vec![0; tx.len()]
        } else if s.running {
            answer_program(&mut s, tx, hz)
        } else {
            assert!(s.us - s.released >= 15_000);
            answer_loader(&mut s, tx)
        };
        s.us += 20 + tx.len() as u64 * 8_000_000 / hz as u64;
        let n = rx.len().min(answer.len());
        rx[..n].copy_from_slice(&answer[..n]);
        Ok(())
    }

    fn delay_us(&mut self, us: u32) {
        self.state().us += us as u64;
    }

    fn now_ms(&mut self) -> u64 {
        self.state().us / 1000
    }
}
