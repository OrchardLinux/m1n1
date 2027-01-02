// SPDX-License-Identifier: MIT
//! Switches the device off through its power chip. So far only the iPad Air 2
//! (J81 and J82), whose Dialog D2207 is on I2C bus 0.
//!
//! The chip is prepared first and asked last. Some registers keep their value
//! while the device is off or restarts, and its boot program reads them, so if
//! the device stays on, they get their old values back.
//!
//! With a charger the device is not switched off: it restarts, with a note that
//! leaves the rest to its boot program. An iPad Air 2 with a computer's cable
//! then stayed dark until the top button was held.
#![cfg_attr(target_arch = "arm", allow(dead_code))] // no 32-bit device is known yet

use alloc::vec::Vec;

/// The power chip's one-byte registers. `None` is a failure.
trait Chip {
    fn read(&mut self, register: u16) -> Option<u8>;
    fn write(&mut self, register: u16, value: u8) -> Option<()>;
    fn wait_ms(&mut self, ms: u32);
}

/// Bit 0 asks for off, bit 1 for sleep.
const REQUEST: u16 = 0x10;
const REQUEST_OFF: u8 = 1 << 0;
const REQUEST_SLEEP: u8 = 1 << 1;
/// What happened since the last look, such as a pressed key; it could start
/// the device again. Reading clears it.
const EVENTS: core::ops::RangeInclusive<u16> = 0x50..=0x5d;
/// Which events are ignored, a bit each.
const MASK: u16 = 0x70;
const MASK_OFF: [u8; 14] = [
    0xf2, 0xf0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe, 0x00, 0x00,
];
/// The screen light's output.
const LIGHT: u16 = 0x604;
/// Notes for the boot program.
const STAGES: [u16; 2] = [0x4001, 0x4003];
const NOTE: u16 = 0x400f;
const NOTE_KEEP: u8 = 0x27;
const NOTE_CHARGER: u8 = 1 << 7 | 1 << 4;

/// The clock's alarm, which could start the device; 1 is off.
const ALARM: u16 = 0x5c4;
const ALARM_OFF: u8 = 1;
/// What is connected now, a bit each. Reading changes nothing.
const INPUTS: u16 = 0x60;
/// In INPUTS: a charging source, and power on USB. Seen with a
/// computer's cable on an iPad Air 2; either one counts as a charger:
/// a needless restart does no harm.
const CHARGER: u8 = 1 << 0 | 1 << 3;

/// The settings of the chip's 21 pins. Those from 0x60 on are inputs, and their
/// bit 1 lets them start the device.
const PINS: [u16; 21] = [
    0x400, 0x401, 0x402, 0x403, 0x404, 0x405, 0x406, 0x407, 0x408, 0x409, 0x40a, 0x40b, 0x40c,
    0x40d, 0x40e, 0x40f, 0x410, 0x413, 0x416, 0x419, 0x41c,
];
const PIN_INPUT: u8 = 0x60;
const PIN_STARTS: u8 = 1 << 1;

/// How long the chip may take to switch off.
const OFF_WITHIN_MS: u32 = 5000;

/// Tries of each access: the bus can fail once.
const TRIES: usize = 3;

struct Change<'a, C: Chip> {
    chip: &'a mut C,
    old: Vec<(u16, u8)>,
}

impl<C: Chip> Change<'_, C> {
    fn read(&mut self, register: u16) -> Option<u8> {
        (0..TRIES).find_map(|_| self.chip.read(register))
    }

    fn set(&mut self, register: u16, value: impl FnOnce(u8) -> u8) -> Option<()> {
        let old = self.read(register)?;
        let new = value(old);
        // Before the write, as one that seems to fail may have arrived
        self.old.push((register, old));
        (0..TRIES).find_map(|_| self.chip.write(register, new))
    }

    /// Sets the registers that `which` names back, the last one first. Whether
    /// that worked: each is read again, as the boot program depends on them.
    fn undo(&mut self, which: impl Fn(u16) -> bool) -> bool {
        let mut done = true;
        for i in (0..self.old.len()).rev() {
            let (register, mut value) = self.old[i];
            if !which(register) {
                continue;
            }
            self.old.remove(i);
            if register == REQUEST {
                value &= !(REQUEST_OFF | REQUEST_SLEEP); // or it asks again
            }
            done &= (0..TRIES).any(|_| {
                let _ = self.chip.write(register, value);
                self.chip.read(register) == Some(value)
            });
        }
        done
    }

    fn charger(&mut self) -> Option<bool> {
        Some(self.read(INPUTS)? & CHARGER != 0)
    }

    /// Asks for off. With a charger it only leaves the note, and is true.
    fn ask(&mut self) -> Option<bool> {
        self.set(LIGHT, |_| 0)?;
        for (register, value) in (MASK..).zip(MASK_OFF) {
            self.set(register, |_| value)?;
        }
        self.set(ALARM, |_| ALARM_OFF)?;
        for register in STAGES {
            self.set(register, |_| 0)?;
        }
        if !self.charger()? {
            self.set(NOTE, |old| old & NOTE_KEEP)?;
            for register in PINS {
                self.set(register, |old| match old {
                    PIN_INPUT.. => old & !PIN_STARTS,
                    _ => old,
                })?;
            }
            for register in EVENTS {
                self.read(register)?;
            }
            // It may have been connected meanwhile. Nothing may come between
            // this look and the request
            if !self.charger()? {
                self.set(REQUEST, |old| old & !REQUEST_SLEEP | REQUEST_OFF)?;
                return Some(false);
            }
            if !self.undo(|register| PINS.contains(&register)) {
                return None;
            }
        }
        self.set(NOTE, |old| old & NOTE_KEEP | NOTE_CHARGER)?;
        Some(true)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StillOn {
    /// There is a charger. The boot program has its note, so restart now; the
    /// screen's light is off.
    Charger,
    /// It didn't answer, and got no request.
    Silent,
    /// It got the request and did nothing.
    Ignored,
    /// One of these, and its registers couldn't be set back.
    Changed,
}

/// Returns only if the device stays on. Everything else has to be stopped.
fn switch_off(chip: &mut impl Chip) -> StillOn {
    let mut change = Change {
        chip,
        old: Vec::new(),
    };
    let (result, undone) = match change.ask() {
        Some(true) => {
            let stays =
                |register| register == LIGHT || register == NOTE || STAGES.contains(&register);
            (StillOn::Charger, change.undo(|register| !stays(register)))
        }
        Some(false) => {
            change.chip.wait_ms(OFF_WITHIN_MS);
            (StillOn::Ignored, change.undo(|_| true))
        }
        None => (StillOn::Silent, change.undo(|_| true)),
    };
    if undone {
        result
    } else {
        StillOn::Changed
    }
}

#[cfg(all(target_arch = "aarch64", not(test)))]
mod device {
    use super::{switch_off, Chip, StillOn};
    use crate::println;
    use crate::touch;
    use core::ffi::{c_char, c_int, c_void};

    const ADDRESS: u8 = 0x3c;

    extern "C" {
        fn udelay(us: u32);
        fn i2c_init(path: *const c_char) -> *mut c_void;
        fn i2c_shutdown(i2c: *mut c_void);
        fn i2c_read_reg16_8(i2c: *mut c_void, addr: u8, reg: u16, val: *mut u8) -> c_int;
        fn i2c_write_reg16_8(i2c: *mut c_void, addr: u8, reg: u16, val: u8) -> c_int;
    }

    struct D2207(*mut c_void);

    impl Chip for D2207 {
        fn read(&mut self, register: u16) -> Option<u8> {
            let mut value = 0;
            let failed = unsafe { i2c_read_reg16_8(self.0, ADDRESS, register, &mut value) } != 0;
            (!failed).then_some(value)
        }

        fn write(&mut self, register: u16, value: u8) -> Option<()> {
            let failed = unsafe { i2c_write_reg16_8(self.0, ADDRESS, register, value) } != 0;
            (!failed).then_some(())
        }

        fn wait_ms(&mut self, ms: u32) {
            unsafe { udelay(ms * 1000) }
        }
    }

    /// Whether this device can be switched off from here.
    pub fn known() -> bool {
        touch::file().is_some()
    }

    /// Returns if the device stays on: true if that is because of a charger,
    /// and it has to restart without a word, as the screen's light is off.
    #[no_mangle]
    pub extern "C" fn rust_power_off() -> bool {
        if !known() {
            println!("power: not known how to switch this device off");
            return false;
        }
        let i2c = unsafe { i2c_init(c"/arm-io/i2c0".as_ptr()) };
        if i2c.is_null() {
            println!("power: no bus to the power chip");
            return false;
        }
        let result = switch_off(&mut D2207(i2c));
        match result {
            StillOn::Charger => println!("power: a charger is connected, restarting"),
            StillOn::Silent => println!("power: the power chip does not answer"),
            StillOn::Ignored => println!("power: the power chip ignores the request"),
            StillOn::Changed => println!("power: the power chip could not be set back"),
        }
        unsafe { i2c_shutdown(i2c) };
        result == StillOn::Charger
    }
}

#[cfg(all(target_arch = "aarch64", not(test)))]
pub use device::known;

#[cfg(not(all(target_arch = "aarch64", not(test))))]
pub fn known() -> bool {
    false
}

#[cfg(all(not(target_arch = "aarch64"), not(test)))]
#[no_mangle]
pub extern "C" fn rust_power_off() -> bool {
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::BTreeMap;

    /// Registers start with any values that tell them apart. `works` accesses succeed.
    struct Sim {
        registers: BTreeMap<u16, u8>,
        writes: Vec<(u16, u8)>,
        reads: Vec<u16>,
        works: usize,
        /// INPUTS at the first look and later: no charger, but other inputs.
        inputs: [u8; 2],
        /// The registers as they were when it was asked for off.
        asked: Option<BTreeMap<u16, u8>>,
    }

    fn at_start(register: u16) -> u8 {
        match register {
            // Nothing is asked for
            REQUEST => 0xe8,
            // An output, whose bit 1 means something else
            0x402 => 0x23,
            _ => !(register as u8),
        }
    }

    impl Sim {
        fn new(works: usize) -> Sim {
            Sim {
                registers: BTreeMap::new(),
                writes: Vec::new(),
                reads: Vec::new(),
                works,
                inputs: [0x06; 2],
                asked: None,
            }
        }

        fn works(&mut self) -> Option<()> {
            self.works = self.works.checked_sub(1)?;
            Some(())
        }

        fn with(inputs: [u8; 2], works: usize) -> Sim {
            Sim {
                inputs,
                ..Sim::new(works)
            }
        }

        /// As it has to be for the restart with a charger.
        fn noted(&self) -> bool {
            self.registers.iter().all(|(&register, &value)| {
                value
                    == match register {
                        0x604 | 0x4001 | 0x4003 => 0,
                        0x400f => at_start(register) & 0x27 | 0x90,
                        _ => at_start(register),
                    }
            }) && self.registers.contains_key(&0x400f)
        }

        fn unchanged(&self) -> bool {
            self.registers.iter().all(|(&r, &v)| v == at_start(r))
        }
    }

    impl Chip for Sim {
        fn read(&mut self, register: u16) -> Option<u8> {
            self.works()?;
            self.reads.push(register);
            if register == INPUTS {
                let looks = self.reads.iter().filter(|&&r| r == INPUTS).count();
                return Some(self.inputs[looks.min(2) - 1]);
            }
            let value = self.registers.get(&register);
            Some(value.copied().unwrap_or(at_start(register)))
        }

        fn write(&mut self, register: u16, value: u8) -> Option<()> {
            self.works()?;
            self.registers.insert(register, value);
            self.writes.push((register, value));
            if register == REQUEST && value & REQUEST_OFF != 0 && self.asked.is_none() {
                self.asked = Some(self.registers.clone());
            }
            Some(())
        }

        fn wait_ms(&mut self, _ms: u32) {}
    }

    #[test]
    fn prepares_first_and_asks_last() {
        let mut sim = Sim::new(usize::MAX);
        assert_eq!(switch_off(&mut sim), StillOn::Ignored);
        let asked = sim.asked.take().unwrap();
        assert_eq!(asked[&0x604], 0);
        assert_eq!((asked[&0x4001], asked[&0x4003]), (0, 0));
        assert_eq!(asked[&0x400f], at_start(0x400f) & 0x27);
        assert_eq!(asked[&0x10], at_start(0x10) & !2 | 1);
        for (i, value) in MASK_OFF.iter().enumerate() {
            assert_eq!(asked[&(0x70 + i as u16)], *value);
        }
        assert_eq!(asked[&0x5c4], 1);
        for pin in (0x400..=0x410).chain([0x413, 0x416, 0x419, 0x41c]) {
            let old = at_start(pin);
            let new = if pin == 0x402 { old } else { old & 0xfd };
            assert_eq!(asked[&pin], new, "{:#x}", pin);
        }
        // The light, 14 of the mask, the alarm, two stages, the note, 21 pins,
        // the request; nothing else
        assert_eq!(asked.len(), 41);
        assert_eq!(sim.writes[40].0, 0x10);
        // The events are cleared and the charger is looked for right before
        let at = sim.reads.iter().position(|&r| r == 0x10).unwrap();
        let last: Vec<u16> = (0x50..=0x5d).chain([INPUTS]).collect();
        assert_eq!(sim.reads[at - 15..at], last);
    }

    #[test]
    fn a_device_that_stays_on_is_as_before() {
        let mut sim = Sim::new(usize::MAX);
        switch_off(&mut sim);
        assert!(sim.unchanged());
        assert_eq!(sim.writes.len(), 2 * 41);
        // But a request that was there before is not made again
        let mut sim = Sim::new(usize::MAX);
        sim.registers.insert(REQUEST, 0xeb);
        assert_eq!(switch_off(&mut sim), StillOn::Ignored);
        assert_eq!(sim.registers[&REQUEST], 0xe8);
    }

    #[test]
    fn a_charger_makes_it_restart_with_a_note() {
        // As seen with a cable, and with only one of the two kinds of power;
        // also if it is connected after the first look
        for charger in [0x0f, 0x07, 0x0e] {
            for first in [charger, 0x06] {
                let mut sim = Sim::with([first, charger], usize::MAX);
                assert_eq!(switch_off(&mut sim), StillOn::Charger);
                assert!(sim.noted() && sim.asked.is_none());
                assert!(!sim.registers.contains_key(&REQUEST));
            }
        }
    }

    #[test]
    fn faults_are_told_and_never_hidden() {
        for (inputs, end) in [
            ([0x06, 0x06], StillOn::Ignored),
            ([0x0f, 0x0f], StillOn::Charger),
            ([0x06, 0x0f], StillOn::Charger),
        ] {
            let mut seen = Vec::new();
            for works in 0..250 {
                let mut sim = Sim::with(inputs, works);
                let result = switch_off(&mut sim);
                match result {
                    StillOn::Changed => {}
                    StillOn::Charger => assert!(sim.noted(), "{}", works),
                    // Not said to be as before if it isn't
                    _ => assert!(sim.unchanged(), "{}", works),
                }
                seen.push(result);
            }
            for result in [StillOn::Silent, StillOn::Changed, end] {
                assert!(seen.contains(&result), "{:?}", result);
            }
        }
    }

    /// Fails at one access, then works again. A write may still arrive.
    struct Once {
        sim: Sim,
        at: usize,
        arrives: bool,
    }

    impl Once {
        fn fails(&mut self) -> bool {
            self.at = self.at.wrapping_sub(1);
            self.at == 0
        }
    }

    impl Chip for Once {
        fn read(&mut self, register: u16) -> Option<u8> {
            let value = self.sim.read(register);
            value.filter(|_| !self.fails())
        }

        fn write(&mut self, register: u16, value: u8) -> Option<()> {
            let fails = self.fails();
            if !fails || self.arrives {
                self.sim.write(register, value);
            }
            (!fails).then_some(())
        }

        fn wait_ms(&mut self, _ms: u32) {}
    }

    #[test]
    fn a_single_fault_changes_nothing() {
        // 41 changes of two accesses each, 14 events, two looks for a charger,
        // and again two accesses each to set them back
        let all = 41 * 2 + 14 + 2 + 41 * 2;
        for arrives in [false, true] {
            for at in 1..=all + 1 {
                let sim = Sim::new(usize::MAX);
                let mut chip = Once { sim, at, arrives };
                assert_eq!(switch_off(&mut chip), StillOn::Ignored, "{}", at);
                assert!(chip.sim.asked.is_some() && chip.sim.unchanged(), "{}", at);
                // Each fault was met, but the one after the last access
                assert_eq!(chip.at == 1, at == all + 1);
            }
        }
    }

    /// Takes writes to one register without an error, and ignores them.
    struct Deaf(Sim, u16);

    impl Chip for Deaf {
        fn read(&mut self, register: u16) -> Option<u8> {
            self.0.read(register)
        }

        fn write(&mut self, register: u16, value: u8) -> Option<()> {
            if register != self.1 || self.0.asked.is_none() {
                self.0.write(register, value);
            }
            Some(())
        }

        fn wait_ms(&mut self, _ms: u32) {}
    }

    #[test]
    fn a_register_that_is_not_set_back_is_told() {
        for register in [0x4001, 0x4003, 0x400f] {
            let mut chip = Deaf(Sim::new(usize::MAX), register);
            assert_eq!(switch_off(&mut chip), StillOn::Changed);
        }
    }
}
