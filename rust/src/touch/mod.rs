// SPDX-License-Identifier: MIT
//! The touch screen, for the boot picker. The chip has no program of its own:
//! at each power-on it takes this device's calibration, from the ADT, and
//! Apple's program, from the boot partition. Without them the picker has its
//! keys.
//!
//! `Touch::poll` does one step at a time and never waits long, so that the
//! picker is on the screen and its keys work while the chip starts.

#[cfg(all(target_arch = "aarch64", not(test)))]
mod board;
mod loader;
mod program;
#[cfg(test)]
pub(crate) mod sim;

#[cfg(not(test))]
use crate::println;
use crate::spi;
use alloc::vec::Vec;
use program::{Area, Finger, Program};

/// Bus speeds in Hz; the long answers of the program come slowly.
const FAST: u32 = 12_000_000;
const SLOW: u32 = 500_000;

/// The chip must have been without power this long before it starts.
const OFF_MS: u64 = 200;
const PROGRAM_START_MS: u64 = 42;
/// The limits of the positions can be missing at first.
const LIMITS_EVERY_MS: u64 = 250;
const LIMITS_TRIES: u32 = 32;

/// Starts before the picker goes on with its keys alone.
const STARTS: u32 = 3;
/// A finger that the chip reports this soon was there before it was ready, and
/// nobody meant it for what the screen shows now.
const SETTLE_MS: u64 = 500;
/// Frames read in one look.
const FRAMES: usize = 8;

const REPORT_FAMILY: u8 = 0xd1;
const REPORT_INFO: u8 = 0xd3;
const REPORT_REGIONS: [u8; 2] = [0xd0, 0xa1];
const REPORT_LIMITS: u8 = 0xd9;
const FAMILY: u8 = 22;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Bus(spi::Error),
    /// A supply or the clock didn't switch.
    Power,
    NoChip,
    /// The loader refused something.
    Load,
    /// A damaged answer, also after trying again.
    Damaged,
    /// Another chip or program than the one described.
    Unknown,
    NoLimits,
    BadFile,
    NoCalibration,
}

impl From<spi::Error> for Error {
    fn from(error: spi::Error) -> Error {
        Error::Bus(error)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// Held in reset.
    Reset,
    AnalogSupply,
    DigitalSupply,
    Clock,
    /// The chip select belongs to the bus.
    Select,
}

/// The chip and how this board connects it.
pub trait Chip {
    fn set(&mut self, line: Line, on: bool) -> Result<(), Error>;
    /// The chip has something to read.
    fn attention(&mut self) -> bool;
    /// One transfer with the chip selected.
    fn transfer(&mut self, tx: &[u8], rx: &mut [u8], hz: u32) -> Result<(), Error>;
    fn delay_us(&mut self, us: u32);
    fn now_ms(&mut self) -> u64;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    PowerOff,
    PowerOn,
    Load,
    Reports,
    Limits(u32),
    Ready(Area),
    /// For good.
    Off,
}

/// The one finger that is followed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Contact {
    None,
    Down(Finger),
    /// Fingers that don't count, until all are gone: the one that was followed
    /// has gone, or they were there before the chip was ready.
    Others,
}

pub struct Touch<C: Chip> {
    chip: C,
    firmware: Vec<u8>,
    calibration: Vec<u8>,
    screen: (usize, usize),
    step: Step,
    /// When the next step may run.
    due: u64,
    starts: u32,
    /// Failed repairs in a row.
    broken: u32,
    program: Program,
    contact: Contact,
    /// From when on a new finger counts.
    counts_from: u64,
}

impl<C: Chip> Touch<C> {
    /// Looks at the files only; `poll` starts the chip.
    pub fn new(
        chip: C,
        firmware: Vec<u8>,
        calibration: Vec<u8>,
        screen: (usize, usize),
    ) -> Result<Touch<C>, Error> {
        loader::check(&firmware)?;
        // Apple's boot program replaces a placeholder with the real data
        if calibration.is_empty()
            || calibration.len() % 4 != 0
            || calibration.starts_with(b"syscfg/")
        {
            return Err(Error::NoCalibration);
        }
        Ok(Touch {
            chip,
            firmware,
            calibration,
            screen,
            step: Step::PowerOff,
            due: 0,
            starts: 0,
            broken: 0,
            program: Program::new(),
            contact: Contact::None,
            counts_from: 0,
        })
    }

    /// Touches are read now.
    pub fn ready(&self) -> bool {
        matches!(self.step, Step::Ready(_))
    }

    /// One look at the chip, every few milliseconds: the pixel under the
    /// finger, if there is one.
    pub fn poll(&mut self) -> Option<(usize, usize)> {
        if self.step == Step::Off || self.chip.now_ms() < self.due {
            return self.finger();
        }
        match self.advance() {
            Ok((step, wait)) => {
                if self.step != step && matches!(step, Step::Ready(_)) {
                    let now = self.chip.now_ms();
                    println!("touch: ready, at {} ms", now);
                    self.counts_from = now + SETTLE_MS;
                }
                self.step = step;
                if wait > 0 {
                    // One more, as the clock's millisecond may just end
                    self.due = self.chip.now_ms() + wait + 1;
                }
            }
            Err(error) => self.failed(error),
        }
        self.finger()
    }

    fn finger(&self) -> Option<(usize, usize)> {
        match (self.step, self.contact) {
            (Step::Ready(area), Contact::Down(finger)) => Some(area.pixel(finger, self.screen)),
            _ => None,
        }
    }

    fn failed(&mut self, error: Error) {
        println!("touch: {:?} in {:?}", error, self.step);
        self.contact = Contact::None;
        self.step = Step::PowerOff;
        if self.starts >= STARTS {
            println!("touch: given up, the keys still work");
            self.shutdown();
        }
    }

    /// Switches the chip off for good, as the next system expects it.
    pub fn shutdown(&mut self) {
        if self.step != Step::Off {
            self.step = Step::Off;
            self.contact = Contact::None;
            if let Err(error) = self.power_off() {
                println!("touch: {:?} while switching off", error);
            }
        }
    }

    /// Starts again after `shutdown`.
    pub fn restart(&mut self) {
        if self.step == Step::Off {
            self.step = Step::PowerOff;
            self.starts = 0;
        }
    }

    /// Every line is tried, whatever the others do.
    fn power_off(&mut self) -> Result<(), Error> {
        let reset = self.chip.set(Line::Reset, true);
        self.chip.delay_us(1000);
        let clock = self.chip.set(Line::Clock, false);
        let digital = self.chip.set(Line::DigitalSupply, false);
        let analog = self.chip.set(Line::AnalogSupply, false);
        reset.and(clock).and(digital).and(analog)
    }

    fn power_on(&mut self) -> Result<(), Error> {
        let chip = &mut self.chip;
        chip.set(Line::Reset, true)?;
        chip.delay_us(5000);
        chip.set(Line::AnalogSupply, true)?;
        chip.set(Line::DigitalSupply, true)?;
        chip.delay_us(5000);
        chip.set(Line::Select, true)?;
        chip.set(Line::Clock, true)?;
        chip.delay_us(15_000);
        chip.transfer(&[0x19, 0xc1], &mut [], FAST)?;
        chip.delay_us(10_000);
        loader::empty(chip)?;
        chip.set(Line::Reset, false)
    }

    /// Does the current step; the next one, and how long it has to wait.
    fn advance(&mut self) -> Result<(Step, u64), Error> {
        Ok(match self.step {
            Step::PowerOff => {
                // Nobody knows what the software before m1n1 left behind
                self.starts += 1;
                self.power_off()?;
                (Step::PowerOn, OFF_MS)
            }
            Step::PowerOn => {
                self.power_on()?;
                (Step::Load, 15)
            }
            Step::Load => {
                let version = loader::start(&mut self.chip, &self.firmware, &self.calibration)?;
                println!("touch: chip {:#x} started", version);
                self.program = Program::new();
                self.broken = 0;
                (Step::Reports, PROGRAM_START_MS)
            }
            Step::Reports => {
                self.program.greet(&mut self.chip)?;
                let family = self.program.report(&mut self.chip, REPORT_FAMILY)?;
                let info = self.program.report(&mut self.chip, REPORT_INFO)?;
                if family.first() != Some(&FAMILY) || info.first() != Some(&1) {
                    return Err(Error::Unknown);
                }
                for id in REPORT_REGIONS {
                    // Read as others do; nothing here depends on them
                    let _ = self.program.report(&mut self.chip, id);
                }
                (Step::Limits(LIMITS_TRIES), 0)
            }
            Step::Limits(tries) => {
                let limits = self.program.report(&mut self.chip, REPORT_LIMITS)?;
                match Area::new(&limits) {
                    Some(area) => (Step::Ready(area), 0),
                    None if tries == 0 => return Err(Error::NoLimits),
                    None => (Step::Limits(tries - 1), LIMITS_EVERY_MS),
                }
            }
            Step::Ready(_) => {
                self.read()?;
                (self.step, 0)
            }
            Step::Off => (Step::Off, 0),
        })
    }

    /// Reads what the chip has, until the finger comes or goes: the picker
    /// has to see both, even of a short tap.
    fn read(&mut self) -> Result<(), Error> {
        for _ in 0..FRAMES {
            if !self.chip.attention() {
                break;
            }
            let before = matches!(self.contact, Contact::Down(_));
            if !self.frame()? && !self.repair()? {
                break;
            }
            if before != matches!(self.contact, Contact::Down(_)) {
                break;
            }
        }
        Ok(())
    }

    /// Reads one frame, in three tries; false if none of them was good.
    fn frame(&mut self) -> Result<bool, Error> {
        for i in 0..3 {
            if i > 0 {
                self.chip.delay_us(1000);
            }
            match self.program.frame(&mut self.chip) {
                Ok(Some(report)) => {
                    let fingers = program::fingers(report);
                    self.follow(fingers);
                    self.broken = 0;
                    self.starts = 0;
                    return Ok(true);
                }
                Ok(None) if !self.chip.attention() => return Ok(true),
                // Nothing there although it asked for attention, or damaged
                Ok(None) | Err(Error::Damaged) => {}
                Err(error) => return Err(error),
            }
        }
        Ok(false)
    }

    /// Wakes the program and reads until it has nothing left. False if that
    /// has to be tried again at the next look.
    fn repair(&mut self) -> Result<bool, Error> {
        self.program.wake(&mut self.chip)?;
        for _ in 0..32 {
            match self.program.frame(&mut self.chip) {
                Ok(Some(report)) => {
                    let fingers = program::fingers(report);
                    self.follow(fingers);
                }
                Ok(None) => {
                    self.broken = 0;
                    return Ok(true);
                }
                Err(Error::Damaged) => self.chip.delay_us(1000),
                Err(error) => return Err(error),
            }
        }
        self.broken += 1;
        match self.broken {
            3.. => Err(Error::Damaged),
            _ => Ok(false),
        }
    }

    fn follow(&mut self, fingers: Option<Vec<Finger>>) {
        let Some(fingers) = fingers else {
            return; // some other report
        };
        self.contact = match (self.contact, fingers.first()) {
            (_, None) => Contact::None,
            (Contact::None, _) if self.chip.now_ms() < self.counts_from => Contact::Others,
            (Contact::None, Some(first)) => Contact::Down(*first),
            (Contact::Down(old), _) => fingers
                .iter()
                .find(|f| f.id == old.id)
                .map_or(Contact::Others, |f| Contact::Down(*f)),
            (Contact::Others, _) => Contact::Others,
        };
    }
}

impl<C: Chip> Drop for Touch<C> {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// The device's touch screen; does nothing on one that isn't known.
#[cfg(all(target_arch = "aarch64", not(test)))]
pub struct Screen(Option<Touch<board::Board>>);

/// What the picker has to read from the boot partition for `Screen::new`.
#[cfg(all(target_arch = "aarch64", not(test)))]
pub fn file() -> Option<&'static str> {
    board::firmware()
}

#[cfg(all(target_arch = "aarch64", not(test)))]
impl Screen {
    pub fn new(firmware: Option<Vec<u8>>, screen: (usize, usize)) -> Screen {
        let start = |firmware| {
            let chip = board::Board::new().ok_or(Error::Power)?;
            Touch::new(chip, firmware, board::calibration(), screen)
        };
        Screen(firmware.and_then(|firmware| {
            start(firmware)
                .map_err(|error| println!("touch: not started: {:?}", error))
                .ok()
        }))
    }

    pub fn ready(&self) -> bool {
        self.0.as_ref().is_some_and(Touch::ready)
    }

    pub fn poll(&mut self) -> Option<(usize, usize)> {
        self.0.as_mut()?.poll()
    }

    pub fn shutdown(&mut self) {
        if let Some(touch) = &mut self.0 {
            touch.shutdown();
        }
    }

    pub fn restart(&mut self) {
        if let Some(touch) = &mut self.0 {
            touch.restart();
        }
    }
}

#[cfg(any(target_arch = "arm", test))]
mod none {
    use alloc::vec::Vec;

    /// No touch screen: the 32-bit devices, and the tests' host.
    pub struct Screen;

    pub fn file() -> Option<&'static str> {
        None
    }

    impl Screen {
        pub fn new(_firmware: Option<Vec<u8>>, _screen: (usize, usize)) -> Screen {
            Screen
        }

        pub fn ready(&self) -> bool {
            false
        }

        pub fn poll(&mut self) -> Option<(usize, usize)> {
            None
        }

        pub fn shutdown(&mut self) {}

        pub fn restart(&mut self) {}
    }
}
#[cfg(any(target_arch = "arm", test))]
pub use none::{file, Screen};

#[cfg(test)]
mod tests {
    use super::sim::{Fault, Sim};
    use super::*;
    use alloc::vec;

    const SCREEN: (usize, usize) = (1536, 2048);

    fn touch(sim: &Sim) -> Touch<Sim> {
        Touch::new(sim.clone(), sim::firmware(), sim::calibration(), SCREEN).unwrap()
    }

    /// Polls every 10 ms, as the picker does.
    fn run(touch: &mut Touch<Sim>, ms: u64) -> Option<(usize, usize)> {
        let end = touch.chip.now_ms() + ms;
        let mut at = None;
        while touch.chip.now_ms() < end {
            touch.chip.delay_us(10_000);
            at = touch.poll();
        }
        at
    }

    fn started(sim: &Sim) -> Touch<Sim> {
        let mut touch = touch(sim);
        run(&mut touch, 700 + SETTLE_MS);
        assert!(touch.ready());
        touch
    }

    #[test]
    fn starts_in_time_and_without_blocking_the_keys() {
        let sim = Sim::new();
        let mut touch = touch(&sim);
        let begin = touch.chip.now_ms();
        let mut longest = 0;
        while !touch.ready() {
            let before = touch.chip.now_ms();
            assert!(before - begin < 700, "not ready: {:?}", touch.step);
            touch.poll();
            longest = longest.max(touch.chip.now_ms() - before);
            touch.chip.delay_us(10_000);
        }
        assert!(longest <= 150, "{} ms", longest);
        assert_eq!(sim.state().loaded_calibration, sim::calibration());
        assert!(sim.state().running);
    }

    #[test]
    fn follows_a_finger() {
        let sim = Sim::new();
        let mut touch = started(&sim);
        assert_eq!(touch.poll(), None);
        sim.touches(&[(3, 3, 0, 19657)]);
        assert_eq!(touch.poll(), Some((0, 0)));
        sim.touches(&[(3, 4, 14745, 0)]);
        assert_eq!(touch.poll(), Some((1535, 2047)));
        // It stays where it is while nothing new comes
        assert_eq!(touch.poll(), Some((1535, 2047)));
        sim.touches(&[(3, 5, 14745, 0)]);
        assert_eq!(touch.poll(), None);
    }

    #[test]
    fn a_finger_from_before_counts_only_once_it_was_lifted() {
        let sim = Sim::new();
        let mut touch = touch(&sim);
        while !touch.ready() {
            run(&mut touch, 10);
        }
        assert_eq!(touch.poll(), None);
        for _ in 0..200 {
            sim.touches(&[(1, 4, 100, 100)]);
            assert_eq!(run(&mut touch, 10), None);
        }
        sim.touches(&[]);
        assert_eq!(touch.poll(), None);
        sim.touches(&[(1, 3, 100, 100)]);
        assert!(touch.poll().is_some());
    }

    #[test]
    fn a_short_tap_is_seen() {
        let sim = Sim::new();
        let mut touch = started(&sim);
        sim.touches(&[(1, 3, 100, 100)]);
        sim.touches(&[]);
        assert!(touch.poll().is_some());
        assert_eq!(touch.poll(), None);
    }

    #[test]
    fn a_second_finger_does_not_take_over() {
        let sim = Sim::new();
        let mut touch = started(&sim);
        sim.touches(&[(1, 4, 0, 19657), (2, 4, 14745, 0)]);
        assert_eq!(touch.poll(), Some((0, 0)));
        sim.touches(&[(2, 4, 14745, 0)]);
        assert_eq!(touch.poll(), None);
        sim.touches(&[(2, 4, 14745, 0)]);
        assert_eq!(touch.poll(), None);
        sim.touches(&[]);
        assert_eq!(touch.poll(), None);
        sim.touches(&[(2, 3, 14745, 0)]);
        assert!(touch.poll().is_some());
    }

    #[test]
    fn single_faults_are_repaired() {
        for fault in [
            Fault::LoadRefused(2),
            Fault::LimitsMissing(20),
            Fault::DamagedReports(3),
            Fault::NoChipOnce,
        ] {
            let sim = Sim::new();
            sim.fault(fault);
            let mut touch = touch(&sim);
            run(&mut touch, 8000);
            assert!(touch.ready(), "{:?}", fault);
        }
        for damaged in [1, 2, 3, 10] {
            for late in [false, true] {
                let sim = Sim::new();
                let mut touch = started(&sim);
                sim.fault(Fault::DamagedFrames(damaged));
                sim.late(late);
                sim.touches(&[(1, 4, 0, 19657)]);
                assert_eq!(run(&mut touch, 200), Some((0, 0)), "{}", damaged);
                assert_eq!(sim.state().power_ons, 1);
            }
        }
    }

    #[test]
    fn a_program_that_hangs_is_started_again() {
        let sim = Sim::new();
        let mut touch = started(&sim);
        sim.fault(Fault::DamagedFrames(150));
        sim.touches(&[(1, 4, 0, 19657)]);
        run(&mut touch, 3000);
        assert!(touch.ready());
        assert_eq!(sim.state().power_ons, 2);
    }

    #[test]
    fn a_dead_chip_is_given_up_and_left_without_power() {
        for fault in [Fault::NoChip, Fault::LoadRefused(1000), Fault::Bus] {
            let sim = Sim::new();
            sim.fault(fault);
            let mut touch = touch(&sim);
            run(&mut touch, 5000);
            assert_eq!(touch.step, Step::Off, "{:?}", fault);
            assert_eq!(sim.state().power_ons, STARTS);
            assert!(sim.state().is_off());
        }
    }

    #[test]
    fn it_is_off_for_the_next_system_and_starts_again() {
        let sim = Sim::new();
        let mut touch = started(&sim);
        touch.shutdown();
        assert!(sim.state().is_off());
        assert_eq!(run(&mut touch, 500), None);
        touch.restart();
        run(&mut touch, 1000);
        assert!(touch.ready());
        drop(touch);
        assert!(sim.state().is_off());
        // At any moment of the start too
        for ms in (0..500).step_by(10) {
            let sim = Sim::new();
            let mut touch =
                Touch::new(sim.clone(), sim::firmware(), sim::calibration(), SCREEN).unwrap();
            run(&mut touch, ms);
            drop(touch);
            assert!(sim.state().is_off());
        }
    }

    #[test]
    fn needs_its_calibration_and_program() {
        let new = |firmware, calibration| {
            Touch::new(Sim::new(), firmware, calibration, SCREEN)
                .err()
                .unwrap()
        };
        let firmware = sim::firmware();
        let placeholder = b"syscfg/MtCl/0123".to_vec();
        assert_eq!(new(firmware.clone(), vec![]), Error::NoCalibration);
        assert_eq!(new(firmware, placeholder), Error::NoCalibration);
        assert_eq!(new(vec![], sim::calibration()), Error::BadFile);
    }
}
