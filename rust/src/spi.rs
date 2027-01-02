// SPDX-License-Identifier: MIT
//! SPI controller of the A8X, served by polling: 8-bit words, mode 0, most
//! significant bit first. The caller drives the chip select.

const CTRL: usize = 0x00;
const CFG: usize = 0x04;
const STATUS: usize = 0x08;
const PIN: usize = 0x0c;
const TXDATA: usize = 0x10;
const RXDATA: usize = 0x20;
const CLKDIV: usize = 0x30;
const RXCNT: usize = 0x34;
const INTER_DELAY: usize = 0x38;
const TXCNT: usize = 0x4c;

const CTRL_RUN: u32 = 1 << 0;
const CTRL_EMPTY_FIFOS: u32 = 1 << 2 | 1 << 3;

/// Bits 3, 4 and 14 are needed on this chip, their meaning is unknown. Zeros
/// elsewhere: mode 0, 8 bits, MSB first, no interrupts.
const CFG_IDLE: u32 = 1 << 3 | 1 << 4 | 1 << 14;
const CFG_POLLING: u32 = CFG_IDLE | 1 << 5;

/// All but the two levels, as not every event is known.
const STATUS_EVENTS: u32 = !(0x3ff << 6);

const MAX_DIVIDER: u32 = 0x7ff;
const FIFO_SIZE: usize = 16;

/// How long the controller may take beyond what the bits need.
const PATIENCE_US: u64 = 1000;
/// How late the levels may be shown.
const LAG_US: u64 = 1;

pub trait Registers {
    fn read(&mut self, offset: usize) -> u32;
    fn write(&mut self, offset: usize, value: u32);
    /// A clock that never goes back.
    fn now_us(&mut self) -> u64;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The clock can't be divided to this speed.
    Speed,
    /// More bytes than the controller can count.
    Length,
    /// The controller stopped, or is far too slow.
    Timeout,
    /// A FIFO keeps claiming bytes that it can't hold.
    FifoLevel,
}

pub struct Spi<R> {
    regs: R,
    clock: u32,
}

struct Pace {
    divider: u32,
    /// The time a full FIFO takes.
    fifo_us: u64,
}

impl Pace {
    fn new(clock: u32, hz: u32) -> Result<Pace, Error> {
        if hz == 0 {
            return Err(Error::Speed);
        }
        // Rounded up: rather slower than faster
        let divider = clock.div_ceil(hz);
        if !(1..=MAX_DIVIDER).contains(&divider) {
            return Err(Error::Speed);
        }
        let cycles = 8 * FIFO_SIZE as u64 * divider as u64;
        Ok(Pace {
            divider,
            fifo_us: (cycles * 1_000_000).div_ceil(clock as u64),
        })
    }
}

impl<R: Registers> Spi<R> {
    /// `clock`: the controller's source clock in Hz. The controller must have
    /// power: whatever used it before may have left any settings.
    pub fn new(mut regs: R, clock: u32) -> Spi<R> {
        regs.write(CTRL, 0);
        regs.write(PIN, 0);
        regs.write(INTER_DELAY, 0);
        Spi { regs, clock }
    }

    /// Sends `tx` at no more than `hz`. What arrives meanwhile goes to `rx`, as
    /// far as it fits; what `rx` has beyond the length of `tx` stays as it is.
    pub fn transfer(&mut self, tx: &[u8], rx: &mut [u8], hz: u32) -> Result<(), Error> {
        if tx.is_empty() {
            return Ok(());
        }
        let pace = Pace::new(self.clock, hz)?;
        let count = u32::try_from(tx.len()).map_err(|_| Error::Length)?;

        self.clear()?;
        self.regs.write(CLKDIV, pace.divider);
        self.regs.write(TXCNT, count);
        self.regs.write(RXCNT, count);
        self.regs.write(CTRL, CTRL_RUN);
        // Only a change while running is sure to be noticed
        self.regs.write(CFG, CFG_POLLING);

        let result = self.stream(tx, rx, pace.fifo_us);
        // The next transfer reports it if this fails
        let _ = self.clear();
        result
    }

    /// Never has more bytes under way than a FIFO holds, so nothing can run
    /// over. What was taken is replaced at once, to keep the clock going.
    fn stream(&mut self, tx: &[u8], rx: &mut [u8], fifo_us: u64) -> Result<(), Error> {
        let limit_us = PATIENCE_US + fifo_us;
        let mut unsent = tx.iter();
        for &byte in unsent.by_ref().take(FIFO_SIZE) {
            self.regs.write(TXDATA, byte as u32);
        }

        let mut received = 0;
        while received < tx.len() {
            let under_way = FIFO_SIZE.min(tx.len() - received);
            let arrived = self.wait_levels(under_way.div_ceil(2), under_way, limit_us)?;
            for _ in 0..arrived {
                let byte = self.regs.read(RXDATA) as u8;
                if let Some(place) = rx.get_mut(received) {
                    *place = byte;
                }
                received += 1;
            }
            let taken_at = self.regs.now_us();
            for &byte in unsent.by_ref().take(arrived) {
                self.regs.write(TXDATA, byte as u32);
            }
            // Until then the level may still count the bytes just taken
            self.wait_since(taken_at, LAG_US);
        }

        // Lets the last clock pulse end. If the levels were later than allowed
        // for, bytes were taken too early, and now there are some too many
        let end = self.regs.now_us();
        self.wait_since(end, fifo_us);
        self.wait_levels(0, 0, PATIENCE_US)?;
        Ok(())
    }

    /// Waits until `least` to `most` bytes have arrived, and returns how many.
    /// The transmit FIFO can't have more than `most` either.
    fn wait_levels(&mut self, least: usize, most: usize, limit_us: u64) -> Result<usize, Error> {
        let start = self.regs.now_us();
        while self.regs.now_us() - start <= limit_us {
            if let Ok(arrived) = self.check_levels(least, most) {
                return Ok(arrived);
            }
        }
        self.check_levels(least, most)
    }

    /// Also clears the events, in case they hold up the controller.
    fn check_levels(&mut self, least: usize, most: usize) -> Result<usize, Error> {
        let status = self.regs.read(STATUS);
        if status & STATUS_EVENTS != 0 {
            self.regs.write(STATUS, status & STATUS_EVENTS);
        }
        let waiting = (status >> 6 & 0x1f) as usize;
        let arrived = (status >> 11 & 0x1f) as usize;
        if waiting.max(arrived) > most {
            Err(Error::FifoLevel)
        } else if arrived < least {
            Err(Error::Timeout)
        } else {
            Ok(arrived)
        }
    }

    /// Stops the controller and empties the FIFOs.
    fn clear(&mut self) -> Result<(), Error> {
        self.regs.write(CTRL, 0);
        self.regs.write(CFG, CFG_IDLE);
        self.regs.write(TXCNT, 0);
        self.regs.write(RXCNT, 0);
        let mut result = Ok(());
        // It may only work while running; with counts of 0 nothing is sent
        for run in [0, CTRL_RUN] {
            self.regs.write(CTRL, run | CTRL_EMPTY_FIFOS);
            result = self.wait_levels(0, 0, PATIENCE_US).map(|_| ());
            self.regs.write(CTRL, 0);
            if result.is_ok() {
                break;
            }
        }
        result
    }

    fn wait_since(&mut self, start: u64, us: u64) {
        // The first microsecond may have been nearly over
        while self.regs.now_us() - start <= us {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    const CLOCK: u32 = 60_000_000;

    /// A byte on the wire: when its last bit is read, when its clock ends.
    struct Moving {
        byte: u8,
        read_at: u64,
        end_at: u64,
        arrived: bool,
    }

    /// Checks the order of the accesses, and sends bytes as time passes. Time
    /// passes with every access.
    #[derive(Default)]
    struct Controller {
        ns: u64,
        access_ns: u64,
        /// An access this often takes three milliseconds.
        pause_every: u64,
        accesses: u64,
        ctrl: u32,
        cfg: u32,
        divider: u64,
        counts: [Option<u32>; 2],
        tx: VecDeque<u8>,
        rx: VecDeque<u8>,
        moving: Option<Moving>,
        last_event: u64,
        wire: Vec<u8>,
        cut_short: bool,
        /// Sends nothing more after so many bytes.
        stops_after: Option<usize>,
        /// Shows this as STATUS after so many bytes.
        wrong_status: Option<(usize, u32)>,
        /// Time lost before each byte.
        gap_ns: u64,
        delay: u32,
        pin: u32,
        /// How often the clock paused for want of bytes.
        pauses: u32,
        events: u32,
        /// Sends nothing while an event is set.
        events_block: bool,
        /// Set only by a change of the mode while running.
        mode_active: bool,
        reset_needs_run: bool,
        /// How long the reset bits must stay set.
        reset_ns: u64,
        reset_since: u64,
        /// STATUS shows the levels of this long ago.
        lag_ns: u64,
        levels: VecDeque<(u64, u32)>,
        /// Reads of the empty receive FIFO.
        empty_reads: u32,
    }

    fn answer(index: usize, byte: u8) -> u8 {
        byte.rotate_left(3) ^ index as u8
    }

    impl Controller {
        fn running(&self) -> bool {
            self.ctrl & CTRL_RUN != 0
        }

        fn record_levels(&mut self, at: u64) {
            let levels = (self.tx.len() << 6 | self.rx.len() << 11) as u32;
            self.levels.push_back((at, levels));
        }

        fn shown_levels(&mut self) -> u32 {
            while self.levels.len() > 1 && self.levels[1].0 + self.lag_ns <= self.ns {
                self.levels.pop_front();
            }
            self.levels[0].1
        }

        fn reset_fifos(&mut self) {
            if self.reset_needs_run && !self.running() || self.ns < self.reset_since + self.reset_ns
            {
                return;
            }
            if self.ctrl & 1 << 2 != 0 {
                self.tx.clear();
            }
            if self.ctrl & 1 << 3 != 0 {
                self.rx.clear();
            }
        }

        fn pass_time(&mut self) {
            self.accesses += 1;
            self.ns += self.access_ns;
            if self.pause_every != 0 && self.accesses % self.pause_every == 0 {
                self.ns += 3_000_000;
            }
            self.reset_fifos();
            while self.running() {
                if let Some(moving) = &mut self.moving {
                    if !moving.arrived && self.ns >= moving.read_at {
                        if self.rx.len() < 16 {
                            self.rx.push_back(answer(self.wire.len(), moving.byte));
                        } else {
                            assert!(self.empty_reads > 0, "receive FIFO ran over");
                        }
                        self.wire.push(moving.byte);
                        moving.arrived = true;
                        let at = moving.read_at;
                        self.events |= 1 << 0 | 1 << 1 | 1 << 25;
                        self.record_levels(at);
                    }
                    let end_at = self.moving.as_ref().unwrap().end_at;
                    if self.ns < end_at {
                        break;
                    }
                    self.last_event = end_at;
                    self.moving = None;
                }
                if self.stops_after.is_some_and(|n| self.wire.len() >= n) {
                    break;
                }
                if self.events_block && self.events != 0 {
                    self.last_event = self.ns;
                    break;
                }
                if self.wire.len() >= self.counts[0].unwrap() as usize {
                    break;
                }
                let Some(byte) = self.tx.pop_front() else {
                    break;
                };
                let half_bit = self.divider * 500_000_000 / CLOCK as u64;
                let delay = self.delay as u64 * 1_000_000_000 / CLOCK as u64;
                let start = self.last_event + self.gap_ns + delay;
                self.moving = Some(Moving {
                    byte,
                    read_at: start + 15 * half_bit,
                    end_at: start + 16 * half_bit,
                    arrived: false,
                });
            }
            self.record_levels(self.ns);
        }
    }

    impl Registers for Controller {
        fn read(&mut self, offset: usize) -> u32 {
            self.pass_time();
            match offset {
                STATUS => match self.wrong_status {
                    Some((after, status)) if self.wire.len() >= after => status,
                    _ => self.shown_levels() | self.events,
                },
                RXDATA => self.rx.pop_front().unwrap_or_else(|| {
                    self.empty_reads += 1;
                    0
                }) as u32,
                _ => panic!("read of {offset:#x}"),
            }
        }

        fn write(&mut self, offset: usize, value: u32) {
            self.pass_time();
            if ![CTRL, CFG, STATUS, TXDATA].contains(&offset) {
                assert!(!self.running(), "{offset:#x} changed while running");
            }
            match offset {
                CTRL => {
                    if value & CTRL_RUN != 0 {
                        assert!(!self.running());
                        assert!(self.counts[0].is_some(), "no count before RUN");
                        assert_eq!(self.counts[0], self.counts[1]);
                        let empty = self.tx.is_empty() && self.rx.is_empty();
                        assert!(empty || self.counts[0] == Some(0));
                        self.wire.clear();
                        self.pauses = 0;
                        self.cut_short = false;
                        self.last_event = self.ns;
                    } else if self.running() {
                        self.cut_short = self.moving.take().is_some();
                        self.counts = [None; 2];
                        self.mode_active = false;
                    }
                    if value & CTRL_EMPTY_FIFOS != 0 {
                        assert_eq!(self.cfg, 0x4018);
                    }
                    self.ctrl = value;
                    self.reset_since = self.ns;
                    self.reset_fifos();
                }
                CFG => {
                    if self.running() && (self.cfg ^ value) & 3 << 5 != 0 {
                        self.mode_active = value >> 5 & 3 == 1;
                    }
                    self.cfg = value;
                }
                STATUS => self.events &= !value,
                PIN => self.pin = value,
                INTER_DELAY => self.delay = value,
                CLKDIV => {
                    assert!((1..2048).contains(&value));
                    self.divider = value as u64;
                }
                TXCNT => self.counts[0] = Some(value),
                RXCNT => self.counts[1] = Some(value),
                TXDATA => {
                    assert_eq!(self.cfg, 0x4038);
                    assert!(self.mode_active, "filled before MODE");
                    if self.tx.len() == 16 {
                        assert!(self.empty_reads > 0, "transmit FIFO ran over");
                        return;
                    }
                    if self.tx.is_empty() && self.moving.is_none() {
                        self.pauses += !self.wire.is_empty() as u32;
                        self.last_event = self.ns;
                    }
                    self.tx.push_back(value as u8);
                }
                _ => panic!("write of {offset:#x}"),
            }
            self.record_levels(self.ns);
        }

        fn now_us(&mut self) -> u64 {
            self.pass_time();
            self.ns / 1000
        }
    }

    fn bus() -> Spi<Controller> {
        bus_with(|_| {})
    }

    /// The registers are as left behind by whoever used it before.
    fn bus_with(change: impl FnOnce(&mut Controller)) -> Spi<Controller> {
        let mut controller = Controller {
            access_ns: 90,
            delay: 0xffff,
            pin: 3,
            cfg: !0,
            events: STATUS_EVENTS,
            tx: [1, 2, 3].into(),
            rx: [4; 16].into(),
            ..Default::default()
        };
        change(&mut controller);
        Spi::new(controller, CLOCK)
    }

    fn message(len: usize) -> Vec<u8> {
        (0..len).map(|i| (i * 37 + i / 256) as u8).collect()
    }

    fn assert_halted(spi: &Spi<Controller>) {
        let c = &spi.regs;
        assert_eq!(c.ctrl, 0);
        assert!(c.tx.is_empty() && c.rx.is_empty());
    }

    fn check(spi: &mut Spi<Controller>, len: usize, room: usize, hz: u32) {
        let tx = message(len);
        let mut rx = vec![0xee; room];
        assert_eq!(spi.transfer(&tx, &mut rx, hz), Ok(()));
        assert_eq!(spi.regs.wire, tx);
        for (i, &byte) in rx.iter().enumerate() {
            let expected = tx.get(i).map_or(0xee, |&b| answer(i, b));
            assert_eq!(byte, expected, "byte {i} of {len}");
        }
        assert!(!spi.regs.cut_short, "last clock pulse cut short");
        assert_eq!(spi.regs.empty_reads, 0);
        assert_halted(spi);
    }

    #[test]
    fn lengths_around_the_fifo_size() {
        let mut spi = bus();
        for len in (1..=50).chain([255, 1021]) {
            for hz in [700_000, 12_000_000] {
                check(&mut spi, len, len, hz);
            }
        }
    }

    #[test]
    fn answer_shorter_or_longer() {
        let mut spi = bus();
        for room in [0, 1, 19, 43, 60] {
            check(&mut spi, 43, room, 3_000_000);
        }
    }

    #[test]
    fn nothing_to_send() {
        let mut spi = bus();
        spi.regs.accesses = 0;
        assert_eq!(spi.transfer(&[], &mut [7; 3], 0), Ok(()));
        assert_eq!(spi.regs.accesses, 0);
    }

    #[test]
    fn long_and_slow() {
        check(&mut bus(), 60 * 1024, 60 * 1024, 500_000);
    }

    #[test]
    fn late_reader_loses_nothing() {
        for every in [2, 7, 31] {
            let mut spi = bus();
            spi.regs.pause_every = every;
            check(&mut spi, 333, 333, 12_000_000);
        }
    }

    #[test]
    fn never_faster_than_asked() {
        for (hz, divider) in [
            (u32::MAX, 1),
            (60_000_000, 1),
            (59_999_999, 2),
            (12_000_000, 5),
            (11_999_999, 6),
            (500_000, 120),
            (29_312, 2047),
        ] {
            let mut spi = bus();
            check(&mut spi, 3, 3, hz);
            assert_eq!(spi.regs.divider, divider, "{hz} Hz");
        }
    }

    #[test]
    fn impossible_speeds() {
        for (clock, hz) in [(CLOCK, 0), (CLOCK, 29_311), (CLOCK, 1), (0, 1000)] {
            let mut spi = bus();
            spi.clock = clock;
            spi.regs.accesses = 0;
            assert_eq!(spi.transfer(&[1], &mut [], hz), Err(Error::Speed));
            assert_eq!(spi.regs.accesses, 0);
        }
    }

    #[test]
    fn stops_and_recovers() {
        let mut spi = bus();
        for (len, after) in [(1, 0), (40, 0), (40, 23), (40, 39), (61_000, 60_000)] {
            spi.regs.stops_after = Some(after);
            let mut rx = vec![0; len];
            let start = spi.regs.ns;
            let result = spi.transfer(&message(len), &mut rx, 500_000);
            assert_eq!(result, Err(Error::Timeout));
            let needed = after as u64 * 16_000;
            assert!(spi.regs.ns - start < needed + 12_000_000);
            assert_halted(&spi);

            spi.regs.stops_after = None;
            check(&mut spi, 29, 29, 500_000);
        }
    }

    #[test]
    fn trickle_ends() {
        let mut spi = bus();
        spi.regs.gap_ns = 5_000_000;
        let result = spi.transfer(&message(5000), &mut [], 12_000_000);
        assert_eq!(result, Err(Error::Timeout));
        assert!(spi.regs.ns < 200_000_000);
        assert_halted(&spi);
    }

    #[test]
    fn wrong_levels() {
        // Too many for the FIFO, and more than were sent
        for (after, status) in [(0, 1 << 11), (0, 1 << 6), (9, 17 << 11), (9, 31 << 6)] {
            let mut spi = bus();
            spi.regs.wrong_status = Some((after, status));
            let result = spi.transfer(&message(64), &mut [0; 64], 2_000_000);
            assert_eq!(result, Err(Error::FifoLevel));
            assert_halted(&spi);

            spi.regs.wrong_status = None;
            check(&mut spi, 64, 64, 2_000_000);
        }
    }

    fn check_awkward(change: impl Fn(&mut Controller)) {
        for hz in [500_000, 12_000_000] {
            let mut spi = bus_with(&change);
            for len in [1, 16, 17, 100] {
                check(&mut spi, len, len, hz);
            }
            // Leaves bytes in the transmit FIFO
            spi.regs.stops_after = Some(20);
            let result = spi.transfer(&message(50), &mut [], hz);
            assert_eq!(result, Err(Error::Timeout));
            spi.regs.stops_after = None;
            check(&mut spi, 50, 50, hz);
        }
    }

    #[test]
    fn settings_left_behind() {
        let spi = bus();
        assert_eq!((spi.regs.delay, spi.regs.pin), (0, 0));
        check_awkward(|_| {});
    }

    #[test]
    fn clock_never_pauses() {
        for (access_ns, lag_ns) in [(90, 0), (90, 1_000), (250, 0)] {
            for hz in [500_000, 12_000_000] {
                let mut spi = bus_with(|c| {
                    c.access_ns = access_ns;
                    c.lag_ns = lag_ns;
                });
                check(&mut spi, 5000, 5000, hz);
                assert_eq!(spi.regs.pauses, 0, "{access_ns} {lag_ns} {hz}");
            }
        }
    }

    #[test]
    fn reset_slow_or_only_while_running() {
        for (needs_run, ns) in [(false, 300_000), (true, 0), (true, 300_000)] {
            check_awkward(|c| {
                c.reset_needs_run = needs_run;
                c.reset_ns = ns;
            });
        }
    }

    #[test]
    fn reset_never_works() {
        let mut spi = bus_with(|c| c.reset_ns = u64::MAX / 2);
        let result = spi.transfer(&[1, 2], &mut [0; 2], 500_000);
        assert_eq!(result, Err(Error::FifoLevel));
        assert!(spi.regs.wire.is_empty());
        assert_eq!(spi.regs.ctrl, 0);
    }

    #[test]
    fn levels_lag() {
        for ns in [100, 400, 1_000] {
            check_awkward(|c| c.lag_ns = ns);
        }
    }

    #[test]
    fn long_lag_is_noticed() {
        let mut failed = 0;
        for ns in [1_500, 3_000, 6_000, 20_000, 90_000, 500_000] {
            for hz in [500_000, 3_000_000, 12_000_000] {
                for len in [1, 2, 15, 16, 17, 33, 400] {
                    let mut spi = bus_with(|c| c.lag_ns = ns);
                    let result = spi.transfer(&message(len), &mut [], hz);
                    let sound = spi.regs.empty_reads == 0;
                    assert_eq!(result.is_ok(), sound, "{ns} {hz} {len}");
                    failed += !sound as u32;
                }
            }
        }
        assert!(failed > 0);
    }

    #[test]
    fn events_hold_up() {
        check_awkward(|c| c.events_block = true);
    }

    #[test]
    fn everything_awkward() {
        check_awkward(|c| {
            c.reset_needs_run = true;
            c.reset_ns = 20_000;
            c.lag_ns = 1_000;
            c.events_block = true;
        });
    }
}
