// SPDX-License-Identifier: MIT
//! The iPad Air 2's touch chip: on SPI3, with supplies on a GPIO and in the
//! power chip. The Wi-Fi (J81) and the cellular one (J82) are wired alike;
//! Linux describes both in t7001-air2.dtsi.

use super::{Chip, Error, Line};
use crate::adt::{get_reg_container, ADTNode};
use crate::println;
use crate::spi::{Registers, Spi};
use alloc::vec::Vec;
use core::ffi::{c_char, c_int, c_void};

/// The devices with this chip, and where the boot partition has its program,
/// named as Linux names it.
const BOARDS: [(&str, &str); 2] = [
    ("J81", "/apple/j81-fwstart.z2fw"),
    ("J82", "/apple/j82-fwstart.z2fw"),
];

const SPI_PATH: &str = "/arm-io/spi3";
const SPI_CLOCK: u32 = 60_000_000;

const PIN_SELECT: usize = 51;
const PIN_RESET: usize = 82;
const PIN_ATTENTION: usize = 84;
const PIN_SUPPLY: usize = 95;
const PIN_MASK: u32 = 0x26f;
const PIN_OUTPUT: u32 = 0x002;
const PIN_INPUT: u32 = 0x20e;

/// The chip's clock in the power manager: 24 MHz / 732.
const TOUCH_CLOCK: u64 = 0x2_0e01_e000;
const CLOCK_DIVIDER: u32 = 732;
const CLOCK_DIVIDER_MASK: u32 = 0x3ff;
const CLOCK_BUSY: u32 = 1 << 18;
const CLOCK_ON: u32 = 1 << 19;
const CLOCK_OFF: u32 = 1 << 31;

const PMIC: u8 = 0x3c;
const PMIC_SUPPLIES: u16 = 0x84;
const PMIC_TOUCH: u8 = 1 << 2;
/// Shared with other supplies: set with ours, and never cleared.
const PMIC_SHARED: u8 = 0b11;

extern "C" {
    fn udelay(us: u32);
    fn ticks_to_usecs(ticks: u64) -> u64;
    fn pmgr_adt_power_enable(path: *const c_char) -> c_int;
    fn i2c_init(path: *const c_char) -> *mut c_void;
    fn i2c_shutdown(i2c: *mut c_void);
    fn i2c_read_reg16_8(i2c: *mut c_void, addr: u8, reg: u16, val: *mut u8) -> c_int;
    fn i2c_write_reg16_8(i2c: *mut c_void, addr: u8, reg: u16, val: u8) -> c_int;
}

fn now_us() -> u64 {
    let ticks: u64;
    unsafe {
        core::arch::asm!("isb", "mrs {}, cntpct_el0", out(reg) ticks);
        ticks_to_usecs(ticks)
    }
}

/// A block of 32-bit registers.
struct Mmio(*mut u32);

impl Registers for Mmio {
    fn read(&mut self, offset: usize) -> u32 {
        unsafe { self.0.byte_add(offset).read_volatile() }
    }

    fn write(&mut self, offset: usize, value: u32) {
        unsafe { self.0.byte_add(offset).write_volatile(value) }
    }

    fn now_us(&mut self) -> u64 {
        now_us()
    }
}

impl Mmio {
    fn change(&mut self, offset: usize, clear: u32, set: u32) {
        let value = self.read(offset);
        self.write(offset, value & !clear | set);
    }
}

fn registers(path: &str) -> Option<Mmio> {
    let mut trace = [None; 8];
    ADTNode::from_path_trace(path, Some(&mut trace)).ok()?;
    let (base, _) = get_reg_container(&trace, "reg", 0).ok()?;
    Some(Mmio(base as *mut u32))
}

/// The program this device's chip needs; `None` on a device not described here.
pub fn firmware() -> Option<&'static str> {
    let target = ADTNode::root().ok()?.named_prop("target-type").ok()?;
    let target = target.str().ok()?;
    BOARDS.iter().find(|b| b.0 == target).map(|b| b.1)
}

/// This device's own data, which Apple's boot program put into the ADT.
pub fn calibration() -> Vec<u8> {
    let node = ADTNode::from_path("/arm-io/spi3/multi-touch");
    let Ok(property) = node.and_then(|n| n.named_prop("multi-touch-calibration")) else {
        return Vec::new();
    };
    let data = property.bytes();
    // About a kilobyte; a damaged size would take all memory
    if data.len() > 0x4000 {
        return Vec::new();
    }
    data.to_vec()
}

pub struct Board {
    spi: Spi<Mmio>,
    gpio: Mmio,
    clock: Mmio,
}

impl Board {
    pub fn new() -> Option<Board> {
        let (spi, gpio) = (registers(SPI_PATH)?, registers("/arm-io/gpio")?);
        if unsafe { pmgr_adt_power_enable(c"/arm-io/spi3".as_ptr()) } != 0 {
            println!("touch: no power for SPI3");
            return None;
        }
        let mut board = Board {
            spi: Spi::new(spi, SPI_CLOCK),
            gpio,
            clock: Mmio(TOUCH_CLOCK as *mut u32),
        };
        board.gpio.change(4 * PIN_ATTENTION, PIN_MASK, PIN_INPUT);
        Some(board)
    }

    fn output(&mut self, pin: usize, high: bool) {
        self.gpio
            .change(4 * pin, PIN_MASK, PIN_OUTPUT | high as u32);
    }

    fn clock_settles(&mut self) -> Result<(), Error> {
        let start = now_us();
        while self.clock.read(0) & CLOCK_BUSY != 0 {
            if now_us() - start > 50_000 {
                return Err(Error::Power);
            }
        }
        Ok(())
    }

    fn set_clock(&mut self, on: bool) -> Result<(), Error> {
        if on {
            self.clock.change(0, CLOCK_OFF, 0);
            self.delay_us(8);
            self.clock
                .change(0, CLOCK_DIVIDER_MASK, CLOCK_DIVIDER | CLOCK_ON);
            self.clock_settles()
        } else {
            self.clock.change(0, CLOCK_ON, 0);
            self.clock_settles()?;
            self.clock.change(0, 0, CLOCK_OFF);
            self.delay_us(100);
            Ok(())
        }
    }

    /// Changes only the touch supply's bit, plus the shared ones it needs.
    fn set_analog(&mut self, on: bool) -> Result<(), Error> {
        let i2c = unsafe { i2c_init(c"/arm-io/i2c0".as_ptr()) };
        if i2c.is_null() {
            return Err(Error::Power);
        }
        let read = || {
            let mut value = 0;
            let failed = unsafe { i2c_read_reg16_8(i2c, PMIC, PMIC_SUPPLIES, &mut value) } != 0;
            (!failed).then_some(value)
        };
        let change = || {
            let old = read()?;
            let new = if on {
                old | PMIC_TOUCH | PMIC_SHARED
            } else {
                old & !PMIC_TOUCH
            };
            if new != old && unsafe { i2c_write_reg16_8(i2c, PMIC, PMIC_SUPPLIES, new) } != 0 {
                return None;
            }
            (read()? == new).then_some(())
        };
        let done = (0..3).find_map(|_| change());
        unsafe { i2c_shutdown(i2c) };
        done.ok_or(Error::Power)
    }
}

impl Chip for Board {
    fn set(&mut self, line: Line, on: bool) -> Result<(), Error> {
        match line {
            Line::Reset => self.output(PIN_RESET, !on),
            Line::AnalogSupply => return self.set_analog(on),
            Line::DigitalSupply => self.output(PIN_SUPPLY, on),
            Line::Clock => return self.set_clock(on),
            // High: not selected. Nothing has to release it
            Line::Select => self.output(PIN_SELECT, true),
        }
        Ok(())
    }

    fn attention(&mut self) -> bool {
        self.gpio.read(4 * PIN_ATTENTION) & 1 == 0
    }

    fn transfer(&mut self, tx: &[u8], rx: &mut [u8], hz: u32) -> Result<(), Error> {
        self.output(PIN_SELECT, false);
        self.delay_us(10);
        let result = self.spi.transfer(tx, rx, hz);
        self.delay_us(10);
        self.output(PIN_SELECT, true);
        Ok(result?)
    }

    fn delay_us(&mut self, us: u32) {
        unsafe { udelay(us) }
    }

    fn now_ms(&mut self) -> u64 {
        now_us() / 1000
    }
}
