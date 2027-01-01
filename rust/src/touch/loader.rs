// SPDX-License-Identifier: MIT
//! The touch chip's built-in loader: takes calibration and program after
//! power-on. 16-bit numbers go high byte first, 32-bit ones as two of those,
//! the low half first.

use super::{Chip, Error, FAST};
use alloc::vec::Vec;

const ASK: [u8; 2] = [0x1a, 0xa1];
const EMPTY: [u8; 2] = [0x18, 0xe1];
const WRITTEN: u16 = 0x4ad1;
const LOADED: u16 = 0x4bc1;

const VERSION: u32 = 0x1000_8ffc;
/// The one chip version that needs another value in `CLOCK_SETUP`.
const VERSION_A0: u32 = 0x434d_11a0;
const ENTRY: u32 = 0x1000_3400;

/// The settings before the program starts; 6068 is this iPad's.
const SETUP: [(u32, u32); 3] = [(0x1000_3060, 6068), (0x1000_305c, 0x20), (0x1000_3058, 6)];
const CLOCK_SETUP: u32 = 0x1000_3000;
const LAST_SETUP: (u32, u32) = (0x1000_3518, 1);

/// The most data in one load command for the calibration.
const PIECE: usize = 1008;

const TRIES: usize = 5;

/// One thing the program file asks for.
#[derive(Debug, PartialEq, Eq)]
enum Record<'a> {
    /// A complete load command.
    Send(&'a [u8]),
    /// This device's calibration, which has at most `most` bytes.
    Calibration { address: u32, most: usize },
    /// SPI settings, which are what we use anyway.
    Settings,
}

/// The records of a Z2FW file, or what is wrong with it.
fn records(file: &[u8]) -> Result<Vec<Record<'_>>, Error> {
    let word = |data: &[u8], at: usize| {
        let bytes = data.get(at..at + 4).ok_or(Error::BadFile)?;
        Ok::<u32, Error>(u32::from_le_bytes(bytes.try_into().unwrap()))
    };
    if !file.starts_with(b"Z2FW") || word(file, 4)? != 1 {
        return Err(Error::BadFile);
    }
    let mut rest = &file[8..];
    let mut out = Vec::new();
    while !rest.is_empty() {
        let (kind, size) = (word(rest, 0)?, word(rest, 4)? as usize);
        let content = rest[8..].get(..size).ok_or(Error::BadFile)?;
        rest = &rest[8 + size..];
        out.push(match kind {
            1 if size > 0 => Record::Send(content),
            4 => Record::Settings,
            6 if size == 12 && word(content, 8)? == 0 => {
                let (address, most) = (word(content, 0)?, word(content, 4)? as usize);
                Record::Calibration { address, most }
            }
            _ => return Err(Error::BadFile), // for another device
        });
    }
    if !out.iter().any(|r| matches!(r, Record::Send(_))) {
        return Err(Error::BadFile);
    }
    Ok(out)
}

/// Whether the file can be used, before the chip is switched on.
pub fn check(file: &[u8]) -> Result<(), Error> {
    records(file).map(|_| ())
}

fn sum(bytes: &[u8]) -> u32 {
    bytes
        .iter()
        .fold(0, |sum, &byte| sum.wrapping_add(byte as u32))
}

fn put(out: &mut Vec<u8>, value: u32) {
    out.extend((value as u16).to_be_bytes());
    out.extend(((value >> 16) as u16).to_be_bytes());
}

fn put_sum(out: &mut Vec<u8>, from: usize) {
    let sum = sum(&out[from..]) as u16;
    out.extend(sum.to_be_bytes());
}

fn load_command(address: u32, data: &[u8]) -> Vec<u8> {
    let mut out = [0x18, 0xe1, 0x30, 0x01].to_vec();
    out.extend(((data.len() / 4) as u16).to_be_bytes());
    put(&mut out, address);
    put_sum(&mut out, 4);
    for pair in data.chunks_exact(2) {
        out.extend([pair[1], pair[0]]);
    }
    put(&mut out, sum(data));
    out
}

fn send<C: Chip>(chip: &mut C, bytes: &[u8]) -> Result<(), Error> {
    chip.transfer(bytes, &mut [], FAST)
}

fn result<C: Chip>(chip: &mut C) -> Result<u16, Error> {
    let mut answer = [0; 2];
    chip.delay_us(500);
    chip.transfer(&ASK, &mut answer, FAST)?;
    Ok(u16::from_be_bytes(answer))
}

fn load<C: Chip>(chip: &mut C, command: &[u8]) -> Result<(), Error> {
    for _ in 0..TRIES {
        send(chip, command)?;
        if result(chip)? == LOADED {
            return Ok(());
        }
    }
    Err(Error::Load)
}

/// Asks the loader for nothing. Its answer is two words it always knows, but
/// `version` is what tells whether there is a chip.
pub fn empty<C: Chip>(chip: &mut C) -> Result<(), Error> {
    let mut command = ASK.to_vec();
    for _ in 0..7 {
        command.extend(EMPTY);
    }
    send(chip, &command)
}

fn version<C: Chip>(chip: &mut C) -> Result<u32, Error> {
    let mut command = [0x1c, 0x73].to_vec();
    put(&mut command, VERSION);
    put_sum(&mut command, 2);
    send(chip, &command)?;
    chip.delay_us(500);
    let mut answer = [0; 8];
    let ask = [0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1];
    chip.transfer(&ask, &mut answer, FAST)?;
    let half = |at: usize| u16::from_be_bytes([answer[at], answer[at + 1]]) as u32;
    match half(4) << 16 | half(2) {
        0 | u32::MAX => Err(Error::NoChip),
        version => Ok(version),
    }
}

fn write<C: Chip>(chip: &mut C, address: u32, value: u32) -> Result<(), Error> {
    let mut command = [0x1e, 0x33].to_vec();
    for word in [address, !0, value] {
        put(&mut command, word);
    }
    put_sum(&mut command, 2);
    send(chip, &command)?;
    match result(chip)? {
        WRITTEN => Ok(()),
        _ => Err(Error::Load),
    }
}

/// Loads everything and starts the program, which then needs 42 ms. Returns
/// the chip's version.
pub fn start<C: Chip>(chip: &mut C, file: &[u8], calibration: &[u8]) -> Result<u32, Error> {
    empty(chip)?;
    let version = version(chip)?;
    for record in records(file)? {
        match record {
            Record::Settings => {}
            Record::Send(command) => load(chip, command)?,
            Record::Calibration { address, most } => {
                if calibration.len() > most {
                    return Err(Error::NoCalibration);
                }
                for (i, piece) in calibration.chunks(PIECE).enumerate() {
                    load(chip, &load_command(address + (i * PIECE) as u32, piece))?;
                }
            }
        }
    }
    for (address, value) in SETUP {
        write(chip, address, value)?;
    }
    write(chip, CLOCK_SETUP, if version == VERSION_A0 { 2 } else { 3 })?;
    write(chip, LAST_SETUP.0, LAST_SETUP.1)?;

    send(chip, &[0x1f, 0x01])?;
    chip.delay_us(65_000);
    result(chip)?;
    let mut command = [0x1d, 0x53].to_vec();
    put(&mut command, ENTRY);
    command.extend([0, 1, 0, 0]);
    put_sum(&mut command, 2);
    send(chip, &command)?;
    Ok(version)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::touch::sim;

    #[test]
    fn commands_have_the_described_form() {
        // Four words of address and data by hand: 0x10009000 is 90 00 10 00
        assert_eq!(
            load_command(0x1000_9000, &[1, 2, 3, 4]),
            [0x18, 0xe1, 0x30, 0x01, 0, 1, 0x90, 0, 0x10, 0, 0, 0xa1, 2, 1, 4, 3, 0, 10, 0, 0]
        );
        let data = [0xff; 1008];
        let command = load_command(0, &data);
        assert_eq!(command[4..6], [0, 252]);
        // 1008 * 255 = 0x3ec10, low half first
        assert_eq!(command[command.len() - 4..], [0xec, 0x10, 0, 3]);
    }

    /// The real file isn't ours to publish: TOUCH_FILE=FILE checks it.
    #[test]
    fn the_real_file() {
        let Ok(path) = std::env::var("TOUCH_FILE") else {
            return;
        };
        let file = std::fs::read(path).unwrap();
        let found = records(&file).unwrap();
        let [Record::Settings, Record::Calibration { address, most }, Record::Send(command)] =
            found[..]
        else {
            panic!("other records");
        };
        assert_eq!((address, most), (0x1000_9000, 1024));
        // The program is one of our own load commands, byte for byte
        let swapped = &command[12..command.len() - 4];
        let data: Vec<u8> = swapped.chunks(2).flat_map(|p| [p[1], p[0]]).collect();
        assert_eq!(load_command(0, &data), command);
        std::println!("program: {} bytes", command.len());
    }

    #[test]
    fn damaged_and_foreign_files_are_refused() {
        let good = sim::firmware();
        assert_eq!(check(&good), Ok(()));
        for len in 0..good.len() {
            // Cut between two records it may still be a file, just shorter
            let _ = check(&good[..len]);
        }
        for (at, value) in [(0, b'X'), (4, 2), (8, 9), (12, 0xff), (15, 0xff)] {
            let mut bad = good.clone();
            bad[at] = value;
            assert_eq!(check(&bad), Err(Error::BadFile), "byte {}", at);
        }
        assert_eq!(check(&good[..8]), Err(Error::BadFile));
        assert_eq!(check(&good[..good.len() - 1]), Err(Error::BadFile));
    }
}
