// SPDX-License-Identifier: MIT
use crate::println;
use alloc::boxed::Box;
use core::cmp::min;
use core::ffi::c_void;
use fatfs::SeekFrom;

extern "C" {
    pub(crate) fn main_storage_read(lba: u64, buffer: *mut c_void) -> bool;
}

const SECTOR_SIZE: usize = 4096;

pub type Error = ();

#[repr(C, align(4096))]
pub(crate) struct SectorBuffer(pub(crate) [u8; SECTOR_SIZE]);

pub(crate) fn alloc_sector_buf() -> Box<SectorBuffer> {
    let p: Box<SectorBuffer> = unsafe { Box::new_zeroed().assume_init() };
    debug_assert_eq!(0, p.0.as_ptr().align_offset(4096));
    p
}

pub struct MainStorage {
    offset: u64,
    limit: Option<u64>,
    lba: Option<u64>,
    buf: Box<SectorBuffer>,
    pos: u64,
}

impl MainStorage {
    pub fn new(offset: u64) -> MainStorage {
        MainStorage {
            offset: offset,
            limit: None,
            lba: None,
            buf: alloc_sector_buf(),
            pos: 0,
        }
    }

    /// A partition view starting at `offset`, limited to `blocks` 4 KiB
    /// blocks. An unrepresentable size becomes an empty view and fails closed.
    pub fn bounded(offset: u64, blocks: u64) -> MainStorage {
        MainStorage {
            offset,
            limit: Some(blocks.checked_mul(SECTOR_SIZE as u64).unwrap_or(0)),
            lba: None,
            buf: alloc_sector_buf(),
            pos: 0,
        }
    }
}

impl fatfs::IoBase for MainStorage {
    type Error = Error;
}

impl fatfs::Read for MainStorage {
    fn read(&mut self, mut buf: &mut [u8]) -> Result<usize, Self::Error> {
        let mut read = 0;
        let end = self
            .pos
            .checked_add(u64::try_from(buf.len()).map_err(|_| ())?)
            .ok_or(())?;
        if self.limit.map_or(false, |limit| end > limit) {
            return Err(());
        }

        while !buf.is_empty() {
            let lba = self.pos / SECTOR_SIZE as u64;
            let off = (self.pos % SECTOR_SIZE as u64) as usize;

            if Some(lba) != self.lba {
                let physical = lba.checked_add(self.offset).ok_or(())?;
                if !unsafe { main_storage_read(physical, self.buf.0.as_mut_ptr() as *mut c_void) } {
                    println!(
                        "main_storage_read({}) failed (partition at block {}, byte {})",
                        physical, self.offset, self.pos
                    );
                    return Err(());
                }
                self.lba = Some(lba);
            }
            let copy_len = min(SECTOR_SIZE - off, buf.len());
            buf[..copy_len].copy_from_slice(&self.buf.0[off..off + copy_len]);
            buf = &mut buf[copy_len..];
            read += copy_len;
            self.pos = self.pos.checked_add(copy_len as u64).ok_or(())?;
        }
        Ok(read)
    }
}

impl fatfs::Write for MainStorage {
    fn write(&mut self, _buf: &[u8]) -> Result<usize, Self::Error> {
        Err(())
    }
    fn flush(&mut self) -> Result<(), Self::Error> {
        Err(())
    }
}

impl fatfs::Seek for MainStorage {
    fn seek(&mut self, from: SeekFrom) -> Result<u64, Self::Error> {
        let pos = match from {
            SeekFrom::Start(n) => n,
            SeekFrom::End(n) => self.limit.ok_or(())?.checked_add_signed(n).ok_or(())?,
            SeekFrom::Current(n) => self.pos.checked_add_signed(n).ok_or(())?,
        };
        if self.limit.map_or(false, |limit| pos > limit) {
            return Err(());
        }
        self.pos = pos;
        Ok(self.pos)
    }
}
