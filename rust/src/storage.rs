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

/// How many blocks a [`BlockCache`] keeps.
const CACHE_BLOCKS: usize = 4;

struct CachedBlock {
    lba: Option<u64>,
    used: u64,
    buf: Box<SectorBuffer>,
}

/// The blocks read last. A FAT file is read a cluster at a time, with a look
/// at the allocation table between two clusters, so its reads go back and
/// forth between a table block and a data block. Kept one block at a time,
/// each look dropped the data block and the next cluster read it again: 16
/// reads of every block of a file in 512-byte clusters.
pub(crate) struct BlockCache {
    slots: [CachedBlock; CACHE_BLOCKS],
    clock: u64,
}

impl BlockCache {
    pub(crate) fn new() -> BlockCache {
        BlockCache {
            slots: core::array::from_fn(|_| CachedBlock {
                lba: None,
                used: 0,
                buf: alloc_sector_buf(),
            }),
            clock: 0,
        }
    }

    /// Block `lba`: the copy held, else what `read` puts in the place of the
    /// block used longest ago. A block that fails to read is not kept.
    pub(crate) fn get<F>(&mut self, lba: u64, read: F) -> Option<&[u8; SECTOR_SIZE]>
    where
        F: FnOnce(u64, &mut SectorBuffer) -> bool,
    {
        self.clock += 1;
        let slot = match self.slots.iter().position(|slot| slot.lba == Some(lba)) {
            Some(slot) => slot,
            None => {
                let slot = (0..CACHE_BLOCKS)
                    .min_by_key(|&slot| self.slots[slot].used)
                    .unwrap_or(0);
                self.slots[slot].lba = None;
                if !read(lba, &mut self.slots[slot].buf) {
                    return None;
                }
                self.slots[slot].lba = Some(lba);
                slot
            }
        };
        self.slots[slot].used = self.clock;
        Some(&self.slots[slot].buf.0)
    }
}

pub struct MainStorage {
    offset: u64,
    limit: Option<u64>,
    cache: BlockCache,
    pos: u64,
}

impl MainStorage {
    pub fn new(offset: u64) -> MainStorage {
        MainStorage {
            offset: offset,
            limit: None,
            cache: BlockCache::new(),
            pos: 0,
        }
    }

    /// A partition view starting at `offset`, limited to `blocks` 4 KiB
    /// blocks. An unrepresentable size becomes an empty view and fails closed.
    pub fn bounded(offset: u64, blocks: u64) -> MainStorage {
        MainStorage {
            offset,
            limit: Some(blocks.checked_mul(SECTOR_SIZE as u64).unwrap_or(0)),
            cache: BlockCache::new(),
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

            let physical = lba.checked_add(self.offset).ok_or(())?;
            let Some(block) = self.cache.get(physical, |lba, buf| unsafe {
                main_storage_read(lba, buf.0.as_mut_ptr() as *mut c_void)
            }) else {
                println!(
                    "main_storage_read({}) failed (partition at block {}, byte {})",
                    physical, self.offset, self.pos
                );
                return Err(());
            };
            let copy_len = min(SECTOR_SIZE - off, buf.len());
            buf[..copy_len].copy_from_slice(&block[off..off + copy_len]);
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A disk whose block `n` is filled with the byte `n`, counting its reads.
    fn disk(reads: &mut u32) -> impl FnMut(u64, &mut SectorBuffer) -> bool + '_ {
        move |lba, buf| {
            *reads += 1;
            buf.0.fill(lba as u8);
            true
        }
    }

    #[test]
    fn a_table_block_and_a_data_block_are_each_read_once() {
        let mut reads = 0;
        let mut cache = BlockCache::new();
        for _ in 0..100 {
            for lba in [7, 900] {
                let mut read = disk(&mut reads);
                let block = cache.get(lba, &mut read).unwrap();
                assert!(block.iter().all(|&b| b == lba as u8));
            }
        }
        assert_eq!(reads, 2);
    }

    #[test]
    fn the_block_used_longest_ago_makes_room() {
        let mut reads = 0;
        let mut cache = BlockCache::new();
        for lba in 0..CACHE_BLOCKS as u64 {
            cache.get(lba, &mut disk(&mut reads)).unwrap();
        }
        // Block 0 is used again, so block 1 is now the oldest.
        cache.get(0, &mut disk(&mut reads)).unwrap();
        cache.get(100, &mut disk(&mut reads)).unwrap();
        assert_eq!(reads, CACHE_BLOCKS as u32 + 1);
        cache.get(0, &mut disk(&mut reads)).unwrap();
        assert_eq!(reads, CACHE_BLOCKS as u32 + 1);
        cache.get(1, &mut disk(&mut reads)).unwrap();
        assert_eq!(reads, CACHE_BLOCKS as u32 + 2);
    }

    #[test]
    fn a_block_that_fails_to_read_is_not_kept() {
        let mut cache = BlockCache::new();
        assert!(cache
            .get(5, |_, buf| {
                buf.0.fill(0xee);
                false
            })
            .is_none());
        let mut reads = 0;
        let block = cache.get(5, &mut disk(&mut reads)).unwrap();
        assert!(block.iter().all(|&b| b == 5));
        assert_eq!(reads, 1);
    }
}
