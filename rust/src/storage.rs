// SPDX-License-Identifier: MIT
use crate::println;
use alloc::boxed::Box;
use core::cmp::min;
use core::ffi::c_void;
use fatfs::SeekFrom;

extern "C" {
    pub(crate) fn main_storage_read(lba: u64, buffer: *mut c_void) -> bool;
    fn main_storage_read_blocks(lba: u64, count: u32, buffer: *mut c_void) -> bool;
    fn main_storage_max_blocks() -> u32;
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

/// How many windows a [`BlockCache`] keeps.
const CACHE_WINDOWS: usize = 4;

/// The most blocks read at once: 256 KiB. A block at a time every command's
/// round trip is waited for, which on an iPhone 8 was 3 s for a kernel.
const WINDOW_BLOCKS: u64 = 64;

struct Window {
    first: u64,
    /// Blocks held from `first` on; 0: nothing.
    count: u64,
    used: u64,
    buf: Box<[SectorBuffer]>,
}

/// The windows of blocks read last. A FAT file is read a cluster at a time,
/// with a look at the allocation table between two clusters, so its reads go
/// back and forth between a table block and a data block; each has a window.
pub(crate) struct BlockCache {
    slots: [Window; CACHE_WINDOWS],
    size: u64,
    clock: u64,
}

impl BlockCache {
    /// Windows of `size` blocks.
    pub(crate) fn new(size: u64) -> BlockCache {
        let size = size.clamp(1, WINDOW_BLOCKS);
        BlockCache {
            slots: core::array::from_fn(|_| Window {
                first: 0,
                count: 0,
                used: 0,
                buf: unsafe { Box::new_zeroed_slice(size as usize).assume_init() },
            }),
            size,
            clock: 0,
        }
    }

    /// Block `lba` of the blocks below `end`: the copy held, else read with
    /// its window in the place of the one used longest ago. Where the window
    /// fails to read, the block is tried alone; one that fails is not kept.
    pub(crate) fn get<F>(&mut self, lba: u64, end: u64, mut read: F) -> Option<&[u8; SECTOR_SIZE]>
    where
        F: FnMut(u64, &mut [SectorBuffer]) -> bool,
    {
        self.clock += 1;
        let held = |slot: &Window| lba >= slot.first && lba - slot.first < slot.count;
        let slot = match self.slots.iter().position(held) {
            Some(slot) => slot,
            None => {
                let slot = (0..CACHE_WINDOWS)
                    .min_by_key(|&slot| self.slots[slot].used)
                    .unwrap_or(0);
                let window = &mut self.slots[slot];
                window.count = 0;
                let first = lba - lba % self.size;
                let count = self.size.min(end.saturating_sub(first));
                if count > lba - first && read(first, &mut window.buf[..count as usize]) {
                    (window.first, window.count) = (first, count);
                } else if read(lba, &mut window.buf[..1]) {
                    (window.first, window.count) = (lba, 1);
                } else {
                    return None;
                }
                slot
            }
        };
        let window = &mut self.slots[slot];
        window.used = self.clock;
        Some(&window.buf[(lba - window.first) as usize].0)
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
            cache: BlockCache::new(unsafe { main_storage_max_blocks() } as u64),
            pos: 0,
        }
    }

    /// A partition view starting at `offset`, limited to `blocks` 4 KiB
    /// blocks. An unrepresentable size becomes an empty view and fails closed.
    pub fn bounded(offset: u64, blocks: u64) -> MainStorage {
        MainStorage {
            offset,
            limit: Some(blocks.checked_mul(SECTOR_SIZE as u64).unwrap_or(0)),
            cache: BlockCache::new(unsafe { main_storage_max_blocks() } as u64),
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
            let end = match self.limit {
                Some(limit) => self.offset.saturating_add(limit / SECTOR_SIZE as u64),
                None => u64::MAX,
            };
            let Some(block) = self.cache.get(physical, end, |first, bufs| unsafe {
                main_storage_read_blocks(first, bufs.len() as u32, bufs.as_mut_ptr() as *mut c_void)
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
    use alloc::vec::Vec;

    /// A disk whose block `n` is filled with the byte `n`, noting its reads.
    fn disk(reads: &mut Vec<(u64, usize)>) -> impl FnMut(u64, &mut [SectorBuffer]) -> bool + '_ {
        move |first, bufs| {
            reads.push((first, bufs.len()));
            for (i, buf) in bufs.iter_mut().enumerate() {
                buf.0.fill((first + i as u64) as u8);
            }
            true
        }
    }

    fn check(cache: &mut BlockCache, lba: u64, end: u64, reads: &mut Vec<(u64, usize)>) {
        let block = cache.get(lba, end, disk(reads)).unwrap();
        assert!(block.iter().all(|&b| b == lba as u8));
    }

    #[test]
    fn a_table_window_and_a_data_window_are_each_read_once() {
        let mut reads = Vec::new();
        let mut cache = BlockCache::new(64);
        for i in 0..64 {
            check(&mut cache, 7, u64::MAX, &mut reads);
            check(&mut cache, 896 + i, u64::MAX, &mut reads);
        }
        assert_eq!(reads, [(0, 64), (896, 64)]);
    }

    #[test]
    fn a_disk_of_single_blocks_is_read_a_block_at_a_time() {
        let mut reads = Vec::new();
        let mut cache = BlockCache::new(1);
        for lba in [7, 900, 7, 901] {
            check(&mut cache, lba, u64::MAX, &mut reads);
        }
        assert_eq!(reads, [(7, 1), (900, 1), (901, 1)]);
    }

    #[test]
    fn the_window_used_longest_ago_makes_room() {
        let mut reads = Vec::new();
        let mut cache = BlockCache::new(1);
        for lba in [0, 1, 2, 3, 0, 100, 0, 1] {
            check(&mut cache, lba, u64::MAX, &mut reads);
        }
        // Block 0 was used again, so 100 took the place of block 1.
        assert_eq!(reads, [(0, 1), (1, 1), (2, 1), (3, 1), (100, 1), (1, 1)]);
    }

    #[test]
    fn a_window_ends_where_the_partition_does() {
        let mut reads = Vec::new();
        let mut cache = BlockCache::new(64);
        check(&mut cache, 130, 140, &mut reads);
        assert_eq!(reads, [(128, 12)]);
    }

    #[test]
    fn where_a_window_fails_the_block_is_read_alone() {
        let mut cache = BlockCache::new(64);
        let mut reads = Vec::new();
        let block = cache.get(5, u64::MAX, |first, bufs: &mut [SectorBuffer]| {
            bufs.len() == 1 && disk(&mut reads)(first, bufs)
        });
        assert!(block.unwrap().iter().all(|&b| b == 5));
        assert_eq!(reads, [(5, 1)]);
        // Only that block is held.
        check(&mut cache, 6, u64::MAX, &mut reads);
        assert_eq!(reads.len(), 2);
    }

    #[test]
    fn a_block_that_fails_to_read_is_not_kept() {
        let mut cache = BlockCache::new(64);
        assert!(cache.get(5, u64::MAX, |_, _| false).is_none());
        let mut reads = Vec::new();
        check(&mut cache, 5, u64::MAX, &mut reads);
        assert_eq!(reads, [(0, 64)]);
    }
}
