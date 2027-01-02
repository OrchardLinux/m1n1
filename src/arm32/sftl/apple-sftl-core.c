// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple VFL/SwissPPNFTL recovery for the measured 16 GB and 64 GB PPN layouts,
 * and append for the 64 GB layout.
 *
 * Format and replay rules are ported from Orchard's P105 Python reference
 * (ftl_map.py, ftl_load.py, ftl_log.py and ftl_append.py). It was checked
 * against native iOS logical reads. This code contains no captured firmware
 * or device data. Unsupported formats fail before a block device is created.
 */
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl.h"
#include "apple-sftl-vfl.h"
#include "apple-sftl-reclaim.h"
#include "apple-sftl-account.h"

/* Array bounds: the largest supported package. */
#define SFTL_MAX_BLOCKS	2088U
#define SFTL_MAX_SUBBLOCKS 2086U
#define SFTL_MAX_LANES	16U
#define SFTL_MAX_VFL_PAGES 128U
#define SFTL_MAX_PROVIDER (SFTL_MAX_SUBBLOCKS * 8192U)
#define SFTL_UNMAPPED	U32_MAX
#define SFTL_SEQUENCE	GENMASK_ULL(47, 0)
#define SFTL_MAX_CONTEXTS 16U
#define SFTL_META	16U
#define SFTL_CHUNK	4096U
#define SFTL_PAD	0xffff0000U
#define SFTL_TRIM	0xffff0001U
/* cxtSaveSB serializes the role in byte zero of each 8-byte block entry. */
enum sftl_block_role {
	SFTL_CLEAN_FREE = 1,
	SFTL_CLOSED_DATA = 3,
	SFTL_OPEN_DATA = 4,
	SFTL_CONTEXT = 7,
	SFTL_DIRTY_FREE = 9,
};

#define SFTL_FOOTER_CHUNKS 32U
#define SFTL_FAIL_MAX 8U	/* program failures per session before the writer stops */
/* Pages with missing sequences a load accounts: a stripe's for each failure. */
#define SFTL_MISSING_MAX (SFTL_FAIL_MAX * 16U)
#define SFTL_RETRY 1		/* the block was given up: offer the page again */
#define SFTL_CLAIM_TIMEOUT (500U * HZ)
#define SFTL_GC_VICTIMS 4U	/* partly live blocks one compaction moves at most */
#define SFTL_FOOTER_BYTES (SFTL_FOOTER_CHUNKS * SFTL_CHUNK)
#define SFTL_GC_MAP_BYTES (8U * 1024 * 1024) /* per map, on the measured 512 MiB P105 */

/*
 * One measured package and the storage format on it. A lane is one CAU of
 * one bus, lane = cau * 2 + bus. A superblock is the same physical block in
 * every lane that the VFL lists for the FTL; its addresses step through the
 * lanes in order, four logical pages per physical page.
 */
struct sftl_geometry {
	u16 buses, caus, lanes;
	u16 blocks;		/* physical blocks per CAU */
	u16 pages;		/* MLC pages per block */
	u16 subblocks;		/* FTL superblocks, VFL header +12 and +14 */
	u16 vfl_pages;		/* SLC pages in one VFL bank member */
	u16 vfl_first;		/* lowest physical block of a VFL member */
	u16 bootstrap[2];	/* blocks whose page zero can seed the member list */
	u16 nr_bootstrap;
	u16 map_batch;		/* native map records are a multiple of this */
	u32 disk_pages;		/* logical pages exported as the disk */
	u32 lpages;		/* logical pages including the hidden tail */
	bool writer;		/* append, reclamation and checkpoints are modelled */
	bool fenced_write;	/* block writes require a validated Linux LwVM partition fence */
	bool summary_sequences;	/* a summary may consume one sequence per chunk */
	bool degrade_remnants;	/* a context block with an unknown base only blocks writes */
	bool hidden_tail_type2;	/* iOS 9 writes the hidden tail as type 2, flag 1 */
	u8 lpp;			/* 4 KiB logical pages per physical page: 4 (16 KiB), 2 (8 KiB) */
	bool reused_names;	/* a named older context block may hold newer user data */
	bool moved_epochs;	/* GC-moved (flag 1) data after a checkpoint keeps its user epoch */
	bool older_epoch_subtype1;	/* type 1, flag 1 after the checkpoint may keep an
					 * older user epoch. 16 GB only until confirmed on
					 * the device: it is read-only, while a 64 GB
					 * checkpoint would persist a wrong acceptance.
					 */
	bool equal_sequences;	/* replay a record that repeats the previous sequence */
	bool blank_dirty_first;	/* take a blank dirty-free block before a clean one:
				 * only where a device has shown iOS replay Linux
				 * data from a block its context lists as dirty-free
				 */
	u8 footer_chunks;	/* width of the summary Linux closes a block with,
				 * in 4 KiB chunks; 0 means SFTL_FOOTER_CHUNKS
				 */
	bool cut_summaries;	/* a full summary with no end entry lacks its last runs */
	/*
	 * A torn page iOS left in an open block stays where it is: 12H321's
	 * replay (s_cxt_replay_streams, 0x80dcf8c8) keeps the records before
	 * it, never appends to the block and moves nothing; the block is
	 * reclaimed once it holds no valid page (0x80dd65e4).
	 */
	bool torn_in_place;
	/*
	 * A block the selected table saves as context may hold user data:
	 * 12H321 types superblocks from their own pages (s_cxt_scan_diff,
	 * 0x80dd010c), erases the context sites the loaded base does not
	 * name at boot and reuses them for data.
	 */
	bool stale_context_role;
	/*
	 * 12H321's block scan (s_btoc_read, 0x80dcf0f8) takes a journal
	 * record by its type and LBA alone: type 1 or 2, an LBA below the
	 * logical page count or a token. The subtype and the user word are
	 * not looked at; the user word only feeds the block's statistics.
	 */
	bool type_lba_records;
	/*
	 * One VFL bank may be blank on every copy. 12H321's format erases
	 * both banks and writes one; the other stays blank until the first
	 * wrap (_copyVFLCxtToOtherPair, 0x80de4b68), which erases it again
	 * before copying. _ppnvflOpen (0x80de2274) then takes the bank whose
	 * page 0 is a header, with no rewrite flag. Linux's bank rotation
	 * models 13G36 and stays off on such a layout.
	 */
	bool blank_vfl_bank;
	/*
	 * A newest context generation that stops short of the whole map is a
	 * save cut by a power loss: 12H321 tries it first, fails it ("tree not
	 * fully loaded", s_cxt_load 0x80dd0814), takes the previous one and
	 * erases the cut site at boot (0x80dd07ac). The writer erases it
	 * before its first write; without this an incomplete save is read-only.
	 */
	bool torn_context_loses;
	/*
	 * A save's and a reclaim's checks reload the media targeted
	 * (sftl_reload()): what this writer has proven since a full load is
	 * not read again. Other layouts keep the full reload.
	 */
	bool targeted_reload;
	/*
	 * A summary's pad and TRIM runs below the selected checkpoint change
	 * nothing in a replay (s_cxt_replay_streams, 0x80dcf8c8), so a closed
	 * block holding them is retired like one holding only stale data.
	 */
	bool retire_tokens;
	/* The checkpoint policy of the FTL on the media, where the provider
	 * brings none: no board names, only what the layout's FTL writes.
	 */
	const struct apple_sftl_checkpoint_ops *checkpoint;
	/* One-site layouts: compact partly live blocks while no more than
	 * this many blocks are free besides the save site (sftl_collect).
	 */
	u8 gc_reserve;
	/*
	 * One-site layouts whose FTL reserves a second site for each save:
	 * its cxtSave (s_cxt_alloc_sbs) holds sites until its worst-case
	 * context fits, and the base names them all, though the save fills
	 * only the first. A save here names a blank spare after its site.
	 */
	bool spare_site;
	/* The FTL on the media replays the TRIM records Linux writes, and a
	 * device has booted it after some: discard is offered by default.
	 */
	bool native_trim;
	/*
	 * The VFL header's words at +4 and +8 are all ones, where 12H321
	 * and 13G36 write the logical page count and 0x100000: the header
	 * of the FTL that formatted an iPhone 4s (sftl_32gb_2064).
	 */
	bool vfl_words_unset;
	/*
	 * The first record after the selected save need not carry the next
	 * sequence: the records that are there are replayed in their order,
	 * as Project Cascadia's reader replays every record newer than the
	 * save. Such a context is degraded, so nothing is ever appended to
	 * its journal, whatever the provider can do.
	 */
	bool save_gap;
	/*
	 * The journal may go on at the save's first sequence + skip_after_save
	 * instead of at the next sequence, once, where the save has
	 * skip_save_records records: this FTL's own numbering (see
	 * sftl_32gb_2064), with nothing missing in between. Zero: never.
	 */
	u16 skip_after_save;
	u8 skip_save_records;
	/*
	 * In an open block, a blank page may lie before programmed pages of
	 * its own stripe (the same page of later lanes). The blank page keeps
	 * its sequences, as a torn page does, and the block is torn. Seen on
	 * an iPhone 4s (sftl_32gb_2064), one page in the last stripe written.
	 *
	 * The last stripe written may then hold any of it: several blank
	 * pages before programmed ones, torn pages, and programmed pages
	 * behind a torn one. That is what a stop leaves while the lanes of a
	 * stripe are programmed on both buses at once. Nothing may follow in a
	 * later stripe, and no gap may reach across stripes.
	 */
	bool stripe_holes;
};

/* 64 GB Hynix PPN with 13G36 (iOS 9.3.5) on the media. */
static const struct sftl_geometry sftl_64gb = {
	.buses = 2, .caus = 8, .lanes = 16, .blocks = 2088, .pages = 128,
	.subblocks = 2086, .vfl_pages = 64, .vfl_first = 2056,
	.bootstrap = { 2087 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH,
	.disk_pages = 15625000, .lpages = 15625016, .writer = true,
	.fenced_write = true, .lpp = 4,
	/*
	 * 13G36 keeps 12H321's context format, save and boot (s_cxt_load
	 * 0x8108dca0, cxtSaveSB 0x8108e7e4), so the iPhone 5's facts below
	 * hold here too, with blank_vfl_bank left off: Linux's bank
	 * rotation models 13G36.
	 */
	.reused_names = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.torn_context_loses = true,
	.retire_tokens = true,
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	/* 13G36's floor, as 12H321's: the context plus six superblocks. */
	.gc_reserve = 6,
	/* Its worst-case context needs two 16 KiB sites on this geometry. */
	.spare_site = true,
};

/*
 * 16 GB Hynix PPN with 12H321 (iOS 8.4.1) on the media, as Cascadia
 * measured it: two CAUs per bus, 1064 blocks of 256 pages, banks in the
 * order (bus 0, cau 0), (bus 1, cau 0), (bus 0, cau 1), (bus 1, cau 1),
 * 1055 superblocks of 4096 slots, the VFL in blocks 1062 and 1063 of every
 * bank, 3906250 exported and 16 hidden logical pages. A context has at
 * least 32 range records, rounded up to a multiple of 16, and a summary of
 * 4 or 8 chunks may count its own chunks in its sequence span.
 */
static const struct sftl_geometry sftl_16gb = {
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1064, .pages = 256,
	.subblocks = 1055, .vfl_pages = 128, .vfl_first = 1062,
	.bootstrap = { 1063, 1062 }, .nr_bootstrap = 2,
	.map_batch = 16,
	.disk_pages = 3906250, .lpages = 3906266,
	.writer = true,
	.fenced_write = true,
	.summary_sequences = true,
	.degrade_remnants = true,
	.hidden_tail_type2 = true,
	.lpp = 4,
	.older_epoch_subtype1 = true,
	.footer_chunks = 16,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	.blank_dirty_first = true,
	.torn_context_loses = true,
	.targeted_reload = true,
	.retire_tokens = true,
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	.gc_reserve = 6,
};

/*
 * 32 GB Hynix PPN 1.6 with 13G37 (iOS 9.3.6) on the media, an iPad3,3, as
 * measured read-only on 2026-12-02: four packages of two CAUs, eight lanes
 * (lane = bus + 2 * (2 * CE + CAU)), 2048 blocks of 256 pages of 8 KiB, so two
 * logical pages per physical page. 2032 superblocks; the VFL in block 2041 of
 * every lane (group 0 lanes 0-3, group 1 lanes 4-7); the native context
 * sections round to whole 2-record pages; 16-record map batches (measured on
 * a 32 GB iPad3,1 running 11B554a / iOS 7.0.4 with 208 map records); 7812500
 * exported and 16 hidden logical pages; footers of 2-10 chunks. iOS names the
 * previous context block after a checkpoint and may already have reused it for
 * user data. Its garbage collector also moves user data after a checkpoint
 * (kind 1, flag 1) and the moved pages keep their original user epoch, as a
 * relocation does: seen on 2026-12-02 after a 2.8 GB write (block 1747, epoch
 * 0x15ec at sequence 0x18bc7362). Reads only: no writer, reclamation or VFL
 * rotation.
 */
static const struct sftl_geometry sftl_32gb = {
	.buses = 2, .caus = 4, .lanes = 8, .blocks = 2048, .pages = 256,
	.subblocks = 2032, .vfl_pages = 128, .vfl_first = 2032,
	.bootstrap = { 2041 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH,
	.disk_pages = 7812500, .lpages = 7812516,
	.summary_sequences = true, .degrade_remnants = true,
	.hidden_tail_type2 = true, .lpp = 2,
	.footer_chunks = 16,
	.cut_summaries = true,
	.reused_names = true, .moved_epochs = true,
	.older_epoch_subtype1 = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.torn_context_loses = true,
	.retire_tokens = true,
};

/*
 * 64 GB PPN 1.3 with 12H321 (iOS 8.4.1) on the media, an iPad3,3, measured
 * read-only: four packages of four CAUs (CE0 and CE1 on both buses), 16 lanes
 * (lane = bus + 2 * (4 * CE + CAU)), 2064 blocks of 256 pages of 8 KiB (two
 * 4 KiB logical pages per physical page). 2057 superblocks; the VFL in block
 * 2061 of lanes 0-7 (group 0 lanes 0-3, group 1 lanes 4-7, 128 SLC pages);
 * 15625000 exported and 16 hidden logical pages. The shared writer appends
 * and reuses blank blocks here as on the 16 KiB layout (linux#167: round
 * trips between iOS 8.4.1 and Linux on a 64 GB iPad3,3).
 */
static const struct sftl_geometry sftl_64gb_8k = {
	.buses = 2, .caus = 8, .lanes = 16, .blocks = 2064, .pages = 256,
	.subblocks = 2057, .vfl_pages = 128, .vfl_first = 2057,
	.bootstrap = { 2061 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH,
	.disk_pages = 15625000, .lpages = 15625016,
	.writer = true,
	.fenced_write = true,
	/* linux#167: 12H321 took seven such blocks back on a j2a, data intact */
	.blank_dirty_first = true,
	.summary_sequences = true, .degrade_remnants = true,
	.hidden_tail_type2 = true, .lpp = 2,
	.reused_names = true, .moved_epochs = true,
	.older_epoch_subtype1 = true,
};

/*
 * 32 GB PPN 1.0.3 as an iPhone 4s (N94) has it, read on the device through
 * the raw MTDs on 2026-12-30; the iOS version on the media is not known.
 * Two buses of four CAUs, eight lanes, 2064 blocks of 256 pages of 8 KiB,
 * two logical pages a physical page. The first page of block 2061 is a VFL
 * header on lanes 0-3 (metadata 20 ff ff 00, age 0xffffffff) and blank on
 * lanes 4-7: its member list at +0x100 names block 2061 of lanes 0 to 7, and
 * +12 and +14 say 2054 superblocks. Its words at +4 and +8 are all ones.
 * The LwVM header in logical page 0 gives a medium of 32000000000 bytes,
 * 7812500 logical pages, and type-2 records go up to page 7812515. The
 * context (block 337) has the sections of the 8 KiB 64 GB layout, sized for
 * 2054 superblocks: 2 base, 2 statistics, 6 block table, 10 user sequence
 * and 4 read count records, then range records in which 0xffffff is an
 * unmapped run, padded with all-ones records up to the sixteenth. Data
 * records are type 1 with flag 0 or 1, moved ones (flag 1) with an older
 * user epoch among them, and type 2 with flag 0 or 1 in the hidden tail;
 * summaries are 2 or 4 chunks in the last page of a block's last lane.
 *
 * That save's block table lists blocks 337, 362 and 565 as context; 362
 * has been erased since and is an open block of user data. Its first
 * record has sequence 0x3141fdc1, the save's records are 0x3141edc0 and
 * up to 0x3141ede7 (24 fixed and 16 range records), and the
 * eight lanes hold no record between the two. The block table has blocks
 * 242 and 807 open, and both are blank now. With the records of blocks 362
 * and 1941 replayed over the save, 664603 of the 664663 mapped logical
 * pages are where the metadata of their page says; the other 60, all in
 * the Data partition, still point into block 807 and read as erased. What
 * the missing sequences held is not known, so the gap is taken on this
 * layout only, and a disk loaded over it is read-only.
 *
 * That first record is the save's first sequence + 0x1001, and that is the
 * FTL's numbering, not a loss. Three saves of that phone, each of 40
 * records, were read on 2026-12-30 (two whole-flash metadata reads and the
 * load in between):
 *
 * - from 826404288: no record up to 826408384, then 826408385 at slot 0
 *   of block 362;
 * - ending at 826521750: 120 records right behind it at that load; in the
 *   later read the save and those are erased, and block 1098 starts at slot
 *   0 with 826525808, which is 4058 behind the save's last sequence as in
 *   the other two;
 * - from 826551024: no record up to 826555120, then 826555121 at slot 0
 *   of block 1424.
 *
 * Each time the record at + 0x1001 is a moved one (type 1, flag 1) that
 * opens a block, no lane has a record with a skipped sequence, and iOS went
 * on from the first two states. Of the 386 block openings in the two reads
 * no other follows a save. No word of the saves holds a sequence near the
 * skip. So a journal that goes on at exactly the save's first sequence
 * + 0x1001, after any records that follow the save in order, is whole
 * (skip_after_save), for a save of 40 records: with that count, + 0x1001
 * from the first and + 4058 from the last are the same, and no save of
 * another size was seen. Any other gap after the save is still taken
 * degraded (save_gap). What makes the FTL skip is not shown; that it does
 * so when it starts, from the save it loaded, fits all three. An older
 * skip of 4094 between block 172's last record and block 262's first
 * (825605326) has no save left near it.
 *
 * The VFL's other pages are SLC and were not read: the loader checks them as
 * on every layout and refuses what differs.
 *
 * Written through the LwVM write fence where the provider programs and
 * erases (apple-h2fmi's narrow_write), with what the iPad 3's layout for the
 * same iOS below runs with (sftl_16gb_8k, linux#776: installs and iOS round
 * trips on that tablet): Linux records after iOS's, blocks closed with one
 * summary chunk for every 256 slots, 12H321's one-site saves, reclaim.
 * Shown on this phone: iOS's own summaries have 2 or 4 chunks, the fewest
 * that hold their entries, and all end with an end entry (so no
 * cut_summaries); a save has 16 range records; iOS numbers on from the last
 * record when it starts, or from the save's first sequence + 0x1001 if that
 * is further, so appending at the next sequence needs no skip. And once
 * (2026-12-31): Linux rewrote one LwVM header page, closed its block with a
 * 16-chunk summary and saved; iOS then started, kept that block, numbered
 * on from Linux's save + 0x1001 and wrote its own save. Not shown: a whole
 * install, reclaim, and where iOS skips to behind a save of more than 40
 * records, which the loader then takes degraded.
 */
static const struct sftl_geometry sftl_32gb_2064 = {
	.buses = 2, .caus = 4, .lanes = 8, .blocks = 2064, .pages = 256,
	.subblocks = APPLE_SFTL_N94_32GB_SUBBLOCKS, .vfl_pages = 128,
	.vfl_first = APPLE_SFTL_N94_32GB_SUBBLOCKS,
	.bootstrap = { 2061 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH,
	.disk_pages = 7812500, .lpages = APPLE_SFTL_N94_32GB_LOGICAL_PAGES,
	.writer = true,
	.fenced_write = true,
	.blank_dirty_first = true,
	.summary_sequences = true,
	.lpp = 2,
	.footer_chunks = 16,
	.hidden_tail_type2 = true,
	.reused_names = true,
	.moved_epochs = true,
	.older_epoch_subtype1 = true,
	.degrade_remnants = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	.torn_context_loses = true,
	.targeted_reload = true,
	.retire_tokens = true,
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	.gc_reserve = 6,
	.vfl_words_unset = true,
	.save_gap = true,
	.skip_after_save = 0x1001,
	.skip_save_records = 40,
	.stripe_holes = true,
};

/*
 * 16 GB PPN 1.3 with 13G37 (iOS 9.3.6) on the media, an iPad3,3: two
 * packages of two CAUs (CE0 on both buses, ce-bitmap 0x101), 4 lanes,
 * 2064 blocks of 256 pages of 8 KiB (two 4 KiB logical pages per physical
 * page). 2048 superblocks; VFL in blocks 2061 and 2060 of lanes 0-3 (128
 * SLC pages); 3906250 exported and 16 hidden logical pages. Read-only.
 */
static const struct sftl_geometry sftl_16gb_8k = {
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 2064, .pages = 256,
	.subblocks = 2048, .vfl_pages = 128, .vfl_first = 2048,
	.bootstrap = { 2061, 2060 }, .nr_bootstrap = 2,
	.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH,
	.disk_pages = 3906250, .lpages = 3906266,
	.summary_sequences = true, .degrade_remnants = true,
	.hidden_tail_type2 = true, .lpp = 2,
	.footer_chunks = 8,
	.cut_summaries = true,
	.reused_names = true, .moved_epochs = true,
	.older_epoch_subtype1 = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	.torn_context_loses = true,
	.retire_tokens = true,
};

/*
 * iPhone 5 (N42) 16 GB SanDisk PPN, 12H321 (iOS 8.4.1) on the media: the
 * P105 16 GB layout (same 12H321 FTL) with 1056 instead of 1064 blocks per
 * CAU, as measured on the device: 2 buses of 2 CAUs (4 lanes), 256 MLC and
 * 128 SLC pages a block, 1046 superblocks of 4096 slots (VFL header +12 and
 * +14), an 8-block BFN area in 1046..1053 (effaceable storage, NVRAM,
 * syscfg, firmware), the VFL in blocks 1054 and 1055, 3906250 exported and
 * 16 hidden logical pages, map batches of 16, summaries of 4 to 16 chunks.
 * The loader still checks the superblock count, the VFL members and the
 * context cursor against the media and refuses on a mismatch. The shared
 * writer appends here behind the LwVM fence. The write facts are linux#69's,
 * whose own writer appended and closed blocks on this layout that iOS 8.4.1
 * read back, through several installs on an iPhone 5.
 */
static const struct sftl_geometry sftl_16gb_n42 = {
	.lpp = 4,
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1056, .pages = 256,
	.subblocks = 1046, .vfl_pages = 128, .vfl_first = APPLE_SFTL_N42_VFL_FIRST,
	.bootstrap = { 1055, 1054 }, .nr_bootstrap = 2,
	.map_batch = 16,
	.disk_pages = 3906250, .lpages = 3906266,
	.writer = true,
	.fenced_write = true,
	.summary_sequences = true,
	.equal_sequences = true,
	/* 12H321 closes these 4096-slot blocks with 4 to 16 chunks */
	.footer_chunks = 16,
	/* 12H321 names the previous save's block in a new save, then erases it
	 * and fills it with data (sftl_16gb_n41).
	 */
	.reused_names = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	/*
	 * 12H321 types every superblock from its own first and last pages at
	 * boot (s_cxt_scan_diff, 0x80dd010c), not from the saved role, and its
	 * allocator takes types 1, 2 and 9 alike, erasing 2 and 9 before use
	 * (s_sb_alloc, 0x80dd5e88). linux#69's writer reused only erased blank
	 * dirty-free blocks on an iPhone 5 through several installs that iOS
	 * 8.4.1 booted after; linux#167 showed the same FTL on a j2a.
	 */
	.blank_dirty_first = true,
	.torn_context_loses = true,
	.targeted_reload = true,
	.retire_tokens = true,
	/* One-site saves as 12H321's cxtSave (0x80dd10e0) writes them. */
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	/* 12H321's floor: (C + 6) superblocks beyond the request, C = 1 the
	 * context (s_gc_make_write_space 0x80dd381c); the save site is C.
	 */
	.gc_reserve = 6,
	/*
	 * 12H321 writes a TRIM as one type-2 record with LBA 0xffff0001 and
	 * a payload of a count and (start, length) ranges (0x80dd79ac), and
	 * its replay applies such a record by its first chunk alone
	 * (s_cxt_replay_streams 0x80dcf8c8). Linux writes one range and pads
	 * the rest of the page, byte for byte as linux#69 did. iOS 8.4.1
	 * booted on an iPhone 5 after linux#69 had trimmed blocks that its
	 * saved context still mapped (2026-12-04), and after this writer's
	 * fstrim with no save after it (2026-12-09).
	 */
	.native_trim = true,
};

/*
 * iPhone 5 (N41) 16 GB PPN, 12H321 (iOS 8.4.1): the N42's FTL on a package
 * of 2088 blocks of 128 MLC (64 SLC) pages, two CAUs on each of two buses,
 * as read on a live N41AP (2026-12-20): VFL headers mirrored on all four
 * lanes in blocks 2086 and 2087 (SLC), FTL and VFL superblocks 2079, so
 * 2048-slot superblocks and a 7-block area in 2079..2085. The shared
 * fenced writer appends behind the LwVM fence; the provider never erases
 * at or above block 2079.
 */
static const struct sftl_geometry sftl_16gb_n41 = {
	.lpp = 4,
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 2088, .pages = 128,
	.subblocks = APPLE_SFTL_N41_SUBBLOCKS, .vfl_pages = 64, .vfl_first = APPLE_SFTL_N41_VFL_FIRST,
	.bootstrap = { 2087, 2086 }, .nr_bootstrap = 2,
	.map_batch = 16,
	.writer = true,
	.fenced_write = true,
	.disk_pages = 3906250, .lpages = 3906266,
	.summary_sequences = true,
	.equal_sequences = true,
	/* 12H321 closes these 2048-slot blocks with a 4-chunk summary in the
	 * last page of lane 3 (blocks 1, 100 and 2000 read on 2026-12-20). Its
	 * 1024 entries are too few for a block of single 4 KiB writes, whose
	 * every record is a run of its own: 8 chunks hold 2040 runs and the end.
	 */
	.footer_chunks = 8,
	.cut_summaries = true,
	/* 12H321 names the previous save's block in a new save, then erases it
	 * and fills it with data: seen on an N41AP on 2026-12-23 (block 924,
	 * named by the save in block 2006, held newer type-1 pages).
	 */
	.reused_names = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	/* Allocation, checkpoints, reclaim and TRIM as on the N42, which runs
	 * the same 12H321 FTL: see sftl_16gb_n42 for where each comes from.
	 */
	.blank_dirty_first = true,
	.torn_context_loses = true,
	.targeted_reload = true,
	.retire_tokens = true,
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	.gc_reserve = 6,
	.native_trim = true,
};

static const struct sftl_geometry *const sftl_geometries[] = {
	&sftl_64gb,
	&sftl_16gb,
	&sftl_32gb,
	&sftl_64gb_8k,
	&sftl_32gb_2064,
	&sftl_16gb_8k,
	&sftl_16gb_n42,
	&sftl_16gb_n41,
};

struct sftl_run {
	struct rb_node node;
	struct sftl_run *retired_next;
	u32 start, end, provider;
};

/* stamp packs the native 48-bit sequence with its flags and record type. */
struct sftl_record {
	u64 stamp;
	u32 key, address;
};

struct sftl_records {
	struct sftl_record *items;
	u32 count, capacity;
};

struct apple_sftl {
	struct apple_ppn *ppn;
	const struct sftl_geometry *profile;	/* the table entry the provider matched */
	const struct sftl_geometry *geo;	/* &medium below */
	/* The layout as this medium has it: the profile, with the superblock
	 * count of its own VFL header (sftl_vfl_load_refs).
	 */
	struct sftl_geometry medium;
	struct apple_sftl_vfl_source vfl_source;
	bool vfl_degraded, context_degraded, native_context;
	u8 roles[SFTL_MAX_SUBBLOCKS], block_flags[SFTL_MAX_SUBBLOCKS];
	u16 wear[SFTL_MAX_SUBBLOCKS];
	struct rb_root runs;
	struct sftl_records context;
	struct apple_sftl_user_seq *closed_user_seq;
	u32 nr_runs;
	u16 lanes[SFTL_MAX_BLOCKS];
	DECLARE_BITMAP(reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(vfl_reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(unknown_lane_flags, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(checkpoint_used, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(old_closed, SFTL_MAX_BLOCKS);
	/* Journal trims newer than the selected checkpoint still affect replay. */
	DECLARE_BITMAP(trim_pinned, SFTL_MAX_BLOCKS);
	u64 checkpoint_start;
	u64 checkpoint_sequence, sequence, journal_sequence;
	DECLARE_BITMAP(candidates, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(fallback_occupied, SFTL_MAX_SUBBLOCKS);
	DECLARE_BITMAP(used, SFTL_MAX_BLOCKS);
	u32 *live_refs;
	bool live_refs_valid;
	u32 next_candidate, append_block, append_position, append_capacity, spare;
	const struct apple_sftl_checkpoint_ops *checkpoint_ops;
	void *checkpoint_priv;
	u32 footer_runs;
	u64 append_base;
	u8 *footer;
	bool writer_prepared;
	u8 *page;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 lpp, psize, osize;	/* from the geometry: chunks, data and OOB bytes per page */
	/* Blocks given up after a failed program in this session. Their live
	 * data moves to the append point; they are never programmed again.
	 */
	DECLARE_BITMAP(abandoned, SFTL_MAX_BLOCKS);
	/* Open blocks whose last programmed page did not read back at load.
	 * torn_after holds the sequence before each such page; its four
	 * sequences may be missing from the journal.
	 */
	DECLARE_BITMAP(torn, SFTL_MAX_BLOCKS);
	u64 torn_after[SFTL_MISSING_MAX];
	u32 nr_torn;
	u32 failures;
	bool evacuate;
	u8 *stage, *move;	/* the page being appended, a page being moved */
	u8 stage_oob[APPLE_PPN_OOB_SIZE], move_oob[APPLE_PPN_OOB_SIZE];
	struct mutex lock; /* serializes reads and the shared page buffer */
	bool failed;
	u32 nr_equal;	/* journal records that repeated the previous sequence */
	/* One-site saves (checkpoint_ops->prepare_save). Since the selected
	 * checkpoint: blocks the writer opened, blocks it erased and verified.
	 */
	DECLARE_BITMAP(written, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(erased, SFTL_MAX_BLOCKS);
	/* Sites of a newer, incomplete generation (torn_context_loses), and
	 * the sequences its records took.
	 */
	DECLARE_BITMAP(torn_sites, SFTL_MAX_BLOCKS);
	u64 torn_first, torn_last;
	/* Retired blocks whose records this session could not account for. */
	DECLARE_BITMAP(unverified, SFTL_MAX_BLOCKS);
	/* Blocks whose first page the package reports retired (45): the scan
	 * passes over them and the writer never erases or programs them.
	 */
	DECLARE_BITMAP(package_retired, SFTL_MAX_BLOCKS);
	/* Blocks with a page the package wants rewritten (42); the writer
	 * moves their live pages out (sftl_refresh_move()).
	 */
	DECLARE_BITMAP(refresh_due, SFTL_MAX_BLOCKS);
	/* Erased and verified by this writer, not programmed since: where the
	 * provider reads clean by status, only these take a first program.
	 */
	DECLARE_BITMAP(wiped, SFTL_MAX_BLOCKS);
	u32 refresh_moved;
	u32 site;	/* a verified blank site held for the next save, or U32_MAX */
	/* A second blank site the next save names and leaves unused, as 13G36
	 * reserves two (sftl_hold_spare), or U32_MAX.
	 */
	u32 site_spare;
	/* The selected base's other name when it names two, or U32_MAX. */
	u32 base_spare;
	u32 saves, reclaimed;
	int refused_err;	/* why the last save was refused before a program, or 0 */
	/* Compaction (sftl_collect): the victim being moved, and totals. */
	DECLARE_BITMAP(gc, SFTL_MAX_BLOCKS);
	bool collecting;
	u32 gc_victims, gc_moved;
	/* The physical page now in page and oob (address / lpp), or U32_MAX.
	 * Cleared by every provider call that changes or reuses them.
	 */
	u32 cached_page;
	u32 media_reads;	/* pages this instance read from the provider */
	/*
	 * What the media holds, as far as this writer has proven it, for the
	 * targeted reload of sftl_reload(): each block's head as the load's
	 * scan classifies it, the OOB of its last page, and how many pages
	 * from position zero may be programmed (every later one is blank).
	 * A full load seeds it; only this writer's verified programs and
	 * erases change it. Anything uncertain clears known, and every later
	 * reload is a full one again.
	 */
	bool known;
	u8 *known_heads;	/* SFTL_META bytes a block */
	u8 *known_tails;	/* osize bytes a block */
	u16 *known_filled;	/* SFTL_FILL_UNKNOWN: read the media */
	DECLARE_BITMAP(known_blank_head, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(known_tail, SFTL_MAX_BLOCKS);
	/* A targeted reload's source: the live writer whose knowledge it uses. */
	const struct apple_sftl *warm;
	/* Pages read ahead in one read_pages command (sftl_prefetch()). A
	 * targeted reload borrows its writer's.
	 */
	struct sftl_prefetch *prefetch;
	bool prefetch_borrowed;
};

#define SFTL_FILL_UNKNOWN U16_MAX

/*
 * Read-ahead for loops over many pages, when the provider reads several
 * pages in one command (read_pages: both buses at once, the PPN sequencer
 * and CDMA on the iPhone 5). Only a row read cleanly is kept: every other
 * row is read again by the single-page path when its turn comes, so its
 * outcome is read_page's. A page is taken once; every program and erase
 * drops them all.
 */
#define SFTL_PREFETCH 32U

struct sftl_prefetch {
	struct apple_ppn_read rows[SFTL_PREFETCH];
	u32 physical[SFTL_PREFETCH];	/* address / lpp, or U32_MAX: none */
	u8 oob[SFTL_PREFETCH][APPLE_PPN_OOB_SIZE];
	u8 *data[SFTL_PREFETCH];
	u32 commands, pages;		/* read_pages commands and pages they kept */
};

static u32 sftl_stride(const struct apple_sftl *sftl)
{
	return sftl->geo->lanes * sftl->geo->pages * sftl->lpp;
}

/* The summary Linux writes: always whole pages at the end of the block. */
static u32 sftl_footer_chunks(const struct apple_sftl *sftl)
{
	return sftl->geo->footer_chunks ?: SFTL_FOOTER_CHUNKS;
}

static u32 sftl_provider(const struct apple_sftl *sftl)
{
	return sftl->geo->subblocks * sftl_stride(sftl);
}

/* Count logical map references, independently of writer reservations and
 * saved-generation ownership. A false validity bit conservatively protects
 * every block from allocation.
 */
static void sftl_change_live_refs(struct apple_sftl *sftl, u32 address,
				  u32 length, bool add)
{
	u32 stride = sftl_stride(sftl);

	if (!sftl->live_refs || !sftl->live_refs_valid || address == SFTL_UNMAPPED)
		return;
	while (length) {
		u32 block = address / stride;
		u32 count = min(length, stride - address % stride);
		u32 refs;

		if ((add && check_add_overflow(sftl->live_refs[block], count, &refs)) ||
		    (!add && sftl->live_refs[block] < count)) {
			sftl->live_refs_valid = false;
			return;
		}
		sftl->live_refs[block] = add ? refs : sftl->live_refs[block] - count;
		address += count;
		length -= count;
	}
}

static void sftl_rebuild_live_refs(struct apple_sftl *sftl)
{
	struct rb_node *node;

	if (!sftl->live_refs) {
		sftl->live_refs_valid = false;
		return;
	}
	memset(sftl->live_refs, 0,
	       array_size(sftl->geo->blocks, sizeof(*sftl->live_refs)));
	sftl->live_refs_valid = true;
	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		sftl_change_live_refs(sftl, run->provider, run->end - run->start, true);
		if (!sftl->live_refs_valid)
			return;
	}
}

static bool sftl_block_has_live_mapping(const struct apple_sftl *sftl, u32 block)
{
	return !sftl->live_refs || !sftl->live_refs_valid || sftl->live_refs[block];
}

/* Logical page slots in a block written on the given lanes. */
static u32 sftl_slots(const struct apple_sftl *sftl, u16 lanes)
{
	return hweight16(lanes) * sftl->geo->pages * sftl->lpp;
}

static u64 sftl_sequence(const u8 *meta)
{
	return get_unaligned_le64(meta) >> 16;
}

static u64 sftl_stamp(const u8 *meta)
{
	return sftl_sequence(meta) | (u64)meta[1] << 48 | (u64)meta[0] << 56;
}

static unsigned int sftl_kind(const struct sftl_record *record)
{
	return record->stamp >> 56;
}

static unsigned int sftl_flags(const struct sftl_record *record)
{
	return (record->stamp >> 48) & 0xff;
}

static bool sftl_erased(const void *data, size_t size)
{
	return !memchr_inv(data, 0xff, size);
}

/* The provider can neither program nor erase: nothing on the disk changes. */
static bool sftl_read_only(const struct apple_sftl *sftl)
{
	return !sftl->ppn->ops->program_page && !sftl->ppn->ops->erase_block;
}

static int sftl_read_page(struct apple_sftl *sftl, unsigned int bus,
			  unsigned int cau, unsigned int block,
			  unsigned int page, bool context, u8 *data, u8 *oob)
{
	u8 status;
	int ret;

	sftl->cached_page = U32_MAX;
	sftl->media_reads++;
	ret = sftl->ppn->ops->read_page(sftl->ppn->priv, bus, cau, block,
					 page, context, data, oob, &status);
	if (ret)
		return ret;
	/* The data of a page the package wants rewritten (42) is good. A
	 * read-only disk leaves it to iOS; a writer moves the live pages of
	 * its block (sftl_refresh_move()).
	 */
	if (status == 0x42 && !context && block < SFTL_MAX_BLOCKS &&
	    !sftl_read_only(sftl) && !test_and_set_bit(block, sftl->refresh_due))
		dev_info_ratelimited(sftl->ppn->dev,
				     "bus %u CAU %u block %u page %u: page wants a refresh\n",
				     bus, cau, block, page);
	if (status != 0x40 && status != 0x42 && status != 0x49) {
		dev_warn_ratelimited(sftl->ppn->dev,
				     "bus %u CAU %u block %u page %u%s: page status %#04x\n",
				     bus, cau, block, page, context ? " (SLC)" : "", status);
		/*
		 * A page the package retired (45) holds nothing to read. The
		 * block scan passes over a block whose first page says so
		 * (Project Cascadia's reader reads past it too) and the writer
		 * never erases or programs it; anything that needs data there
		 * still fails.
		 */
		if (status == 0x45)
			return -ENXIO;
		return -EIO;
	}
	if (status == 0x49 && (!sftl_erased(data, sftl->psize) ||
			       !sftl_erased(oob, sftl->osize)))
		return -EBADMSG;
	return 0;
}

static int sftl_translate(struct apple_sftl *sftl, u32 address,
			  unsigned int *bus, unsigned int *cau,
			  unsigned int *block, unsigned int *page,
			  unsigned int *chunk)
{
	u32 offset;
	unsigned int lane, wanted, count;
	u16 bitmap;

	if (address >= sftl_provider(sftl))
		return -ERANGE;
	*chunk = address % sftl->lpp;
	*block = address / sftl_stride(sftl);
	offset = (address % sftl_stride(sftl)) / sftl->lpp;
	bitmap = sftl->lanes[*block];
	count = hweight16(bitmap);
	if (!count || offset / count >= sftl->geo->pages)
		return -ERANGE;
	*page = offset / count;
	wanted = offset % count;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		if (!(bitmap & BIT(lane)))
			continue;
		if (!wanted--)
			break;
	}
	*bus = lane & 1;
	*cau = lane >> 1;
	return 0;
}

static void sftl_prefetch_drop(struct apple_sftl *sftl)
{
	unsigned int i;

	if (!sftl->prefetch)
		return;
	for (i = 0; i < SFTL_PREFETCH; i++)
		sftl->prefetch->physical[i] = U32_MAX;
}

static bool sftl_take_prefetched(struct apple_sftl *sftl, u32 physical)
{
	struct sftl_prefetch *p = sftl->prefetch;
	unsigned int i;

	if (!p)
		return false;
	for (i = 0; i < SFTL_PREFETCH; i++) {
		if (p->physical[i] != physical)
			continue;
		p->physical[i] = U32_MAX;
		memcpy(sftl->page, p->data[i], sftl->psize);
		memcpy(sftl->oob, p->oob[i], sftl->osize);
		return true;
	}
	return false;
}

static void sftl_prefetch_free(struct sftl_prefetch *p)
{
	unsigned int i;

	if (!p)
		return;
	for (i = 0; i < SFTL_PREFETCH; i++)
		kfree(p->data[i]);
	kfree(p);
}

static int sftl_translate(struct apple_sftl *sftl, u32 address,
			  unsigned int *bus, unsigned int *cau,
			  unsigned int *block, unsigned int *page,
			  unsigned int *chunk);
static bool sftl_known_blank(const struct apple_sftl *sftl, u32 address);

/*
 * Read the physical pages of up to SFTL_PREFETCH addresses in one read_pages
 * command, bus 0's rows first. Pages known blank, already prefetched or not
 * translatable are left to the single-page path; so is everything when the
 * provider has no read_pages, a buffer cannot be had, or the command fails.
 */
static void sftl_prefetch(struct apple_sftl *sftl, const u32 *addresses, unsigned int n)
{
	struct sftl_prefetch *p = sftl->prefetch;
	unsigned int i, j, k, rows = 0, bus;
	u32 slot[SFTL_PREFETCH];

	if (!sftl->ppn->ops->read_pages || n < 2)
		return;
	if (!p) {
		/* A targeted reload whose writer has none reads page by page. */
		if (sftl->prefetch_borrowed)
			return;
		p = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p)
			return;
		for (i = 0; i < SFTL_PREFETCH; i++) {
			p->data[i] = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
			p->physical[i] = U32_MAX;
			if (!p->data[i]) {
				sftl_prefetch_free(p);
				return;
			}
		}
		sftl->prefetch = p;
	}
	sftl_prefetch_drop(sftl);
	for (bus = 0; bus < 2; bus++) {
		for (i = 0; i < n && rows < SFTL_PREFETCH; i++) {
			unsigned int b, cau, block, page, chunk;
			u32 physical = addresses[i] / sftl->lpp;

			if (sftl_translate(sftl, addresses[i], &b, &cau, &block, &page, &chunk) ||
			    b != bus || sftl_known_blank(sftl, addresses[i]) ||
			    physical == sftl->cached_page)
				continue;
			for (j = 0; j < rows; j++)
				if (slot[j] == physical)
					break;
			if (j < rows)
				continue;
			slot[rows] = physical;
			p->rows[rows] = (struct apple_ppn_read) {
				.bus = b, .cau = cau, .block = block, .page = page,
				.data = p->data[rows], .oob = p->oob[rows],
			};
			rows++;
		}
	}
	if (rows < 2)
		return;
	sftl->media_reads += rows;
	p->commands++;
	if (sftl->ppn->ops->read_pages(sftl->ppn->priv, p->rows, rows))
		return;
	for (k = 0; k < rows; k++) {
		const struct apple_ppn_read *r = &p->rows[k];

		/* What sftl_read_page() takes without a second look. */
		if (r->ret || (r->status != 0x40 && r->status != 0x49) ||
		    (r->status == 0x49 && (!sftl_erased(r->data, sftl->psize) ||
					   !sftl_erased(r->oob, sftl->osize))))
			continue;
		p->physical[k] = slot[k];
		p->pages++;
	}
}

/* Prefetch positions [first, first + count) of a block, in page units. */
static void sftl_prefetch_block(struct apple_sftl *sftl, u32 block, u32 first, u32 count)
{
	u32 addresses[SFTL_PREFETCH], i;

	count = min(count, SFTL_PREFETCH);
	for (i = 0; i < count; i++)
		addresses[i] = block * sftl_stride(sftl) + (first + i) * sftl->lpp;
	sftl_prefetch(sftl, addresses, count);
}

/* A position this writer has proven blank; only a targeted reload asks. */
static bool sftl_known_blank(const struct apple_sftl *sftl, u32 address)
{
	const struct apple_sftl *warm = sftl->warm;
	u32 stride = sftl_stride(sftl), block = address / stride;
	u16 filled;

	if (!warm || !warm->known)
		return false;
	filled = warm->known_filled[block];
	return filled != SFTL_FILL_UNKNOWN && (address % stride) / sftl->lpp >= filled;
}

static int sftl_read_address(struct apple_sftl *sftl, u32 address,
			     unsigned int *chunk)
{
	unsigned int bus, cau, block, page;
	u32 physical = address / sftl->lpp;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, chunk);
	if (ret)
		return ret;
	if (sftl_known_blank(sftl, address)) {
		memset(sftl->page, 0xff, sftl->psize);
		memset(sftl->oob, 0xff, sftl->osize);
		sftl->cached_page = physical;
		return 0;
	}
	if (sftl_take_prefetched(sftl, physical)) {
		sftl->cached_page = physical;
		return 0;
	}
	ret = sftl_read_page(sftl, bus, cau, block, page, false,
			     sftl->page, sftl->oob);
	if (!ret)
		sftl->cached_page = physical;
	return ret;
}

/*
 * Readers that take the chunks of one physical page one after another (the
 * block layer, the context decode, a snapshot) read the page once. Checks
 * that read a page again to see what the media holds now never use this;
 * every program, erase and provider read clears the cache.
 * read_cache_hits/read_cache_misses count the pages it served and read.
 */
static ulong read_cache_hits, read_cache_misses;
module_param(read_cache_hits, ulong, 0444);
module_param(read_cache_misses, ulong, 0444);

static int sftl_read_cached(struct apple_sftl *sftl, u32 address, unsigned int *chunk)
{
	if (address / sftl->lpp == sftl->cached_page && address < sftl_provider(sftl)) {
		*chunk = address % sftl->lpp;
		read_cache_hits++;
		return 0;
	}
	read_cache_misses++;
	return sftl_read_address(sftl, address, chunk);
}

/* Hooks of the known media (see struct apple_sftl). Caller holds the lock. */
static u32 sftl_block_positions(const struct apple_sftl *sftl, u32 block)
{
	return hweight16(sftl->lanes[block]) * sftl->geo->pages;
}

static void sftl_known_programmed(struct apple_sftl *sftl, u32 address, const u8 *oob,
				  bool ok)
{
	u32 stride = sftl_stride(sftl), block = address / stride;
	u32 position = (address % stride) / sftl->lpp;
	u16 filled;

	if (!sftl->known)
		return;
	/* A failed program can leave any state. Without its head nothing is known. */
	if (!ok && !position) {
		sftl->known = false;
		return;
	}
	if (!ok) {
		sftl->known_filled[block] = SFTL_FILL_UNKNOWN;
		__clear_bit(block, sftl->known_tail);
		return;
	}
	if (!position) {
		memcpy(sftl->known_heads + block * SFTL_META, oob, SFTL_META);
		__clear_bit(block, sftl->known_blank_head);
	}
	if (position == sftl_block_positions(sftl, block) - 1) {
		memcpy(sftl->known_tails + block * sftl->osize, oob, sftl->osize);
		__set_bit(block, sftl->known_tail);
	}
	filled = sftl->known_filled[block];
	sftl->known_filled[block] = filled == position ? position + 1 : SFTL_FILL_UNKNOWN;
}

/* Every page of the block reads blank (a verified erase or a full scan). */
static void sftl_known_blank_block(struct apple_sftl *sftl, u32 block)
{
	if (!sftl->known)
		return;
	memset(sftl->known_heads + block * SFTL_META, 0xff, SFTL_META);
	__set_bit(block, sftl->known_blank_head);
	memset(sftl->known_tails + block * sftl->osize, 0xff, sftl->osize);
	__set_bit(block, sftl->known_tail);
	sftl->known_filled[block] = 0;
}

static struct sftl_run *sftl_find(struct apple_sftl *sftl, u32 logical)
{
	struct rb_node *node = sftl->runs.rb_node;

	while (node) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		if (logical < run->start)
			node = node->rb_left;
		else if (logical >= run->end)
			node = node->rb_right;
		else
			return run;
	}
	return NULL;
}

static void sftl_insert(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node **link = &sftl->runs.rb_node, *parent = NULL;

	while (*link) {
		struct sftl_run *entry = rb_entry(*link, struct sftl_run, node);

		parent = *link;
		link = run->start < entry->start ? &parent->rb_left :
						  &parent->rb_right;
	}
	rb_link_node(&run->node, parent, link);
	rb_insert_color(&run->node, &sftl->runs);
	sftl->nr_runs++;
}

static int sftl_add_run(struct apple_sftl *sftl, u32 start, u32 end, u32 provider)
{
	struct sftl_run *run;

	if (start >= end || end > sftl->geo->lpages ||
	    (provider != SFTL_UNMAPPED &&
	     (provider >= sftl_provider(sftl) || end - start > sftl_provider(sftl) - provider)))
		return -EBADMSG;
	run = kmalloc(sizeof(*run), GFP_KERNEL);
	if (!run)
		return -ENOMEM;
	run->start = start;
	run->end = end;
	run->provider = provider;
	sftl_insert(sftl, run);
	return 0;
}

static int sftl_split(struct apple_sftl *sftl, u32 point)
{
	struct sftl_run *left = sftl_find(sftl, point), *right;

	if (!left)
		return -EBADMSG;
	if (left->start == point)
		return 0;
	right = kmalloc(sizeof(*right), GFP_KERNEL);
	if (!right)
		return -ENOMEM;
	right->start = point;
	right->end = left->end;
	right->provider = left->provider == SFTL_UNMAPPED ? SFTL_UNMAPPED :
			  left->provider + point - left->start;
	left->end = point;
	sftl_insert(sftl, right);
	return 0;
}

static bool sftl_contiguous(struct sftl_run *left, struct sftl_run *right)
{
	return left->end == right->start &&
		((left->provider == SFTL_UNMAPPED && right->provider == SFTL_UNMAPPED) ||
		 (left->provider != SFTL_UNMAPPED && right->provider != SFTL_UNMAPPED &&
		  left->provider + left->end - left->start == right->provider));
}

static void sftl_merge(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node *node = rb_prev(&run->node);
	struct sftl_run *neighbor;

	if (node) {
		neighbor = rb_entry(node, struct sftl_run, node);
		if (sftl_contiguous(neighbor, run)) {
			neighbor->end = run->end;
			rb_erase(&run->node, &sftl->runs);
			kfree(run);
			sftl->nr_runs--;
			run = neighbor;
		}
	}
	node = rb_next(&run->node);
	if (!node)
		return;
	neighbor = rb_entry(node, struct sftl_run, node);
	if (sftl_contiguous(run, neighbor)) {
		run->end = neighbor->end;
		rb_erase(node, &sftl->runs);
		kfree(neighbor);
		sftl->nr_runs--;
	}
}

static int sftl_replace(struct apple_sftl *sftl, u32 start, u32 length, u32 address)
{
	struct sftl_run *run, *new, *retired = NULL;
	struct rb_node *node, *next;
	u32 end;
	int ret;

	if (!length || start >= sftl->geo->lpages || length > sftl->geo->lpages - start ||
	    (address != SFTL_UNMAPPED &&
	     (address >= sftl_provider(sftl) || length > sftl_provider(sftl) - address)))
		return -EBADMSG;
	end = start + length;
	ret = sftl_split(sftl, start);
	if (ret)
		return ret;
	if (end < sftl->geo->lpages) {
		ret = sftl_split(sftl, end);
		if (ret)
			return ret;
	}
	new = kmalloc(sizeof(*new), GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	run = sftl_find(sftl, start);
	for (node = &run->node; node; node = next) {
		run = rb_entry(node, struct sftl_run, node);
		if (run->start >= end)
			break;
		next = rb_next(node);
		rb_erase(node, &sftl->runs);
		run->retired_next = retired;
		retired = run;
		sftl->nr_runs--;
	}
	new->start = start;
	new->end = end;
	new->provider = address;
	sftl_insert(sftl, new);
	sftl_merge(sftl, new);
	/* The replacement is now committed in memory. Credit its destination,
	 * then release the detached references so a block never appears free
	 * before the new map exists.
	 */
	sftl_change_live_refs(sftl, address, length, true);
	while (retired) {
		run = retired;
		retired = run->retired_next;
		sftl_change_live_refs(sftl, run->provider, run->end - run->start, false);
		kfree(run);
	}
	return 0;
}

static int sftl_apply_trim(struct apple_sftl *sftl, const u8 *payload)
{
	u32 count, offset;
	int ret;

	count = get_unaligned_le32(payload);
	if (count > (SFTL_CHUNK - 4) / 8)
		return -EBADMSG;
	/* Validate every extent before changing the live map. */
	for (offset = 0; offset < count; offset++) {
		u32 start = get_unaligned_le32(payload + 4 + offset * 8);
		u32 length = get_unaligned_le32(payload + 8 + offset * 8);

		if (length && (start >= sftl->geo->lpages ||
			       length > sftl->geo->lpages - start))
			return -EBADMSG;
	}
	for (offset = 0; offset < count; offset++) {
		u32 start = get_unaligned_le32(payload + 4 + offset * 8);
		u32 length = get_unaligned_le32(payload + 8 + offset * 8);

		if (!length)
			continue;
		ret = sftl_replace(sftl, start, length, SFTL_UNMAPPED);
		if (ret)
			return ret;
	}
	return 0;
}

static int sftl_record_add(struct sftl_records *records, u64 stamp,
			   u32 key, u32 address)
{
	struct sftl_record *new;
	u32 capacity;

	if (records->count == SFTL_MAX_PROVIDER)
		return -E2BIG;
	if (records->count == records->capacity) {
		capacity = min_t(u32, max(records->capacity * 2, 256U), SFTL_MAX_PROVIDER);
		new = kvrealloc(records->items, array_size(capacity, sizeof(*new)),
				GFP_KERNEL);
		if (!new)
			return -ENOMEM;
		records->items = new;
		records->capacity = capacity;
	}
	records->items[records->count++] = (struct sftl_record) {
		.stamp = stamp, .key = key, .address = address,
	};
	return 0;
}

static int sftl_record_compare(const void *a, const void *b)
{
	u64 left = ((const struct sftl_record *)a)->stamp & SFTL_SEQUENCE;
	u64 right = ((const struct sftl_record *)b)->stamp & SFTL_SEQUENCE;

	return left < right ? -1 : left > right;
}

#define SFTL_VFL_COPIES 4
#define SFTL_VFL_HEADER 0xff

struct sftl_vfl_slot {
	u32 age;
	u8 tag, copies;
};

struct sftl_vfl_scan {
	struct sftl_vfl_slot slots[2][SFTL_MAX_VFL_PAGES];
	u8 sample[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
	u8 reference_data[APPLE_PPN_PAGE_SIZE];
};

static int sftl_vfl_members(struct apple_sftl *sftl)
{
	struct apple_sftl_vfl_member *members = sftl->vfl_source.members;
	unsigned int lane = 0, i, j, seed;
	u16 block = 0;
	u8 status;
	int ret;

	/* An interrupted erase can remove the usual lane-zero seed. Search only
	 * page zero in the measured bootstrap blocks for a surviving member list.
	 * Where both VFL banks are bootstrap blocks, the older one may be erased.
	 */
	for (seed = 0; seed < sftl->geo->nr_bootstrap; seed++) {
		block = sftl->geo->bootstrap[seed];
		for (lane = 0; lane < sftl->geo->lanes; lane++) {
			sftl->cached_page = U32_MAX;
			sftl->media_reads++;
			ret = sftl->ppn->ops->read_page(sftl->ppn->priv, lane & 1, lane >> 1,
							block, 0, true, sftl->page,
							sftl->oob, &status);
			if (ret) {
				dev_warn(sftl->ppn->dev, "VFL bootstrap block %u lane %u: read failed (%d)\n",
					 block, lane, ret);
				return ret;
			}
			/* Some nonmembers report 45 at the bootstrap coordinate. Once
			 * discovered, every actual member is reread with strict status.
			 */
			if (status == 0x45)
				continue;
			/* Refreshed by iOS: the writer never rewrites the VFL. */
			if (status == 0x42)
				status = 0x40;
			if (status != 0x40 && status != 0x49) {
				dev_warn(sftl->ppn->dev, "VFL bootstrap block %u lane %u: page status %#04x\n",
					 block, lane, status);
				return -EIO;
			}
			if (status == 0x40 && get_unaligned_le32(sftl->oob) == 0x00ffff20)
				break;
			if (!sftl_erased(sftl->page, sftl->psize) ||
			    !sftl_erased(sftl->oob, sftl->osize))
				return -EBADMSG;
		}
		if (lane < sftl->geo->lanes)
			break;
	}
	if (seed == sftl->geo->nr_bootstrap)
		return -EBADMSG;
	for (i = 0; i < 8; i++) {
		const u8 *row = sftl->page + 0x100 + 4 * i;

		members[i].block = get_unaligned_le16(row);
		members[i].lane = row[2];
		if (members[i].block < sftl->geo->vfl_first ||
		    members[i].block >= sftl->geo->blocks ||
		    members[i].lane >= sftl->geo->lanes || row[3]) {
			dev_dbg(sftl->ppn->dev,
				"VFL member %u: block %u lane %u (%02x), profile expects blocks %u..%u\n",
				i, members[i].block, members[i].lane, row[3],
				sftl->geo->vfl_first, sftl->geo->blocks - 1);
			return -EBADMSG;
		}
		for (j = 0; j < i; j++)
			if (members[j].block == members[i].block && members[j].lane == members[i].lane)
				return -EBADMSG;
		__set_bit(members[i].block, sftl->vfl_reserved);
	}
	if (lane || seed) {
		for (i = 0; i < 8; i++)
			if (members[i].lane == lane && members[i].block == block)
				return 0;
		return -EBADMSG;
	}
	return 0;
}

static int sftl_vfl_read(struct apple_sftl *sftl, unsigned int group, unsigned int copy,
			 unsigned int page)
{
	const struct apple_sftl_vfl_member *member = &sftl->vfl_source.members[group * 4 + copy];

	return sftl_read_page(sftl, member->lane & 1, member->lane >> 1, member->block,
			      page, true, sftl->page, sftl->oob);
}

static int sftl_vfl_read_slot(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, struct sftl_vfl_slot *slot)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int copy, i;
	int ret;

	for (copy = 0; copy < SFTL_VFL_COPIES; copy++) {
		ret = sftl_vfl_read(sftl, group, copy, page);
		if (ret)
			return ret;
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			continue;
		}
		if (slot->copies) {
			if (memcmp(scan->sample, sftl->page, sftl->psize) ||
			    memcmp(scan->sample + sftl->psize, sftl->oob,
				   sftl->osize))
				return -EBADMSG;
		} else {
			if (sftl->oob[0] != 0x20 || sftl->oob[3])
				return -EBADMSG;
			slot->tag = sftl->oob[1];
			slot->age = get_unaligned_le32(sftl->oob + 4);
			if (slot->age < BIT(31))
				return -EOPNOTSUPP;
			if (slot->tag == SFTL_VFL_HEADER) {
				if (sftl->oob[2] != 0xff)
					return -EBADMSG;
				for (i = 0; i < 8; i++) {
					const u8 *row = sftl->page + 0x100 + 4 * i;
					const struct apple_sftl_vfl_member *m = &source->members[i];

					if (get_unaligned_le16(row) != m->block ||
					    row[2] != m->lane || row[3])
						return -EBADMSG;
				}
			} else if (!page || slot->tag >= sftl->geo->lanes || sftl->oob[2]) {
				return -EBADMSG;
			}
			memcpy(scan->sample, sftl->page, sftl->psize);
			memcpy(scan->sample + sftl->psize, sftl->oob,
			       sftl->osize);
		}
		slot->copies |= BIT(copy);
	}
	return 0;
}

/* Verify the replica set again when a checkpoint or table is consumed.
 * sample then contains the complete first programmed page and its tag.
 */
static int sftl_vfl_reread(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			   unsigned int group, unsigned int page)
{
	const struct sftl_vfl_slot *expected = &scan->slots[group][page];
	struct sftl_vfl_slot actual = {};
	int ret = sftl_vfl_read_slot(sftl, scan, group, page, &actual);

	if (ret)
		return ret;
	if (!actual.copies || actual.copies != expected->copies ||
	    actual.age != expected->age || actual.tag != expected->tag)
		return -EBADMSG;
	return 0;
}

static int sftl_vfl_index(struct apple_sftl *sftl, struct sftl_vfl_scan *scan)
{
	struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int group, page;
	bool have_checkpoint = false;
	int ret;

	for (group = 0; group < 2; group++) {
		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			struct sftl_vfl_slot *slot = &scan->slots[group][page];

			ret = sftl_vfl_read_slot(sftl, scan, group, page, slot);
			if (ret)
				return ret;
			if (!slot->copies)
				continue;
			if (!scan->slots[group][0].copies ||
			    (u64)slot->age + page != scan->slots[group][0].age)
				return -EBADMSG;
			if (group && slot->age <= scan->slots[0][0].age) {
				u32 other = scan->slots[0][0].age - slot->age;

				if (other < sftl->geo->vfl_pages && scan->slots[0][other].copies)
					return -EBADMSG;
			}
			if (slot->copies != 0xf) {
				sftl->vfl_degraded = true;
				continue;
			}
			if (slot->tag == SFTL_VFL_HEADER &&
			    (!have_checkpoint || slot->age < source->age)) {
				have_checkpoint = true;
				source->age = slot->age;
				source->group = group;
				source->page = page;
			}
		}
		/* A blank page 0 means the whole bank is blank: a later page
		 * without page 0 was refused above.
		 */
		if (scan->slots[group][0].copies != 0xf &&
		    (scan->slots[group][0].copies || !sftl->geo->blank_vfl_bank))
			sftl->vfl_degraded = true;
	}
	return have_checkpoint ? 0 : -EBADMSG;
}

static int sftl_vfl_load_refs(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, u16 *refs)
{
	const struct sftl_vfl_slot *header = &scan->slots[group][page];
	unsigned int lane;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	/* The 13G36 loader compares FTLSuBlks (+12) with VFLSuBlks
	 * (+14). An older, smaller FTL is a different address space.
	 *
	 * Units of one package carry different counts: two iPad mini 1 with
	 * the 1056-block SanDisk package have 1046 and 1047 superblocks, and
	 * iOS sized each one's context by its own header (Project Cascadia's
	 * reader takes the count from there, sftl_geo_set_num_sb()). The
	 * disk takes the header's count when both fields agree, it stays
	 * below the VFL blocks and within 16 of the profile's. The writer
	 * keeps to both counts' common part (sftl_block_protected()).
	 */
	{
		u16 ftl = get_unaligned_le16(scan->sample + 12);

		if (ftl != sftl->geo->subblocks &&
		    ftl == get_unaligned_le16(scan->sample + 14) && ftl &&
		    ftl <= sftl->geo->vfl_first && ftl <= SFTL_MAX_SUBBLOCKS &&
		    ftl + 16 >= sftl->geo->subblocks) {
			dev_info(sftl->ppn->dev, "%u superblocks, as the VFL header says (profile %u)\n",
				 ftl, sftl->geo->subblocks);
			sftl->medium.subblocks = ftl;
		}
	}
	if ((get_unaligned_le16(scan->sample + 10) != 16 &&
	     !(sftl->geo->vfl_words_unset &&
	       get_unaligned_le32(scan->sample + 4) == U32_MAX &&
	       get_unaligned_le32(scan->sample + 8) == U32_MAX)) ||
	    get_unaligned_le16(scan->sample + 12) != sftl->geo->subblocks ||
	    get_unaligned_le16(scan->sample + 14) != sftl->geo->subblocks) {
		dev_dbg(sftl->ppn->dev,
			"VFL header +10 %u, FTL superblocks %u, VFL superblocks %u; profile expects 16, %u\n",
			get_unaligned_le16(scan->sample + 10),
			get_unaligned_le16(scan->sample + 12),
			get_unaligned_le16(scan->sample + 14), sftl->geo->subblocks);
		return -EOPNOTSUPP;
	}
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		const struct sftl_vfl_slot *table;
		u16 ref = get_unaligned_le16(scan->sample + 0x200 + 32 * lane);
		u16 row = ref & 0x7fff;

		if (row >= sftl->geo->vfl_pages)
			return -EBADMSG;
		table = &scan->slots[ref >> 15][row];
		/* A stale reference can point at the same lane in a later bank cycle. */
		if (table->copies != 0xf || table->tag != lane || table->age <= header->age)
			return -EBADMSG;
		refs[lane] = ref;
	}
	return 0;
}

static int sftl_vfl_same_table(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       u16 ref, unsigned int group, unsigned int page)
{
	unsigned int block, subblocks = sftl->geo->subblocks, blocks = sftl->geo->blocks;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
	if (ret)
		return ret;
	memcpy(scan->reference_data, scan->sample, sftl->psize);
	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	if (memcmp(scan->reference_data, scan->sample, 2 * subblocks) ||
	    memcmp(scan->reference_data + 2 * blocks, scan->sample + 2 * blocks,
		   sftl->psize - 2 * blocks))
		return -EBADMSG;
	/* Two trailing physical indices are outside every supported FTL
	 * address. Older inactive marker flags can differ during rotation.
	 */
	for (block = subblocks; block < blocks; block++) {
		u16 old = get_unaligned_le16(scan->reference_data + 2 * block);
		u16 new = get_unaligned_le16(scan->sample + 2 * block);

		if (old != new && !(old & new & BIT(15)))
			return -EBADMSG;
	}
	return 0;
}

/* During healthy rotation, unpublished table copies reproduce the source
 * payload. An updated table that the selected checkpoint does not name can
 * change ownership: a previous map alone is then insufficient for recovery.
 */
static int sftl_vfl_check_tail(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       const u16 *refs)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	u16 other[SFTL_MAX_LANES];
	unsigned int group, page, lane;
	int ret;

	for (group = 0; group < 2; group++)
		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			const struct sftl_vfl_slot *slot = &scan->slots[group][page];

			if (!slot->copies || slot->age > source->age ||
			    (group == source->group && page == source->page))
				continue;
			if (slot->age == source->age)
				return -EBADMSG;
			sftl->vfl_degraded = true;
			if (slot->tag != SFTL_VFL_HEADER) {
				ret = sftl_vfl_same_table(sftl, scan, refs[slot->tag], group, page);
				if (ret)
					return ret;
				continue;
			}
			ret = sftl_vfl_load_refs(sftl, scan, group, page, other);
			if (ret)
				return ret;
			for (lane = 0; lane < sftl->geo->lanes; lane++) {
				if (other[lane] == refs[lane])
					continue;
				ret = sftl_vfl_same_table(sftl, scan, refs[lane],
							  other[lane] >> 15, other[lane] & 0x7fff);
				if (ret)
					return ret;
			}
		}
	return 0;
}

static int sftl_vfl(struct apple_sftl *sftl)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	struct sftl_vfl_scan *scan;
	u16 refs[SFTL_MAX_LANES];
	unsigned int lane, block;
	int ret;

	ret = sftl_vfl_members(sftl);
	if (ret)
		return ret;
	scan = kvzalloc(sizeof(*scan), GFP_KERNEL);
	if (!scan)
		return -ENOMEM;
	ret = sftl_vfl_index(sftl, scan);
	if (ret)
		goto out;
	ret = sftl_vfl_load_refs(sftl, scan, source->group, source->page, refs);
	if (ret)
		goto out;
	ret = sftl_vfl_check_tail(sftl, scan, refs);
	if (ret)
		goto out;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		u16 ref = refs[lane];

		if (!source->page && (ref >> 15) != source->group)
			sftl->vfl_degraded = true;
		ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
		if (ret)
			goto out;
		for (block = 0; block < sftl->geo->blocks; block++) {
			u16 value = get_unaligned_le16(scan->sample + block * 2);

			if (!(value & BIT(15))) {
				sftl->lanes[block] |= BIT(lane);
				if (value)
					__set_bit(block, sftl->unknown_lane_flags);
			}
		}
	}
out:
	kvfree(scan);
	return ret;
}

int apple_sftl_vfl_source(struct apple_sftl *sftl, struct apple_sftl_vfl_source *out)
{
	int ret = 0;

	if (!sftl || !out)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->vfl_degraded || sftl->context_degraded || sftl->failed)
		ret = -EROFS;
	else
		*out = sftl->vfl_source;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_vfl_source);

/* Qualified SLC operations also exclude writes through raw MTD. The mount's
 * mutex keeps foreground writes, checkpoints and bank rotation serialized.
 */
int apple_sftl_rotate_vfl(struct apple_sftl *sftl, const struct apple_sftl_vfl_ops *ops,
			 void *priv)
{
	struct apple_sftl *cold;
	bool started = false;
	int ret;

	if (!sftl || !ops || !ops->erase || !ops->program || !sftl->geo->writer || sftl->lpp != 4 ||
	    sftl->geo->blank_vfl_bank)
		return -EOPNOTSUPP;
	cold = kvzalloc(sizeof(*cold), GFP_NOIO);
	if (!cold)
		return -ENOMEM;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (sftl->vfl_degraded || sftl->context_degraded) {
		ret = -EROFS;
		goto out;
	}
	ret = apple_sftl_vfl_rotate_checked(sftl->ppn, &sftl->vfl_source, ops, priv, &started);
	if (ret)
		goto out;
	cold->ppn = sftl->ppn;
	cold->profile = sftl->profile;
	cold->medium = sftl->medium;
	cold->geo = &cold->medium;
	cold->lpp = sftl->lpp;
	cold->psize = sftl->psize;
	cold->osize = sftl->osize;
	cold->page = sftl->page;
	cold->cached_page = U32_MAX;
	ret = sftl_vfl(cold);
	if (ret)
		goto out;
	if (cold->vfl_degraded || cold->vfl_source.group == sftl->vfl_source.group ||
	    cold->vfl_source.page != sftl->geo->lanes + 1 ||
	    cold->vfl_source.age >= sftl->vfl_source.age ||
	    memcmp(cold->vfl_source.members, sftl->vfl_source.members, sizeof(sftl->vfl_source.members)) ||
	    memcmp(cold->lanes, sftl->lanes, sizeof(sftl->lanes)) ||
	    memcmp(cold->vfl_reserved, sftl->vfl_reserved, sizeof(sftl->vfl_reserved)) ||
	    memcmp(cold->unknown_lane_flags, sftl->unknown_lane_flags, sizeof(sftl->unknown_lane_flags))) {
		ret = -EBADMSG;
		goto out;
	}
	sftl->vfl_source = cold->vfl_source;
out:
	/* The rotation shared the page buffer and changed the VFL's blocks. */
	sftl->cached_page = U32_MAX;
	sftl_prefetch_drop(sftl);
	sftl->known = false;
	if (ret && started)
		sftl->failed = true;
	mutex_unlock(&sftl->lock);
	kvfree(cold);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_rotate_vfl);


static int sftl_context_names(struct apple_sftl *sftl, const u8 *payload,
			      u16 *pending, u32 *count)
{
	u32 names = get_unaligned_le32(payload), i;

	if (!names || names > SFTL_MAX_CONTEXTS)
		return -EBADMSG;
	for (i = 0; i < names; i++) {
		u32 name = get_unaligned_le32(payload + 4 + i * 4);

		if (!name || name >= sftl->geo->subblocks)
			return -EBADMSG;
		if (test_bit(name, sftl->reserved))
			continue;
		if (*count == SFTL_MAX_CONTEXTS)
			return -E2BIG;
		__set_bit(name, sftl->reserved);
		pending[(*count)++] = name;
	}
	return 0;
}

static void sftl_clear_runs(struct apple_sftl *sftl)
{
	struct rb_node *node;

	while ((node = rb_first(&sftl->runs))) {
		rb_erase(node, &sftl->runs);
		kfree(rb_entry(node, struct sftl_run, node));
	}
	sftl->nr_runs = 0;
	if (sftl->live_refs)
		memset(sftl->live_refs, 0,
		       array_size(sftl->geo->blocks, sizeof(*sftl->live_refs)));
	sftl->live_refs_valid = false;
}

static int sftl_load_ranges(struct apple_sftl *sftl, const u8 *payload, u32 *cursor,
			    bool *short_range)
{
	u32 value = get_unaligned_le32(payload + 4), offset, lpages = sftl->geo->lpages;

	if (value == U32_MAX)
		return *cursor == lpages && get_unaligned_le32(payload) == U32_MAX ?
			0 : -EBADMSG;
	if (value != 0xfffffff0 || get_unaligned_le32(payload) != *cursor ||
	    *cursor == lpages)
		return -EBADMSG;

	for (offset = 8; offset < SFTL_CHUNK; offset += 8) {
		u32 length = get_unaligned_le32(payload + offset + 4);
		int ret;

		value = get_unaligned_le32(payload + offset);
		if (value == U32_MAX)
			break;
		if (!length || length > lpages - *cursor)
			return -EBADMSG;
		if (value == BIT(fls(sftl_provider(sftl) * 2 - 1) - 1) - 1)
			value = SFTL_UNMAPPED;
		ret = sftl_add_run(sftl, *cursor, *cursor + length, value);
		if (ret)
			return ret;
		*cursor += length;
	}
	/* A save interrupted between programs can end only after complete
	 * 511-pair fragments until the whole logical address space is covered.
	 */
	if (offset != SFTL_CHUNK && *cursor < lpages)
		*short_range = true;
	return offset == 8 ? -EBADMSG : 0;
}

/* Native initial allocation takes an erased free block. A blank head alone
 * can also describe an unnamed context spare, a reserved block or a stream.
 * An older saved role can veto a new allocation while that fallback exists.
 */
static int sftl_load_block_roles(struct apple_sftl *sftl, const u8 *meta, const u8 *payload,
				 bool selected)
{
	u32 block = get_unaligned_le16(meta + 8), count = get_unaligned_le16(meta + 10);

	while (count--) {
		u8 role = payload[0];
		u16 live = get_unaligned_le16(payload + 2);

		if (selected) {
			/* 12H321 saves a former context site it has since filled
			 * with data as context (its scan types it from its pages);
			 * live pages then make it data, as for a free role.
			 */
			if (role == SFTL_CONTEXT && live && sftl->geo->stale_context_role)
				role = 0;
			if (role == SFTL_CONTEXT && live)
				return -EBADMSG;
			if ((role == SFTL_CLEAN_FREE || role == SFTL_DIRTY_FREE) && live)
				role = 0;
			sftl->roles[block] = role;
			sftl->block_flags[block] = payload[1];
			sftl->wear[block] = get_unaligned_le16(payload + 6);
		} else if (role != SFTL_CLEAN_FREE || live) {
			__set_bit(block, sftl->fallback_occupied);
		}
		block++;
		payload += 8;
	}
	return 0;
}

/* -ENODATA distinguishes a valid prefix from malformed records or a read error. */
static int sftl_decode_generation(struct apple_sftl *sftl, const struct sftl_records *records,
				  u32 first, u32 end, unsigned long *named, bool *short_map)
{
	u32 cursor = 0, map_records = 0, i, previous_order = 0, stride = sftl_stride(sftl);
	u32 subblocks = sftl->geo->subblocks;
	u64 first_sequence = records->items[first].stamp & SFTL_SEQUENCE;
	bool base_tags = true, at_base = false, native = false, short_range = false;

	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records->items[i];
		u32 index = i - first, subtype = sftl_flags(record), chunk;
		u32 order = subtype == 4 ? 7 : subtype;
		const u8 *meta, *payload;
		int ret;

		if (!first_sequence || (record->stamp & SFTL_SEQUENCE) != first_sequence + index ||
		    order < previous_order || record->address % sftl->lpp != index % sftl->lpp)
			return -EBADMSG;
		previous_order = order;
		ret = sftl_read_cached(sftl, record->address, &chunk);
		if (ret)
			return ret;
		meta = sftl->oob + chunk * SFTL_META;
		payload = sftl->page + chunk * SFTL_CHUNK;
		if (sftl_stamp(meta) != record->stamp)
			return -EBADMSG;
		if (!index) {
			u32 names = get_unaligned_le32(payload), k;

			if (subtype != 1 || !names || names > SFTL_MAX_CONTEXTS)
				return -EBADMSG;
			at_base = !(record->address % stride) &&
				  get_unaligned_le32(payload + 4) == record->address / stride;
			for (k = 0; k < names; k++) {
				u32 block = get_unaligned_le32(payload + 4 + k * 4);

				if (!block || block >= subblocks ||
				    !test_bit(block, sftl->reserved) || test_bit(block, named))
					return -EBADMSG;
				__set_bit(block, named);
			}
		}
		if (!test_bit(record->address / stride, named))
			return -EBADMSG;
		if (index < sftl->lpp && subtype == 1) {
			base_tags &= apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta);
			if (index == sftl->lpp - 1) {
				if (!at_base || !base_tags ||
				    get_unaligned_le32(payload + SFTL_CHUNK - 4) != subblocks)
					return -EBADMSG;
				native = true;
			}
		}
		if (native && !apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta))
			return -EBADMSG;
		if (native && subtype == 3) {
			ret = sftl_load_block_roles(sftl, meta, payload, true);
			if (ret)
				return ret;
		}
		if (subtype == 4) {
			ret = sftl_load_ranges(sftl, payload, &cursor, &short_range);
			if (ret)
				return ret;
			map_records++;
		}
	}

	/* cxtNextBatch pads the measured native map in groups of 64. Coverage
	 * alone can become complete many pages before the final batch does.
	 */
	if (cursor != sftl->geo->lpages || !map_records ||
	    (native && map_records % sftl->geo->map_batch)) {
		dev_dbg(sftl->ppn->dev,
			"context covers %u logical pages in %u records (native %d); profile expects %u in batches of %u\n",
			cursor, map_records, native, sftl->geo->lpages, sftl->geo->map_batch);
		if (short_range)
			return -EBADMSG;
		*short_map = cursor < sftl->geo->lpages;
		/* A partial program or a native aggregate that lost its tail does
		 * not establish the next safe write sequence. Recover for reads.
		 */
		if (native || records->items[end - 1].address % sftl->lpp != sftl->lpp - 1)
			sftl->context_degraded = true;
		return -ENODATA;
	}
	sftl->native_context = native;
	return 0;
}

/* Losing the first lane while retiring an old context also loses its base
 * header. The selected checkpoint can still identify the physical block as
 * reserved. Accept only older native records at their original page offsets,
 * with whole-lane erasure or an erased tail on each surviving lane.
 */
static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta);

static int sftl_check_context_remnant(struct apple_sftl *sftl, u32 block, u64 selected,
				      u64 checkpoint)
{
	u32 streams = hweight16(sftl->lanes[block]), pos, j;
	u16 ended = 0;
	u64 base = 0;
	bool reused, other;

	if (!streams)
		return -EBADMSG;
	for (pos = 0; pos < streams * sftl->geo->pages; pos++) {
		u16 lane = BIT(pos % streams);
		unsigned int chunk;
		int ret;

		if (!(pos % SFTL_PREFETCH))
			sftl_prefetch_block(sftl, block, pos, streams * sftl->geo->pages - pos);
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos * sftl->lpp, &chunk);

		if (ret) {
			if (ret == -EBADMSG)
				return ret;
			/* This site's unread contents cannot establish a writable
			 * medium. The complete checkpoint still serves reads.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			ended |= lane;
			continue;
		}
		if (ended & lane)
			return -EBADMSG;
		/*
		 * A former context site that iOS erased at boot and then filled
		 * with user data is a data block, and the journal replays it.
		 * Only the saved role still says context.
		 */
		if (!pos && sftl->geo->stale_context_role &&
		    (sftl->oob[0] == 1 || sftl->oob[0] == 2))
			return 0;
		if (!pos && (!get_unaligned_le32(sftl->page) ||
		    get_unaligned_le32(sftl->page) > SFTL_MAX_CONTEXTS ||
		    get_unaligned_le32(sftl->page + 4) != block ||
		    get_unaligned_le32(sftl->page + sftl->psize - 4) != sftl->geo->subblocks)) {
			if (!sftl->geo->degrade_remnants)
				return -EBADMSG;
			/* A block that holds journal data newer than the checkpoint
			 * was erased and reused after it: the role table is older
			 * than the journal, and replay already owns the block. Any
			 * other page that is not older than the selected generation,
			 * a newer context above all, could hold a save this loader
			 * cannot see.
			 */
			reused = other = false;
			for (j = 0; j < sftl->lpp; j++) {
				const u8 *meta = sftl->oob + SFTL_META * j;
				u64 sequence = sftl_sequence(meta);

				if (sftl_erased(meta, SFTL_META))
					continue;
				if ((meta[0] == 1 || meta[0] == 2) && sequence > checkpoint &&
				    sftl_journal_meta(sftl, meta)) {
					reused = true;
					continue;
				}
				if (sequence >= selected)
					return -EBADMSG;
				other = true;
			}
			if (reused && other)
				return -EBADMSG;
			if (reused)
				return 0;
			/* A 16 GB unit that ran iOS 9.3.5 can keep a context block
			 * of an earlier format, that the selected checkpoint does
			 * not use. Reads need nothing from it, but nothing proves
			 * that it is safe to reuse or erase.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		for (j = 0; j < sftl->lpp; j++) {
			const u8 *meta = sftl->oob + SFTL_META * j;
			u32 offset = sftl->lpp * pos + j;
			u64 sequence = sftl_sequence(meta);

			if (!apple_sftl_native_context_tag_lpp(sftl->geo->subblocks, sftl->lpp, offset, meta) ||
			    sequence <= offset ||
			    sequence >= selected || (base && sequence - offset != base))
				return -EBADMSG;
			base = sequence - offset;
		}
	}
	if (base)
		sftl->context_degraded = true;
	return 0;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks);

static int sftl_context(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	struct sftl_records records = {};
	DECLARE_BITMAP(gapped, SFTL_MAX_SUBBLOCKS) = {};
	DECLARE_BITMAP(named, SFTL_MAX_SUBBLOCKS);
	u16 pending[SFTL_MAX_CONTEXTS];
	u32 count = 0, block, at, i, first = 0, end, chunk, oldest;
	u32 stride = sftl_stride(sftl), subblocks = sftl->geo->subblocks;
	bool degraded, short_map;
	int ret = -EBADMSG;

	for (block = 1; block < subblocks; block++) {
		if (heads[block * SFTL_META] != 0x1f)
			continue;
		if (count == SFTL_MAX_CONTEXTS)
			goto out;
		pending[count++] = block;
		__set_bit(block, sftl->reserved);
	}
	for (at = 0; at < count; at++) {
		u16 blank_lanes = 0, populated = 0;
		u32 position, pages, lanes, filled = 0;
		bool gap = false;

		block = pending[at];
		/* iOS 9 on 8 KiB media names the previous context block after a
		 * checkpoint, and can already have erased it and written newer user
		 * data there. That block holds no context; the journal replays it.
		 * It stays reserved so the name check below still holds.
		 */
		if (sftl->geo->reused_names &&
		    (heads[block * SFTL_META] == 1 || heads[block * SFTL_META] == 2))
			continue;
		lanes = hweight16(sftl->lanes[block]);
		pages = lanes * sftl->geo->pages;
		if (!pages) {
			ret = -EBADMSG;
			goto out;
		}
		for (position = 0; position < pages; position++) {
			u16 lane = BIT(position % lanes);
			bool empty = false;

			if (!(position % SFTL_PREFETCH))
				sftl_prefetch_block(sftl, block, position, pages - position);
			ret = sftl_read_address(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret)
				goto out;
			if (sftl_erased(sftl->oob, sftl->osize)) {
				ret = sftl_erased(sftl->page, sftl->psize) ? 0 : -EBADMSG;
				if (ret)
					goto out;
				gap = true;
				blank_lanes |= lane;
				continue;
			}
			if (blank_lanes & lane) {
				ret = -EBADMSG;
				goto out;
			}
			populated |= lane;
			filled = position + 1;
			if (gap)
				__set_bit(block, gapped);
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				const u8 *meta = sftl->oob + chunk * SFTL_META;
				const u8 *payload = sftl->page + chunk * SFTL_CHUNK;

				if (sftl_erased(meta, SFTL_META)) {
					if (!sftl_erased(payload, SFTL_CHUNK)) {
						ret = -EBADMSG;
						goto out;
					}
					empty = true;
					continue;
				}
				if (empty || meta[0] != 0x1f || !meta[1] || meta[1] > 6) {
					ret = -EBADMSG;
					goto out;
				}
				if (meta[1] == 1 && !chunk) {
					ret = sftl_context_names(sftl, payload, pending, &count);
					if (ret)
						goto out;
				}
				ret = sftl_record_add(&records, sftl_stamp(meta), 0,
						      block * stride + position * sftl->lpp + chunk);
				if (ret)
					goto out;
			}
		}
		if (test_bit(block, gapped) && hweight16(populated) == lanes) {
			ret = -EBADMSG;
			goto out;
		}
		/* Read in full: no programmed page follows the first blank one. */
		if (sftl->known_filled && !test_bit(block, gapped))
			sftl->known_filled[block] = filled;
	}
	ret = -EBADMSG;
	if (!records.count)
		goto out;
	sort(records.items, records.count, sizeof(*records.items), sftl_record_compare, NULL);
	/* An interrupted lane-by-lane retirement can leave older fragments
	 * without their base. They cannot provide a recovery root.
	 */
	for (oldest = 0; oldest < records.count; oldest++) {
		const struct sftl_record *r = &records.items[oldest];

		if (sftl_flags(r) == 1 && !(r->address % sftl->lpp))
			break;
		if (!test_bit(r->address / stride, gapped))
			goto out;
	}
	if (oldest == records.count)
		goto out;
	for (i = 1; i < records.count; i++)
		if (!sftl_record_compare(&records.items[i - 1], &records.items[i]))
			goto out;
	for (end = records.count; end > oldest; end = first) {
		first = end - 1;
		while (first > oldest && (sftl_flags(&records.items[first]) != 1 ||
				 records.items[first].address % sftl->lpp))
			first--;
		memset(named, 0, sizeof(named));
		degraded = sftl->context_degraded;
		short_map = false;
		ret = sftl_decode_generation(sftl, &records, first, end, named, &short_map);
		if (!ret)
			break;
		if (ret != -ENODATA)
			goto out;
		sftl_clear_runs(sftl);
		/* Only the newest save, cut before its map was whole: 12H321
		 * loads the previous one and erases this one's site at boot.
		 */
		if (sftl->geo->torn_context_loses && end == records.count && short_map) {
			sftl->context_degraded = degraded;
			sftl->torn_first = records.items[first].stamp & SFTL_SEQUENCE;
			sftl->torn_last = records.items[end - 1].stamp & SFTL_SEQUENCE;
			for (i = first; i < end; i++)
				__set_bit(records.items[i].address / stride, sftl->torn_sites);
		}
	}
	if (end == oldest) {
		ret = -EBADMSG;
		goto out;
	}
	/*
	 * A cut save's site that the selected base also names, but where that
	 * base has no page (the second site 13G36 named and left unused, which
	 * the cut save had taken), is still the cut site: it is erased too.
	 */
	for (i = first; i < end; i++)
		__clear_bit(records.items[i].address / stride, sftl->torn_sites);
	if (bitmap_weight(named, SFTL_MAX_SUBBLOCKS) == 2)
		for_each_set_bit(block, named, SFTL_MAX_SUBBLOCKS)
			if (block != records.items[first].address / stride)
				sftl->base_spare = block;
	sftl_mark_mapped(sftl, sftl->checkpoint_used);
	/* A native base names this save's capacity, not the previous
	 * generation. The old base may have disappeared with its first lane.
	 */
	if (sftl->native_context) {
		u32 checked = 0;
		u64 selected = records.items[first].stamp & SFTL_SEQUENCE;

		for (block = 0; block < subblocks; block++) {
			if (sftl->roles[block] != SFTL_CONTEXT)
				continue;
			if (test_bit(block, sftl->checkpoint_used) || test_bit(block, sftl->vfl_reserved)) {
				ret = -EBADMSG;
				goto out;
			}
			if (test_bit(block, sftl->unknown_lane_flags))
				sftl->context_degraded = true;
			if (test_bit(block, sftl->reserved) && !test_bit(block, gapped))
				continue;
			__set_bit(block, sftl->reserved);
			/* Bound additional full-block checks on unfamiliar media. */
			if (++checked > SFTL_MAX_CONTEXTS) {
				sftl->context_degraded = true;
				continue;
			}
			ret = sftl_check_context_remnant(sftl, block, selected,
							 records.items[end - 1].stamp & SFTL_SEQUENCE);
			if (ret)
				goto out;
		}
	}
	for (i = 0; i < records.count; i++) {
		block = records.items[i].address / stride;
		if (test_bit(block, gapped)) {
			if (i >= first || (sftl->native_context ?
			    sftl->roles[block] != SFTL_CONTEXT : !test_bit(block, named))) {
				ret = -EBADMSG;
				goto out;
			}
			sftl->context_degraded = true;
		}
	}
	/* Only the selected generation can establish a data role. Canonical
	 * block tables from an older fallback can still veto initial allocation.
	 */
	for (i = 0; sftl->native_context && !sftl->context_degraded && i < first; i++) {
		const struct sftl_record *r = &records.items[i];
		const u8 *meta;
		u32 start;

		if (sftl_flags(r) != 3)
			continue;
		ret = sftl_read_address(sftl, r->address, &chunk);
		if (ret)
			goto out;
		meta = sftl->oob + chunk * SFTL_META;
		if (sftl_stamp(meta) != r->stamp) {
			ret = -EBADMSG;
			goto out;
		}
		start = get_unaligned_le16(meta + 8);
		if (start < subblocks && !(start % (SFTL_CHUNK / 8)) &&
		    apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp,
						      2 * sftl->lpp + start / (SFTL_CHUNK / 8), meta))
			sftl_load_block_roles(sftl, meta, sftl->page + chunk * SFTL_CHUNK, false);
	}
	/* Retain the selected generation's opaque records for later snapshots. */
	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records.items[i];

		if (sftl_flags(record) == 4)
			continue;
		ret = sftl_record_add(&sftl->context, record->stamp, record->key, record->address);
		if (ret)
			goto out;
	}
	/* Keep every possible fallback out of the erase path. */
	if (!first && end == records.count)
		sftl->checkpoint_start = records.items[0].stamp & SFTL_SEQUENCE;
	sftl->checkpoint_sequence = records.items[end - 1].stamp & SFTL_SEQUENCE;
	sftl->sequence = sftl->checkpoint_sequence;
	if (end < records.count) {
		/* Account for observed context sequences in normal journal order.
		 * Only their own IDs may bridge a gap between two data records.
		 */
		records.count -= end;
		memmove(records.items, records.items + end, records.count * sizeof(*records.items));
		*journal = records;
		records.items = NULL;
	}
	ret = 0;
out:
	kvfree(records.items);
	return ret;
}

static bool sftl_user_epoch_valid(const struct apple_sftl *sftl, const u8 *meta, u64 sequence)
{
	u32 user_epoch = get_unaligned_le32(meta + 12);

	/* Relocation restamps the weave sequence and retains the original user epoch. */
	if (meta[0] == 1 && !meta[1] && get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	/* So does a garbage-collection move on the 32 GB layout (sftl_32gb). */
	if (sftl->geo->moved_epochs && meta[0] == 1 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	return user_epoch == sequence >> 16;
}

static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta)
{
	u64 sequence = sftl_sequence(meta);

	if (sftl->geo->type_lba_records) {
		u32 key = get_unaligned_le32(meta + 8);

		return sftl_erased(meta, SFTL_META) ||
			((meta[0] == 1 || meta[0] == 2) &&
			 (key < sftl->geo->lpages || key >= SFTL_PAD));
	}

	/* Native subtype-1 data covered by the checkpoint can retain an
	 * earlier user epoch. On 16 GB media allow the same shape in replay:
	 * a move has a new sequence but can retain the original user epoch.
	 */
	if (meta[0] == 1 && meta[1] == 1 &&
	    (sequence <= sftl->checkpoint_sequence || sftl->geo->older_epoch_subtype1) &&
	    get_unaligned_le32(meta + 8) < sftl->geo->disk_pages)
		return get_unaligned_le32(meta + 12) <= sequence >> 16;

	/* iOS 9 writes its hidden tail pages (past the exported disk) as type 2
	 * with flag 1, seen on a 16 GB P105 after a large write. They map nothing
	 * the disk shows; replay maps them out of sight like any hidden page.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) >= sftl->geo->disk_pages &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return sftl_user_epoch_valid(sftl, meta, sequence);

	/* iOS 9 also writes a TRIM record as type 2 with flag 1 (a 16 GB P105
	 * showed the tag three times, each 79 or 95 sequences below its
	 * checkpoint and followed by ordinary records in the same open block).
	 * The epoch must equal the sequence's, as for every type-2 record.
	 * If replay encounters one above the checkpoint, it consumes the
	 * sequence without applying the unverified payload.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) == SFTL_TRIM)
		return get_unaligned_le32(meta + 12) == sequence >> 16;

	return sftl_erased(meta, SFTL_META) ||
		((meta[0] == 1 || meta[0] == 2) &&
		 sftl_user_epoch_valid(sftl, meta, sequence) &&
		 (meta[0] == 1 ? meta[1] <= 1 : meta[1] == 0));
}

static int sftl_add_journal(const struct apple_sftl *sftl, struct sftl_records *journal,
			    const u8 *meta, u32 address, u64 checkpoint)
{
	u64 sequence = sftl_sequence(meta);

	if (sequence <= checkpoint || sftl_erased(meta, SFTL_META))
		return 0;
	if (!sftl_journal_meta(sftl, meta))
		return -EBADMSG;
	return sftl_record_add(journal, sftl_stamp(meta), get_unaligned_le32(meta + 8), address);
}

/*
 * The sequences of one page are missing after the given one, and the block
 * is torn. The replay passes over one page's sequences for each note.
 */
static int sftl_note_missing(struct apple_sftl *sftl, u32 block, u64 after)
{
	if (sftl->nr_torn == (sftl->geo->stripe_holes ? SFTL_MISSING_MAX : SFTL_FAIL_MAX))
		return -EBADMSG;
	__set_bit(block, sftl->torn);
	sftl->torn_after[sftl->nr_torn++] = after;
	return 0;
}

/*
 * Cascadia's give_up_torn, at load: a program that failed or was cut off
 * can leave a page whose metadata is not a record, or an erased status
 * over programmed bytes. Only the last programmed page of an open block
 * may be such a page; what it held was never acknowledged or was written
 * again elsewhere with higher sequences. Remember where its sequences
 * began. Read errors and unknown statuses still stop recovery.
 */
static int sftl_note_torn(struct apple_sftl *sftl, u32 block, u64 after)
{
	if (test_bit(block, sftl->torn))
		return -EBADMSG;
	return sftl_note_missing(sftl, block, after);
}

/*
 * A torn page's four sequences may be missing after the given sequence. On a
 * layout that leaves torn blocks in place, one whose records end before the
 * loaded checkpoint (a newer save was made since) hides nothing and reserves
 * nothing.
 */
static bool sftl_torn_at(const struct apple_sftl *sftl, u32 i, u64 last)
{
	return sftl->torn_after[i] <= last &&
	       !(sftl->geo->torn_in_place && sftl->torn_after[i] &&
		 sftl->torn_after[i] < sftl->checkpoint_sequence);
}

static bool sftl_take_torn(struct apple_sftl *sftl, u64 last)
{
	u32 i;

	for (i = 0; i < sftl->nr_torn; i++)
		if (sftl_torn_at(sftl, i, last)) {
			sftl->torn_after[i] = U64_MAX;
			return true;
		}
	return false;
}

/*
 * Whether the pages noted missing after the given sequence account for a
 * gap of exactly @pages pages' sequences, and take them if so. More than
 * one only where a stripe may hold several (geo->stripe_holes).
 */
static bool sftl_take_missing(struct apple_sftl *sftl, u64 last, u64 pages)
{
	u32 i, have = 0;

	if (!pages || (pages > 1 && !sftl->geo->stripe_holes))
		return false;
	for (i = 0; i < sftl->nr_torn; i++)
		have += sftl_torn_at(sftl, i, last);
	if (have < pages)
		return false;
	while (pages--)
		sftl_take_torn(sftl, last);
	return true;
}

/* Read a page of an open block; one retry after a provider error. */
static int sftl_read_open(struct apple_sftl *sftl, u32 address, unsigned int *chunk)
{
	int ret = sftl_read_address(sftl, address, chunk);

	if (ret && ret != -ENOMEM && ret != -ERANGE)
		ret = sftl_read_address(sftl, address, chunk);
	return ret;
}

static int sftl_remember_user_seq(struct apple_sftl *sftl, u32 block, const u8 *footer, u32 runs)
{
	struct apple_sftl_layout layout;

	if (!sftl->native_context ||
	    !apple_sftl_layout_for(sftl->geo->subblocks, sftl->lpp, &layout) ||
	    sftl->context.count != layout.opaque_records ||
	    sftl_flags(&sftl->context.items[sftl->lpp - 1]) != 1)
		return 0;
	if (!sftl->closed_user_seq) {
		sftl->closed_user_seq = kvzalloc(SFTL_MAX_SUBBLOCKS * sizeof(*sftl->closed_user_seq),
						  GFP_NOIO);
		if (!sftl->closed_user_seq)
			return -ENOMEM;
	}
	apple_sftl_summarize_user_seq(&sftl->closed_user_seq[block], footer, runs);
	return 0;
}

/*
 * Linux closed blocks of the N41 with 4-chunk summaries until 2026-12: more
 * than 1024 runs filled the table, and the rest was cut off with no end
 * entry. The records are whole, so take the ones past the table from their
 * own metadata. Their sequences must rise from where the table stops to the
 * end of the span the summary gives; the replay refuses a missing one.
 */
static int sftl_footer_cut(struct apple_sftl *sftl, u32 block, u32 position, u32 records,
			   u64 next, u64 end, struct sftl_records *journal)
{
	unsigned int chunk;
	int ret;

	for (; position < records; position++) {
		u32 address = block * sftl_stride(sftl) + position;
		const u8 *meta;

		if (!(position % (SFTL_PREFETCH * sftl->lpp)))
			sftl_prefetch_block(sftl, block, position / sftl->lpp,
					    (records - position) / sftl->lpp);
		ret = sftl_read_address(sftl, address, &chunk);
		if (ret)
			return ret;
		meta = sftl->oob + chunk * SFTL_META;
		if ((meta[0] != 1 && meta[0] != 2) || sftl_sequence(meta) < next ||
		    sftl_sequence(meta) >= end)
			return -EBADMSG;
		next = sftl_sequence(meta) + 1;
		ret = sftl_add_journal(sftl, journal, meta, address, sftl->checkpoint_sequence);
		if (ret)
			return ret;
	}
	return next == end ? 0 : -EBADMSG;
}

static int sftl_footer(struct apple_sftl *sftl, const u8 *head, u32 block,
		       u32 pages, struct sftl_records *journal, u64 *floor)
{
	u8 footer_meta[16];
	u8 *footer;
	u32 chunks, span, index, position = 0, relative_end = 0;
	u64 base;
	unsigned int chunk;
	bool terminated = false;
	int ret;

	memcpy(footer_meta, sftl->oob, sizeof(footer_meta));
	base = sftl_sequence(footer_meta);
	chunks = get_unaligned_le16(footer_meta + 12);
	span = get_unaligned_le32(footer_meta + 8);
	if (chunks < sftl->lpp || chunks > 32 || chunks % sftl->lpp || footer_meta[1] >> 1 != chunks ||
	    get_unaligned_le16(footer_meta + 14) != 0xffff ||
	    base != sftl_sequence(head) || !span || base + span > SFTL_SEQUENCE + 1)
		return -EBADMSG;
	*floor = max(*floor, base + span - 1);
	if (base + span - 1 <= sftl->checkpoint_sequence) {
		/* A block can start with a TRIM record (type 2): where tokens
		 * retire, it is closed data like any other.
		 */
		if ((head[0] == 1 || (head[0] == 2 && sftl->geo->retire_tokens)) &&
		    base && base + span - 1 < sftl->checkpoint_start)
			__set_bit(block, sftl->old_closed);
		return 0;
	}
	footer = kmalloc(chunks * SFTL_CHUNK, GFP_KERNEL);
	if (!footer)
		return -ENOMEM;
	for (index = 0; index < chunks / sftl->lpp; index++) {
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) +
					(pages - chunks / sftl->lpp + index) * sftl->lpp, &chunk);
		if (ret)
			goto out;
		for (chunk = 0; chunk < sftl->lpp; chunk++)
			if (memcmp(footer_meta, sftl->oob + chunk * SFTL_META, SFTL_META)) {
				ret = -EBADMSG;
				goto out;
			}
		memcpy(footer + index * sftl->psize, sftl->page, sftl->psize);
	}
	for (index = 0; index < chunks * SFTL_CHUNK; index += 16) {
		u32 relative = get_unaligned_le32(footer + index);
		u32 key = get_unaligned_le32(footer + index + 8);
		u32 length = get_unaligned_le32(footer + index + 12), offset;

		if (!length) {
			terminated = true;
			break;
		}
		if (relative < relative_end || length > U32_MAX - relative ||
		    base + relative + length > SFTL_SEQUENCE + 1 ||
		    length > pages * sftl->lpp - chunks - position) {
			ret = -EBADMSG;
			goto out;
		}
		relative_end = relative + length;
		for (offset = 0; offset < length; offset++, position++) {
			u64 sequence = base + relative + offset;
			u32 actual_key = key >= 0xffff0000 ? key : key + offset;
			u32 address = block * sftl_stride(sftl) + position;
			u8 meta[16];

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			if (key < 0xffff0000 && actual_key < key) {
				ret = -EBADMSG;
				goto out;
			}
			if (actual_key == SFTL_TRIM) {
				ret = sftl_read_address(sftl, address, &chunk);
				if (ret)
					goto out;
				memcpy(meta, sftl->oob + chunk * SFTL_META, sizeof(meta));
				/* sftl_add_journal() checks the flag and epoch. */
				if (meta[0] != 2 || sftl_sequence(meta) != sequence ||
				    get_unaligned_le32(meta + 8) != SFTL_TRIM) {
					ret = -EBADMSG;
					goto out;
				}
			} else {
				meta[0] = 1;
				meta[1] = head[1];
				put_unaligned_le64(sequence << 16 | get_unaligned_le16(meta), meta);
				put_unaligned_le32(actual_key, meta + 8);
				if (!meta[1] && actual_key < sftl->geo->lpages)
					memcpy(meta + 12, footer + index + 4, sizeof(u32));
				else
					put_unaligned_le32(sequence >> 16, meta + 12);
			}
			ret = sftl_add_journal(sftl, journal, meta, address, sftl->checkpoint_sequence);
			if (ret)
				goto out;
		}
	}
	if (!terminated && sftl->geo->cut_summaries &&
	    position < pages * sftl->lpp - chunks) {
		dev_info_once(sftl->ppn->dev, "block %u: summary cut after %u of %u records, read from its pages\n",
			      block, position, pages * sftl->lpp - chunks);
		ret = sftl_footer_cut(sftl, block, position, pages * sftl->lpp - chunks,
				      base + relative_end, base + span, journal);
		if (!ret)
			ret = sftl_remember_user_seq(sftl, block, footer, index / SFTL_META);
		goto out;
	}
	if (!terminated || position != pages * sftl->lpp - chunks) {
		ret = -EBADMSG;
		goto out;
	}
	/* 12H321 summaries can count their own chunks after the last run. The
	 * sequences belong to the summary and to no record of another block.
	 * Media whose context is native (13G36, iOS 9) does not: there the
	 * next block's first page carries those sequences, as a 16 GB P105
	 * on iOS 9.3.5 shows, so the summary takes none of them.
	 */
	if (sftl->geo->summary_sequences && !sftl->native_context &&
	    span == relative_end + chunks) {
		u32 address = block * sftl_stride(sftl) + pages * sftl->lpp - chunks, k;

		for (k = 0; k < chunks; k++) {
			u64 sequence = base + relative_end + k;

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			ret = sftl_record_add(journal, (u64)0x1c << 56 | sequence, U32_MAX,
					      address + k);
			if (ret)
				goto out;
		}
	}
	ret = sftl_remember_user_seq(sftl, block, footer, index / SFTL_META);
out:
	kfree(footer);
	return ret;
}

static bool sftl_partial_footer(struct apple_sftl *sftl, const u8 *head,
				u32 position, u32 pages, u64 span)
{
	const u8 *meta = sftl->oob;
	unsigned int chunk;

	if (position < pages - sftl_footer_chunks(sftl) / sftl->lpp ||
	    meta[0] != 0x1c || meta[1] != sftl_footer_chunks(sftl) * 2 ||
	    sftl_sequence(meta) != sftl_sequence(head) ||
	    get_unaligned_le32(meta + 8) != span ||
	    get_unaligned_le16(meta + 12) != sftl_footer_chunks(sftl) ||
	    get_unaligned_le16(meta + 14) != 0xffff)
		return false;
	for (chunk = 1; chunk < sftl->lpp; chunk++)
		if (memcmp(meta, sftl->oob + chunk * SFTL_META, SFTL_META))
			return false;
	return true;
}

/* A Linux block may close across an observed checkpoint save. For a torn
 * suffix, admit only the exact sequence IDs actually read from context OOB.
 * The leading portion of journal is sorted until all data has been gathered.
 */
static bool sftl_context_gap(const struct apple_sftl *sftl, const struct sftl_records *journal,
			     u32 nr_context, u64 first, u64 next)
{
	u32 low = 0, high = nr_context;
	u64 count = next - first;

	if (first == (sftl->context.items[0].stamp & SFTL_SEQUENCE) &&
	    next == sftl->checkpoint_sequence + 1)
		return true;
	if (count > nr_context)
		return false;
	while (low < high) {
		u32 mid = low + (high - low) / 2;

		if ((journal->items[mid].stamp & SFTL_SEQUENCE) < first)
			low = mid + 1;
		else
			high = mid;
	}
	return count && count <= nr_context - low &&
		(journal->items[low].stamp & SFTL_SEQUENCE) == first &&
		(journal->items[low + count - 1].stamp & SFTL_SEQUENCE) == next - 1;
}

/* The first sequence of the block that holds a record: the order iOS
 * replays blocks in.
 */
static u64 sftl_record_head(const struct apple_sftl *sftl, const u8 *heads,
			    const struct sftl_record *record)
{
	return sftl_sequence(heads + record->address / sftl_stride(sftl) * SFTL_META);
}

static bool sftl_record_after(const struct apple_sftl *sftl, const u8 *heads,
			      const struct sftl_record *a, const struct sftl_record *b)
{
	u64 head_a = sftl_record_head(sftl, heads, a), head_b = sftl_record_head(sftl, heads, b);

	return head_a > head_b || (head_a == head_b && a->address > b->address);
}

/*
 * Records that share a sequence are put in the order iOS replays them:
 * by the first sequence of their block, then by position in it, so the
 * later block's record is applied last. sort() is not stable; the runs
 * are short, so an insertion pass over the sorted array is enough.
 */
static void sftl_order_equal(const struct apple_sftl *sftl, const u8 *heads,
			     struct sftl_records *journal)
{
	u32 i, j;

	for (i = 1; i < journal->count; i++) {
		struct sftl_record record = journal->items[i];
		u64 sequence = record.stamp & SFTL_SEQUENCE;

		for (j = i; j && (journal->items[j - 1].stamp & SFTL_SEQUENCE) == sequence &&
			    sftl_record_after(sftl, heads, &journal->items[j - 1], &record); j--)
			journal->items[j] = journal->items[j - 1];
		journal->items[j] = record;
	}
}

static int sftl_journal(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	u64 floor = sftl->checkpoint_sequence, expected = floor + 1;
	bool skipped = false;	/* geo->skip_after_save was taken */
	u32 nr_context = journal->count;
	u32 block, position, i, pages, stride = sftl_stride(sftl);
	unsigned int chunk;
	int ret;

	for (block = 1; block < sftl->geo->subblocks; block++) {
		const u8 *head = heads + block * SFTL_META;
		bool complete_prefix = true, partial_footer = false, torn = false;
		u32 addresses[SFTL_PREFETCH], ahead, n = 0;

		/* Read the next data blocks' last pages ahead, as one command. */
		for (ahead = block; !((block - 1) % SFTL_PREFETCH) && ahead < sftl->geo->subblocks &&
		     ahead < block + SFTL_PREFETCH; ahead++) {
			const u8 *h = heads + ahead * SFTL_META;

			if ((h[0] != 1 && h[0] != 2) ||
			    (sftl->warm && sftl->warm->known && test_bit(ahead, sftl->warm->known_tail)))
				continue;
			pages = hweight16(sftl->lanes[ahead]) * sftl->geo->pages;
			if (pages)
				addresses[n++] = ahead * stride + (pages - 1) * sftl->lpp;
		}
		sftl_prefetch(sftl, addresses, n);
		bool blank_seen = false, hole = false;
		u64 base = sftl_sequence(head), next = base, last = 0;
		u32 filled = 0, blank_at = 0, blanks = 0, lanes;
		/* The stripe of the block's missing pages, with stripe_holes. */
		u32 missing_stripe = U32_MAX;
		u64 blank_after = 0;

		if (head[0] != 1 && head[0] != 2)
			continue;
		pages = hweight16(sftl->lanes[block]) * sftl->geo->pages;
		/* Only its OOB decides between a summary, a full block of
		 * records and an open block. A targeted reload takes the OOB
		 * this writer knows; a summary newer than the checkpoint is
		 * still read from the media by sftl_footer().
		 */
		if (sftl->warm && sftl->warm->known && test_bit(block, sftl->warm->known_tail)) {
			memcpy(sftl->oob, sftl->warm->known_tails + block * sftl->osize, sftl->osize);
			sftl->cached_page = U32_MAX;
			ret = 0;
		} else {
			ret = sftl_read_open(sftl, block * stride + (pages - 1) * sftl->lpp, &chunk);
			if (ret && ret != -EBADMSG)
				goto out;
			if (!ret && sftl->known_tails) {
				memcpy(sftl->known_tails + block * sftl->osize, sftl->oob, sftl->osize);
				__set_bit(block, sftl->known_tail);
			}
		}
		if (!ret && sftl->oob[0] == 0x1c) {
			ret = sftl_footer(sftl, head, block, pages, journal, &floor);
			if (ret)
				goto out;
			continue;
		}
		/* A full block of records needs a summary. A last page that is
		 * torn is found by the scan below.
		 */
		if (!ret && !sftl_erased(sftl->oob, sftl->osize)) {
			for (chunk = 0; chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					break;
			if (chunk == sftl->lpp) {
				ret = -EBADMSG;
				goto out;
			}
		}
		for (position = 0; position < pages; position++) {
			bool erased, records;

			if (!(position % SFTL_PREFETCH))
				sftl_prefetch_block(sftl, block, position, pages - position);
			ret = sftl_read_open(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret && ret != -EBADMSG)
				goto out;
			erased = !ret && sftl_erased(sftl->oob, sftl->osize);
			if (erased && !sftl_erased(sftl->page, sftl->psize))
				ret = -EBADMSG;
			/* How far the open block is programmed, for a targeted reload. */
			if (erased && !ret) {
				/* Where the blank pages start, and after which record. */
				if (!blanks++) {
					blank_at = position;
					blank_after = last;
				}
				blank_seen = true;
			} else {
				hole |= blank_seen;
				filled = position + 1;
			}
			records = !ret && !erased && sftl->oob[0] != 0x1c;
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					ret = -EBADMSG;
			lanes = hweight16(sftl->lanes[block]);
			/* Nothing may follow a torn page in its block, but, with
			 * stripe_holes, the rest of its stripe.
			 */
			if (torn && (ret || !erased) &&
			    !(sftl->geo->stripe_holes && missing_stripe == position / lanes)) {
				ret = -EBADMSG;
				goto out;
			}
			if (ret) {
				/* A second one only in the stripe of the first. */
				if (sftl->geo->stripe_holes && missing_stripe == position / lanes)
					ret = sftl_note_missing(sftl, block, last);
				else
					ret = sftl_note_torn(sftl, block, last);
				if (ret)
					goto out;
				torn = true;
				missing_stripe = position / lanes;
				complete_prefix = false;
				continue;
			}
			/* Programmed pages behind blank ones of the same stripe. */
			if (records && blanks && sftl->geo->stripe_holes &&
			    blank_at / lanes == position / lanes) {
				missing_stripe = position / lanes;
				dev_info(sftl->ppn->dev,
					 "block %u: %u blank pages from page %u, lane position %u, before programmed pages of that stripe; taken as torn\n",
					 block, blanks, blank_at / lanes, blank_at % lanes);
				for (; blanks; blanks--) {
					ret = sftl_note_missing(sftl, block, blank_after);
					if (ret)
						goto out;
				}
			}
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				last = max(last, sftl_sequence(sftl->oob + chunk * SFTL_META));
			if (position < pages - sftl_footer_chunks(sftl) / sftl->lpp) {
				for (chunk = 0; chunk < sftl->lpp; chunk++) {
					const u8 *meta = sftl->oob + chunk * SFTL_META;
					u64 sequence = sftl_sequence(meta);

					if (meta[0] != 1 || meta[1] || sequence < next ||
					    !sftl_user_epoch_valid(sftl, meta, sequence))
						complete_prefix = false;
					/* A checkpoint occupies its own sequence numbers between pages. */
					if (complete_prefix && sequence > next &&
					    (!position || chunk || !sftl_context_gap(sftl, journal,
										   nr_context, next, sequence)))
						complete_prefix = false;
					next = sequence + 1;
				}
			}
			/* A closing footer may follow a checkpoint that consumed
			 * sequences between two data pages in the same block. Match
			 * its span to the observed data, including that interval.
			 */
			if (sftl->oob[0] == 0x1c) {
				if (!complete_prefix ||
				    !sftl_partial_footer(sftl, head, position, pages,
							 next - base)) {
					ret = -EBADMSG;
					goto out;
				}
				partial_footer = true;
				continue;
			}
			if (partial_footer && !sftl_erased(sftl->oob, sftl->osize)) {
				ret = -EBADMSG;
				goto out;
			}
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				ret = sftl_add_journal(sftl, journal, sftl->oob + chunk * SFTL_META,
						       block * stride + position * sftl->lpp + chunk,
						       sftl->checkpoint_sequence);
				if (ret)
					goto out;
			}
		}
		if (sftl->known_filled && !hole)
			sftl->known_filled[block] = filled;
	}
	sort(journal->items, journal->count, sizeof(*journal->items), sftl_record_compare, NULL);
	if (sftl->geo->equal_sequences)
		sftl_order_equal(sftl, heads, journal);
	for (i = 0; i < journal->count; i++) {
		const struct sftl_record *record = &journal->items[i];
		const struct sftl_record *prev = i ? &journal->items[i - 1] : NULL;
		u64 sequence = record->stamp & SFTL_SEQUENCE;

		ret = -EBADMSG;
		if (sequence > expected) {
			u32 odd;
			u64 pages = div_u64_rem(sequence - expected, sftl->lpp, &odd);

			if (!odd && sftl_take_missing(sftl, expected - 1, pages))
				expected = sequence;
		}
		if (sftl->geo->equal_sequences && prev &&
		    sequence == (prev->stamp & SFTL_SEQUENCE)) {
			sftl->nr_equal++;
		} else if (sequence == expected) {
			expected++;
		} else if (sftl->geo->skip_after_save && !skipped && sftl->checkpoint_start &&
			   sftl->checkpoint_sequence - sftl->checkpoint_start + 1 ==
			   sftl->geo->skip_save_records &&
			   sequence == sftl->checkpoint_start + sftl->geo->skip_after_save) {
			/* The FTL's own skip: nothing was written in between. */
			dev_info(sftl->ppn->dev,
				 "the journal goes on at %llu, the save's first sequence %llu + %#x, %llu records after the save\n",
				 sequence, sftl->checkpoint_start, sftl->geo->skip_after_save,
				 expected - sftl->checkpoint_sequence - 1);
			skipped = true;
			expected = sequence + 1;
		} else if (sftl->geo->save_gap &&
			 expected == sftl->checkpoint_sequence + 1 && sequence > expected) {
			dev_warn(sftl->ppn->dev,
				 "no record for the %llu sequences after the save at %llu; replaying from %llu\n",
				 sequence - expected, sftl->checkpoint_sequence, sequence);
			/* Where the save starts, when it is the only one read. */
			if (sftl->checkpoint_start)
				dev_info(sftl->ppn->dev,
					 "the save has %llu records from %llu; the first record after it is that + %#llx\n",
					 sftl->checkpoint_sequence - sftl->checkpoint_start + 1,
					 sftl->checkpoint_start,
					 sequence - sftl->checkpoint_start);
			/* Nothing here says where a writer would have to go on. */
			sftl->context_degraded = true;
			expected = sequence + 1;
		} else {
			goto out;
		}
		/* Context and summary chunks, and padding, map nothing. */
		if (sftl_kind(record) == 0x1f || sftl_kind(record) == 0x1c ||
		    record->key == SFTL_PAD)
			continue;
		if (sftl_kind(record) == 2 && record->key == SFTL_TRIM) {
			const u8 *payload;

			__set_bit(record->address / sftl_stride(sftl), sftl->trim_pinned);

			/* Flag 1 may mark a relocated TRIM. Applying its
			 * unverified payload could discard newer data; a
			 * missed TRIM leaves data in filesystem-free LBAs.
			 */
			if (sftl_flags(record) == 1)
				continue;
			ret = sftl_read_address(sftl, record->address, &chunk);
			if (ret)
				goto out;
			ret = -EBADMSG;
			if (sftl_stamp(sftl->oob + chunk * SFTL_META) != record->stamp ||
			    get_unaligned_le32(sftl->oob + chunk * SFTL_META + 8) != record->key)
				goto out;
			payload = sftl->page + chunk * SFTL_CHUNK;
			ret = sftl_apply_trim(sftl, payload);
			if (ret)
				goto out;
		} else {
			ret = sftl_replace(sftl, record->key, 1, record->address);
			if (ret)
				goto out;
		}
		sftl->sequence = sequence;
	}
	sftl->journal_sequence = expected - 1;
	/* A torn page after the last record keeps its sequences reserved. */
	while (sftl_take_torn(sftl, sftl->journal_sequence) &&
	       floor <= sftl->journal_sequence + sftl->lpp) {
		sftl->journal_sequence += sftl->lpp;
		if (!sftl->geo->stripe_holes)
			break;
	}
	sftl->sequence = max(sftl->journal_sequence, floor);
	ret = 0;
out:
	return ret;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks)
{
	struct rb_node *node;
	u32 block;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);
		u32 end;

		if (run->provider == SFTL_UNMAPPED)
			continue;
		end = (run->provider + run->end - run->start - 1) / sftl_stride(sftl);
		for (block = run->provider / sftl_stride(sftl); block <= end; block++)
			__set_bit(block, blocks);
	}
}

/* The load's classification of one block's first page into heads. */
static int sftl_scan_head(struct apple_sftl *sftl, u32 block, u8 *heads)
{
	unsigned int chunk;
	int ret;

	memset(heads + block * SFTL_META, 0xff, SFTL_META);
	__clear_bit(block, sftl->candidates);
	ret = sftl_read_open(sftl, block * sftl_stride(sftl), &chunk);
	/* Retired by the package: it holds nothing, and the writer keeps off. */
	if (ret == -ENXIO) {
		if (!test_and_set_bit(block, sftl->package_retired))
			dev_info(sftl->ppn->dev, "block %u: retired by the package\n", block);
		return 0;
	}
	if (ret && ret != -EBADMSG)
		return ret;
	/* A torn first page is scanned as an open block with no records. */
	if (ret || (sftl_erased(sftl->oob, sftl->osize) &&
		    !sftl_erased(sftl->page, sftl->psize))) {
		memset(heads + block * SFTL_META, 0, SFTL_META);
		heads[block * SFTL_META] = 1;
		return 0;
	}
	if (sftl_erased(sftl->oob, sftl->osize)) {
		__set_bit(block, sftl->candidates);
	} else if (sftl->oob[0] == 0x1f || sftl->oob[0] == 1 || sftl->oob[0] == 2) {
		memcpy(heads + block * SFTL_META, sftl->oob, SFTL_META);
	} else {
		dev_warn(sftl->ppn->dev, "block %u: first page of unknown kind %#04x\n",
			 block, sftl->oob[0]);
		return -EOPNOTSUPP;
	}
	return 0;
}

/*
 * A full load reads the VFL and every block's first page, then the context
 * and the journal. A targeted reload (warm) runs the same context and
 * journal code, but takes the VFL, the heads, the last pages' OOB and every
 * page past a block's programmed prefix from what the live writer @warm has
 * proven; it reads @refresh's heads and everything else from the media, and
 * any refreshed head that differs from what the writer knows fails it.
 */
static int sftl_load(struct apple_ppn *provider, const struct apple_sftl *warm,
		     const u32 *refresh, unsigned int nr_refresh, struct apple_sftl **out)
{
	struct apple_sftl *sftl;
	const struct sftl_geometry *geo = NULL;
	struct sftl_records journal = {};
	const char *step = "the VFL";
	u8 *heads;
	u32 block, i;
	int ret;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!provider || !provider->ops || !provider->ops->read_page)
		return -EOPNOTSUPP;
	for (block = 0; block < ARRAY_SIZE(sftl_geometries); block++) {
		const struct sftl_geometry *g = sftl_geometries[block];

		if (provider->buses == g->buses && provider->caus == g->caus &&
		    provider->blocks == g->blocks && provider->pages == g->pages &&
		    (provider->page_size ? provider->page_size : APPLE_PPN_PAGE_SIZE) ==
		    g->lpp * SFTL_CHUNK)
			geo = g;
	}
	if (!geo) {
		dev_warn(provider->dev,
			 "no layout for %u buses of %u CAUs, %u blocks of %u pages\n",
			 provider->buses, provider->caus, provider->blocks, provider->pages);
		return -EOPNOTSUPP;
	}
	if (warm && (!warm->known || warm->profile != geo))
		return -EOPNOTSUPP;
	sftl = kzalloc(sizeof(*sftl), GFP_KERNEL);
	if (!sftl)
		return -ENOMEM;
	sftl->ppn = provider;
	sftl->profile = geo;
	sftl->medium = *geo;
	sftl->geo = &sftl->medium;
	geo = sftl->geo;
	sftl->lpp = geo->lpp;
	sftl->psize = geo->lpp * SFTL_CHUNK;
	sftl->osize = geo->lpp * SFTL_META;
	sftl->runs = RB_ROOT;
	sftl->append_block = U32_MAX;
	sftl->next_candidate = 1;
	sftl->spare = U32_MAX;
	sftl->site = U32_MAX;
	sftl->site_spare = U32_MAX;
	sftl->base_spare = U32_MAX;
	sftl->cached_page = U32_MAX;
	sftl->warm = warm;
	mutex_init(&sftl->lock);
	sftl->live_refs = kvcalloc(geo->blocks, sizeof(*sftl->live_refs), GFP_KERNEL);
	sftl->page = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);	/* the largest page */
	heads = kcalloc(geo->blocks, SFTL_META, GFP_KERNEL);
	if (!warm) {
		sftl->known_tails = kvmalloc_array(geo->blocks, sftl->osize, GFP_KERNEL);
		sftl->known_filled = kvmalloc_array(geo->blocks, sizeof(u16), GFP_KERNEL);
	}
	if (!sftl->live_refs || !sftl->page || !heads ||
	    (!warm && (!sftl->known_tails || !sftl->known_filled))) {
		ret = -ENOMEM;
		goto failed;
	}
	memset(heads, 0xff, geo->blocks * SFTL_META);
	if (warm) {
		step = "the block scan";
		/* Under the writer's lock: its read-ahead buffers are free to use. */
		sftl->prefetch = warm->prefetch;
		sftl->prefetch_borrowed = true;
		sftl_prefetch_drop(sftl);
		/* The writer never changes the VFL (apple_sftl_rotate_vfl clears known). */
		sftl->vfl_source = warm->vfl_source;
		sftl->vfl_degraded = warm->vfl_degraded;
		memcpy(sftl->lanes, warm->lanes, sizeof(sftl->lanes));
		memcpy(sftl->vfl_reserved, warm->vfl_reserved, sizeof(sftl->vfl_reserved));
		memcpy(sftl->unknown_lane_flags, warm->unknown_lane_flags,
		       sizeof(sftl->unknown_lane_flags));
		bitmap_copy(sftl->package_retired, warm->package_retired, SFTL_MAX_BLOCKS);
		memcpy(heads, warm->known_heads, geo->blocks * SFTL_META);
		bitmap_copy(sftl->candidates, warm->known_blank_head, SFTL_MAX_BLOCKS);
		for (i = 0; i < nr_refresh; i++) {
			block = refresh[i];
			if (!block || block >= geo->subblocks || !sftl->lanes[block])
				continue;
			ret = sftl_scan_head(sftl, block, heads);
			if (ret)
				goto failed;
			if (memcmp(heads + block * SFTL_META, warm->known_heads + block * SFTL_META,
				   SFTL_META) ||
			    test_bit(block, sftl->candidates) != test_bit(block, warm->known_blank_head)) {
				ret = -ESTALE;
				goto failed;
			}
		}
	} else {
		memset(sftl->known_filled, 0xff, geo->blocks * sizeof(u16));
		ret = sftl_vfl(sftl);
		if (ret)
			goto failed;
		step = "the block scan";
		for (block = 1, i = 1; block < geo->subblocks; block++) {
			if (!sftl->lanes[block])
				continue;
			/* Each first page past the last read-ahead: read ahead again. */
			if (block >= i) {
				u32 addresses[SFTL_PREFETCH], n = 0;

				for (i = block; i < geo->subblocks && n < SFTL_PREFETCH; i++)
					if (sftl->lanes[i])
						addresses[n++] = i * sftl_stride(sftl);
				sftl_prefetch(sftl, addresses, n);
			}
			ret = sftl_scan_head(sftl, block, heads);
			if (ret)
				goto failed;
		}
		bitmap_copy(sftl->known_blank_head, sftl->candidates, SFTL_MAX_BLOCKS);
	}
	step = "the context";
	ret = sftl_context(sftl, heads, &journal);
	if (ret)
		goto failed;
	sftl_rebuild_live_refs(sftl);
	/* A map entry superseded by journal replay still belongs to the saved map. */
	step = "the journal";
	ret = sftl_journal(sftl, heads, &journal);
	if (ret)
		goto failed;
	/* Publish counters derived from the final replayed map. */
	sftl_rebuild_live_refs(sftl);
	kvfree(journal.items);
	if (warm) {
		kfree(heads);
		sftl->warm = NULL;
		sftl_prefetch_drop(sftl);
	} else {
		sftl->known_heads = heads;
		sftl->known = true;
	}
	*out = sftl;
	return 0;
failed:
	if (ret != -ENOMEM)
		dev_warn(provider->dev,
			 "layout of %u buses of %u CAUs, %u blocks: reading %s failed (%d)\n",
			 geo->buses, geo->caus, geo->blocks, step, ret);
	kvfree(journal.items);
	kfree(heads);
	sftl->warm = NULL;
	sftl_prefetch_drop(sftl);
	apple_sftl_free(sftl);
	return ret;
}

int apple_sftl_load(struct apple_ppn *provider, struct apple_sftl **out)
{
	return sftl_load(provider, NULL, NULL, 0, out);
}
EXPORT_SYMBOL_GPL(apple_sftl_load);

void apple_sftl_free(struct apple_sftl *sftl)
{
	if (!sftl)
		return;
	sftl_clear_runs(sftl);
	kvfree(sftl->footer);
	kvfree(sftl->stage);
	kvfree(sftl->move);
	kvfree(sftl->context.items);
	kvfree(sftl->closed_user_seq);
	kvfree(sftl->live_refs);
	kfree(sftl->known_heads);
	kvfree(sftl->known_tails);
	kvfree(sftl->known_filled);
	if (!sftl->prefetch_borrowed)
		sftl_prefetch_free(sftl->prefetch);
	kfree(sftl->page);
	kfree(sftl);
}
EXPORT_SYMBOL_GPL(apple_sftl_free);

int apple_sftl_read(struct apple_sftl *sftl, u32 logical_page, u8 *data)
{
	struct sftl_run *run;
	unsigned int chunk;
	u32 address;
	const u8 *meta;
	int ret = 0;

	if (!sftl || !data || logical_page >= sftl->geo->lpages)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	run = sftl_find(sftl, logical_page);
	if (!run) {
		ret = -EBADMSG;
		goto failed;
	}
	if (run->provider == SFTL_UNMAPPED) {
		memset(data, 0, SFTL_CHUNK);
		goto out;
	}
	address = run->provider + logical_page - run->start;
	ret = sftl_read_cached(sftl, address, &chunk);
	if (ret)
		goto failed;
	meta = sftl->oob + chunk * SFTL_META;
	if ((meta[0] != 1 && meta[0] != 2) || get_unaligned_le32(meta + 8) != logical_page) {
		ret = -EBADMSG;
		goto failed;
	}
	memcpy(data, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
	goto out;
failed:
	sftl->failed = true;
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_read);

void apple_sftl_get_info(struct apple_sftl *sftl, struct apple_sftl_info *info)
{
	memset(info, 0, sizeof(*info));
	info->degraded = sftl->vfl_degraded || sftl->context_degraded;
	info->read_only = info->degraded || !sftl->geo->writer;
	info->fenced_write = sftl->geo->fenced_write;
	info->lpp = sftl->lpp;
	info->logical_pages = sftl->geo->lpages;
	info->disk_pages = sftl->geo->disk_pages;
	info->nr_runs = sftl->nr_runs;
	info->checkpoint_sequence = sftl->checkpoint_sequence;
	info->sequence = sftl->sequence;
	info->journal_sequence = sftl->journal_sequence;
}
EXPORT_SYMBOL_GPL(apple_sftl_get_info);
