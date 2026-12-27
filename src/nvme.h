/* SPDX-License-Identifier: MIT */

#ifndef NVME_H
#define NVME_H

#include "types.h"

bool nvme_init(void);
void nvme_shutdown(void);

bool nvme_flush(u32 nsid);
/* One command's most: the list of its blocks fits a page twice over. */
#define NVME_READ_MAX_BLOCKS 256

u32 nvme_max_blocks(void);
bool nvme_read_blocks(u32 nsid, u64 lba, u32 count, void *buffer);
bool nvme_read(u32 nsid, u64 lba, void *buffer);

#endif
