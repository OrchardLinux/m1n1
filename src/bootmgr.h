/* SPDX-License-Identifier: MIT */

#ifndef BOOTMGR_H
#define BOOTMGR_H

#include "types.h"

#define BOOTMGR_NO_SPLASH BIT(0)

int bootmgr_start(const char *id, const char *devicetree, u64 flags);
int bootmgr_autoboot(void);

/* The boot picker waits for a choice; the proxy polls it while it is idle. */
bool bootmgr_picking(void);
/* Handles the picker's keys; true once a system is ready to run. */
bool bootmgr_poll(void);
/* A host has other plans: closes the picker. */
void bootmgr_close(void);

#endif
