/* SPDX-License-Identifier: MIT */

#ifndef BUTTONS_H
#define BUTTONS_H

#include "types.h"

/* The same bits as KEY_* in rust/src/picker.rs */
#define BUTTON_VOLUP   BIT(0)
#define BUTTON_VOLDOWN BIT(1)
#define BUTTON_POWER   BIT(2)

/* Finds the volume and power keys; true if there are enough to choose and start. */
bool buttons_init(void);
/* The keys pressed now, as BUTTON_* bits. */
u32 buttons_read(void);
void buttons_shutdown(void);

#endif
