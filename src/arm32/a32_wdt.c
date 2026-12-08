/* SPDX-License-Identifier: MIT */

/*
 * The watchdog of the 32-bit chips (wdt-version 1): the whole device is
 * four registers, a 24 MHz counter, two compare values and a control word.
 *
 * With A32_EARLY_WDT_SECS, a32_start.S arms it before any C code runs, the
 * way iBoot's wdt_enable() does (iBEC n42 12H321 @ 0xbff01bb4: CTRL = 0,
 * BITE = timeout, CUR = 0x80000000, CTRL = 0xc, CUR = 0; iBoot uses 120 s).
 * A hang anywhere before the host talks to the proxy then resets the SoC,
 * and with auto-boot=true the phone comes back up in iOS on its own.
 */

#include "../wdt.h"
#include "../adt.h"
#include "../utils.h"
#include "a32_crumb.h"

#define WDT_CUR_TIME  0x0
#define WDT_BITE_TIME 0x4
#define WDT_BARK_TIME 0x8
#define WDT_CTRL      0xc

#define WDT_CTRL_RESET_EN BIT(2)
#define WDT_CTRL_ENABLE   BIT(3)

#define WDT_TICKS_PER_SEC 24000000u

static u64 wdt_base = 0;

/* Armed by m1n1 for its own start-up: on until the host talks to the proxy */
#ifdef A32_EARLY_WDT_SECS
static bool wdt_early_armed = true;
static u32 wdt_early_secs = A32_EARLY_WDT_SECS;
#else
static bool wdt_early_armed = false;
static u32 wdt_early_secs = 0;
#endif

/* The window the next stage gets at the hand-over; 0 disarms */
#ifdef A32_WDT_LINUX_SECS
static u32 wdt_next_stage_secs = A32_WDT_LINUX_SECS;
#else
static u32 wdt_next_stage_secs = 0;
#endif

static u64 wdt_regs(void)
{
#ifdef A32_WDT_BASE
    if (!wdt_base)
        return A32_WDT_BASE;
#endif
    return wdt_base;
}

/* iBoot's wdt_enable() sequence (CTRL = ENABLE | RESET_EN = 0xc) */
static void wdt_arm(u64 base, u32 ticks)
{
    write32(base + WDT_CTRL, 0);
    write32(base + WDT_BITE_TIME, ticks);
    write32(base + WDT_CUR_TIME, 0x80000000);
    write32(base + WDT_CTRL, WDT_CTRL_ENABLE | WDT_CTRL_RESET_EN);
    write32(base + WDT_CUR_TIME, 0);
    sysop("dsb");
}

void wdt_disable(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/wdt", path);

    if (node < 0) {
        printf("WDT node not found!\n");
        return;
    }

    if (adt_get_reg(adt, path, "reg", 0, &wdt_base, NULL)) {
        printf("Failed to get WDT reg property!\n");
        wdt_base = 0;
        return;
    }

    printf("WDT registers @ 0x%lx\n", wdt_base);
    if (wdt_early_armed) {
        /* Ours, armed at entry: it stays on until the host talks to the proxy */
        printf("WDT left armed (%d s from entry, now 0x%x ticks)\n", wdt_early_secs,
               read32(wdt_base + WDT_CUR_TIME));
        return;
    }
    write32(wdt_base + WDT_CTRL, 0);
    printf("WDT disabled\n");
}

void wdt_proxy_waiting(void)
{
    a32_crumb_stage(CRUMB_PROXY_WAIT);
}

#define WDT_USB_DEBUG_SECS 120u

static void wdt_usb_extend(void)
{
    u64 base = wdt_regs();

    /* No printf here: runs from USB EP0 callbacks where fbcon output breaks timing */
    if (wdt_early_armed && base)
        wdt_arm(base, WDT_USB_DEBUG_SECS * WDT_TICKS_PER_SEC);
}

void wdt_usb_enumerated(void)
{
    a32_crumb_stage(CRUMB_USB_ENUM);
    wdt_usb_extend();
}

void wdt_usb_configured(void)
{
    a32_crumb_stage(CRUMB_USB_CONFIG);
    wdt_usb_extend();
}

void wdt_usb_opened(void)
{
    a32_crumb_stage(CRUMB_USB_OPEN);
    wdt_usb_extend();
}

void wdt_proxy_connected(void)
{
    static bool seen = false;

    if (seen)
        return;
    seen = true;
    a32_crumb_stage(CRUMB_PROXY_HOST);
    if (wdt_early_armed) {
        write32(wdt_regs() + WDT_CTRL, 0);
        wdt_early_armed = false;
        printf("WDT disarmed: proxy host connected\n");
    }
}

/* Called by next_stage_enter with the MMU off, right before the jump */
void wdt_handover(void)
{
    u64 base = wdt_regs();

    a32_crumb_stage(CRUMB_HANDOVER);
    if (!base)
        return;
    if (wdt_next_stage_secs) {
        /* The next stage gets a fresh window; it must disarm (CTRL = 0) or be reset */
        wdt_arm(base, wdt_next_stage_secs * WDT_TICKS_PER_SEC);
    } else {
        write32(base + WDT_CTRL, 0);
    }
    wdt_early_armed = false;
}

void wdt_reboot(void)
{
    u64 base = wdt_regs();

    if (!base)
        return;

    a32_crumb_stage(CRUMB_REBOOT);
    /*
     * Re-arm with both WDT_CTRL_ENABLE and WDT_CTRL_RESET_EN (0xc) and a ~44 ms
     * bite (0x100000 ticks @ 24 MHz, matching 64-bit wdt.c). Writing only
     * WDT_CTRL_RESET_EN (0x4) leaves the counter stopped on S5L8950X.
     */
    wdt_arm(base, 0x100000);
}
