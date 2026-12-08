/* SPDX-License-Identifier: MIT */

/*
 * The watchdog of the 32-bit chips (wdt-version 1): the whole device is
 * four registers, a 24 MHz counter, two compare values and a control word.
 *
 * m1n1 arms it for its own start-up the way iBoot's wdt_enable() does
 * (iBEC n42 12H321 @ 0xbff01bb4: CTRL = 0, BITE = timeout, CUR = 0x80000000,
 * CTRL = 0xc, CUR = 0; iBoot uses 120 s). A hang anywhere before the host
 * talks to the proxy then resets the SoC, and with auto-boot=true the phone
 * comes back up in iOS on its own.
 *
 * One build serves every board: wdt_early_init() arms it as soon as the
 * ADT is read. A build that sets A32_EARLY_WDT_SECS instead arms it in
 * a32_start.S, before any C code runs, on every chip (0 = never), and
 * A32_WDT_LINUX_SECS sets the hand-over window the same way.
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

/*
 * The windows m1n1 arms the watchdog with by itself, on every chip: iBEC
 * leaves it off for a bootx (iBEC n42 12H321 arms it only for another boot
 * target), so nothing would bring a hung m1n1 or Linux back to iOS. Every
 * 32-bit chip (A5, A5X, A6, A6X) has this watchdog at /arm-io/wdt, and
 * Linux takes it over there (arch/arm/mach-apple/apple_wdt_clkevt.c).
 */
#define WDT_DEFAULT_EARLY_SECS      20
#define WDT_DEFAULT_NEXT_STAGE_SECS 170

/* Armed by m1n1 for its own start-up: on until the host talks to the proxy */
#if defined(A32_EARLY_WDT_SECS) && A32_EARLY_WDT_SECS > 0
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

static int wdt_find(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/wdt", path);

    if (node < 0) {
        printf("WDT node not found!\n");
        return -1;
    }

    if (adt_get_reg(adt, path, "reg", 0, &wdt_base, NULL)) {
        printf("Failed to get WDT reg property!\n");
        wdt_base = 0;
        return -1;
    }

    return 0;
}

/* Called from _start_c as soon as get_device_info() has read the chip-id */
void wdt_early_init(void)
{
#ifndef A32_WDT_LINUX_SECS
    wdt_next_stage_secs = WDT_DEFAULT_NEXT_STAGE_SECS;
#endif
#ifndef A32_EARLY_WDT_SECS
    u32 early_secs = WDT_DEFAULT_EARLY_SECS;

    if (wdt_find())
        return;

    /* What iBoot handed over: CTRL, and whether the counter runs */
    u32 ctrl = read32(wdt_base + WDT_CTRL);
    u32 cur = read32(wdt_base + WDT_CUR_TIME);
    for (volatile u32 i = 0; i < 10000; i++)
        ;
    bool counting = read32(wdt_base + WDT_CUR_TIME) != cur;

    wdt_arm(wdt_base, early_secs * WDT_TICKS_PER_SEC);
    wdt_early_secs = early_secs;
    wdt_early_armed = true;
    printf("WDT armed for chip 0x%x: %u s (found CTRL 0x%x, counter %s)\n", chip_id, early_secs,
           ctrl, counting ? "running" : "stopped");
#endif
}

void wdt_disable(void)
{
    if (wdt_find())
        return;

    printf("WDT registers @ 0x%lx\n", wdt_base);
    if (wdt_early_armed) {
        /* Ours: it stays on until the host talks to the proxy */
        printf("WDT left armed (%u s window, now 0x%x ticks)\n", wdt_early_secs,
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
