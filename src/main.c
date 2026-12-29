/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"
#include "../build/build_tag.h"

#include "../config.h"

#include "adt.h"
#include "aic.h"
#include "bootmgr.h"
#include "cpufreq.h"
#include "display.h"
#include "exception.h"
#include "fb.h"
#include "firmware.h"
#include "gxf.h"
#include "heapblock.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "payload.h"
#include "pcie.h"
#include "pmgr.h"
#include "sep.h"
#include "smp.h"
#include "string.h"
#include "tps6598x.h"
#include "tristar.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"
#ifdef __arm__
#include "arm32/a32_crumb.h"
#else
#define a32_crumb_stage(x)                                                                         \
    do {                                                                                           \
    } while (0)
#endif
#include "xnuboot.h"

struct vector_args next_stage;

const char version_tag[] = "##m1n1_ver##" BUILD_TAG;
const char *const m1n1_version = version_tag + 12;

u32 board_id = ~0, chip_id = ~0;

void get_device_info(void)
{
    const char *model = (const char *)adt_getprop(adt, 0, "model", NULL);
    const char *target = (const char *)adt_getprop(adt, 0, "target-type", NULL);

    printf("Device info:\n");

    if (model)
        printf("  Model: %s\n", model);

    if (target)
        printf("  Target: %s\n", target);

    is_mac = model && !!strstr(model, "Mac");

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen > 0) {
        if (ADT_GETPROP(adt, chosen, "board-id", &board_id) < 0)
            printf("Failed to find board-id\n");
        if (ADT_GETPROP(adt, chosen, "chip-id", &chip_id) < 0)
            printf("Failed to find chip-id\n");

        printf("  Board-ID: 0x%x\n", board_id);
        printf("  Chip-ID: 0x%x\n", chip_id);
    } else {
        printf("No chosen node!\n");
    }

    printf("\n");
}

void run_actions(void)
{
    bool usb_up = false;

#ifndef BRINGUP
#ifdef EARLY_PROXY_TIMEOUT
    int node = adt_path_offset(adt, "/chosen/asmb");
    u64 lp_sip0 = 0;

    if (node >= 0) {
        ADT_GETPROP(adt, node, "lp-sip0", &lp_sip0);
        printf("Boot policy: sip0 = %ld\n", lp_sip0);
    }

    if (!cur_boot_args.video.display && lp_sip0 == 127) {
        printf("Bringing up USB for early debug...\n");

        usb_init();
        usb_iodev_init();

        usb_up = true;

        printf("Waiting for proxy connection... ");
        for (int i = 0; i < EARLY_PROXY_TIMEOUT * 100; i++) {
            for (int j = 0; j < USB_IODEV_COUNT; j++) {
                iodev_id_t iodev = IODEV_USB0 + j;

                if (!(iodev_get_usage(iodev) & USAGE_UARTPROXY))
                    continue;

                usb_iodev_vuart_setup(iodev);
                iodev_handle_events(iodev);
                if (iodev_can_write(iodev) || iodev_can_write(IODEV_USB_VUART)) {
                    printf(" Connected!\n");
                    uartproxy_run(NULL);
                    return;
                }
            }

            mdelay(10);
            if (i % 100 == 99)
                printf(".");
        }
        printf(" Timed out\n");
    }
#endif
#endif

    a32_crumb_stage(CRUMB_PAYLOAD);
    printf("Checking for payloads...\n");

    if (payload_run() == 0) {
        printf("Valid payload found\n");
        return;
    }
    if (!bootmgr_picking()) {
        fb_set_active(true);
        printf("No valid payload found\n");
    }

#ifndef BRINGUP
    if (!usb_up) {
#if defined(__arm__) && defined(M1N1_DIAG_FB)
        printf("diag: entering usb_init()...\n");
        if (fb.ptr && fb.height >= 80) {
            fb_fill(0, fb.height - 80, fb.width, 80, int2rgb(0x0000ffff)); /* CYAN */
            fb_update();
        }
#endif
        a32_crumb_stage(CRUMB_USB_INIT);
        usb_init();
        usb_iodev_init();
        a32_crumb_stage(CRUMB_USB_DONE);
#if defined(__arm__) && defined(M1N1_DIAG_FB)
        bool usb_ok = iodev_get_usage(IODEV_USB0) != 0;
        printf("diag: usb_init() done, USB0=%s\n", usb_ok ? "READY" : "FAILED");
        if (fb.ptr && fb.height >= 80) {
            fb_fill(0, fb.height - 80, fb.width, 80,
                    int2rgb(usb_ok ? 0x0000ff00 : 0x00ff00ff)); /* GREEN / MAGENTA */
            fb_update();
        }
#endif
    }
#endif

    printf("Running proxy...\n");

    uartproxy_run(NULL);
}

#ifdef __arm__
void next_stage_enter(void *entry, u32 r0, u32 r1, u32 r2);
void l2cache_shutdown(void);
#ifdef M1N1_DIAG_FB
void a32_diag_stripe(u32 idx, u32 rgb, const char *label);
#endif

/* The 32-bit chips: iBoot's picture stays up, and one core does all the work */
void m1n1_main(void)
{
    printf("\n\nm1n1 %s\n", m1n1_version);
    printf("Copyright The Asahi Linux Contributors\n");
    printf("Licensed under the MIT license\n\n");

    a32_crumb_stage(CRUMB_MAIN);
    firmware_init();

    heapblock_init();
    a32_crumb_stage(CRUMB_HEAP);

#ifdef M1N1_DIAG_FB
    a32_diag_stripe(7, 0x0000ffff, "7:FW+HEAP OK"); /* 7: CYAN */
#endif

    mmu_init();
    a32_crumb_stage(CRUMB_MMU);

#ifdef M1N1_DIAG_FB
    a32_diag_stripe(8, 0x000080ff, "8:MMU_INIT OK"); /* 8: SKY BLUE */
#endif

    wdt_disable();
    a32_crumb_stage(CRUMB_WDT);

#ifdef M1N1_DIAG_FB
    a32_diag_stripe(9, 0x000000ff, "9:WDT_DISABLE OK"); /* 9: BLUE */
#endif

#ifdef USE_FB
    fb_init(true);
    fb_display_logo();
    a32_crumb_stage(CRUMB_FB);
#ifdef FB_SILENT_MODE
    fb_set_active(!cur_boot_args.video.display);
#else
    fb_set_active(true);
#endif
#ifdef M1N1_DIAG_FB
    /* Stage 4 (BLUE bar + console text): fb_init and fb_set_active complete */
    if (fb.ptr && fb.height >= 80) {
        fb_fill(0, fb.height - 80, fb.width, 80, int2rgb(0x000060ff));
        fb_update();
    }
#endif
#endif

    printf("Initialization complete.\n");

    run_actions();

    if (!next_stage.entry) {
        panic("Nothing to do!\n");
    }

    printf("Preparing to run next stage at %p...\n", next_stage.entry);
    a32_crumb_stage(CRUMB_NEXT_STAGE);

    main_storage_shutdown();
    exception_shutdown();
    usb_iodev_shutdown();
#ifdef USE_FB
    fb_shutdown(next_stage.restore_logo);
#endif
    printf("Vectoring to next stage...\n");
#ifndef QUIET_BOOT
    iodev_console_flush();
#endif

    mmu_shutdown();
    l2cache_shutdown();

    next_stage_enter(next_stage.entry, next_stage.args[0], next_stage.args[1], next_stage.args[2]);

    panic("Next stage returned!\n");
}
#else
void m1n1_main(void)
{
    printf("\n\nm1n1 %s\n", m1n1_version);
    printf("Copyright The Asahi Linux Contributors\n");
    printf("Licensed under the MIT license\n\n");

    printf("Running in EL%lu\n\n", mrs(CurrentEL) >> 2);

    firmware_init();

    heapblock_init();

#ifndef BRINGUP
    if (supports_gxf())
        gxf_init();
    mcc_init();
    mmu_init();
    aic_init();
#endif
    wdt_disable();
#ifndef BRINGUP
    pmgr_init();
    if (!is_mac)
        tristar_init();
#ifdef USE_DEBUG_USB
    tps6598x_enable_debugusb();
#endif
#ifdef USE_FB
    display_init();
    // Kick DCP to sleep, so dodgy monitors which cause reconnect cycles don't cause us to lose the
    // framebuffer.
    display_shutdown(DCP_SLEEP_IF_EXTERNAL);
    // On idevice we need to always clear, because otherwise it looks scuffed on white devices
    fb_init(!is_mac);
    fb_display_logo();
#ifdef FB_SILENT_MODE
    fb_set_active(!cur_boot_args.video.display);
#else
    fb_set_active(true);
#endif
#endif

    cpufreq_fixup();
    sep_init();
#endif

    printf("Initialization complete.\n");

    run_actions();

    if (!next_stage.entry) {
        panic("Nothing to do!\n");
    }

    printf("Preparing to run next stage at %p...\n", next_stage.entry);

    main_storage_shutdown();
    nvme_shutdown();
    exception_shutdown();
#ifndef BRINGUP
    usb_iodev_shutdown();
    display_shutdown(DCP_SLEEP_IF_EXTERNAL);
#ifdef USE_FB
    fb_shutdown(next_stage.restore_logo);
#endif
    mmu_shutdown();
#endif

    printf("Vectoring to next stage...\n");

    next_stage.entry(next_stage.args[0], next_stage.args[1], next_stage.args[2], next_stage.args[3],
                     next_stage.args[4]);

    panic("Next stage returned!\n");
}
#endif
