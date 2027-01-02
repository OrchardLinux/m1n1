/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"

#include "adt.h"
#include "bootmgr.h"
#include "buttons.h"
#include "cpufreq.h"
#include "fb.h"
#include "heapblock.h"
#include "iodev.h"
#include "kboot.h"
#include "mitigations.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

#include "tinf/tinf.h"

#ifdef CHAINLOADING

#define KERNEL_ALIGN        (2 << 20)
#define MAX_NAME            256
#define ARM64_MAGIC         0x644d5241 /* "ARM\x64" */
#define BOOT_EVIDENCE_COUNT 7

struct boot_evidence {
    const char *name;
    const char *value;
};

struct boot_files {
    void *kernel;
    size_t kernel_size;
    void *initrd;
    size_t initrd_size;
    void *devicetree;
    size_t devicetree_size;
    char *options;
    struct boot_evidence evidence[BOOT_EVIDENCE_COUNT];
};

/*
 * Called from Rust: the board m1n1 runs on, its ADT target-type in lower case
 * (j71b), or NULL. Entries checked without a DTB file name need a *-BOARD.dtb.
 */
const char *bootmgr_board(void)
{
    static char board[32];
    const char *target = adt_getprop(adt, 0, "target-type", NULL);

#ifdef __arm__
    /* Older ADTs have just the board compatible ("N42AP") and model ("iPhone5,2"). */
    bool from_compatible = !target;
    if (from_compatible)
        target = adt_getprop(adt, 0, "compatible", NULL);
#endif
    if (!target)
        return NULL;
    size_t i;
    for (i = 0; target[i] && i < sizeof(board) - 1; i++)
        board[i] = tolower(target[i]);
#ifdef __arm__
    if (from_compatible && i > 2 && board[i - 2] == 'a' && board[i - 1] == 'p')
        i -= 2;
#endif
    board[i] = 0;
    return board;
}

int rust_boot_entry_load(const char *id, const char *devicetree, bool splash, u32 map_runs,
                         struct boot_files *files);

/* The boot picker, rust/src/picker.rs */
#define PICKER_START      1
#define PICKER_RESTART    2
#define PICKER_RECOVERY   3
#define PICKER_POWER_OFF  4
#define PICKER_POLL_MSECS 10

void *rust_picker_open(u32 width, u32 height, const char *apple, bool keys, bool held, bool failed);
int rust_picker_poll(void *picker, u64 now, u32 keys);
bool rust_picker_counting(const void *picker);
bool rust_picker_entry(const void *picker, char *id, size_t size);
void rust_picker_failed(void *picker);
void rust_picker_free(void *picker);
bool rust_power_off(void); /* rust/src/power.rs */

static void *picker;

static void picker_close(void)
{
    if (!picker)
        return;
    rust_picker_free(picker);
    picker = NULL;
    buttons_shutdown();
}

/* Called from Rust: the entry's splash, pixels as b, g, r, 0, centred on black. */
void bootmgr_paint_splash(const void *pixels, u32 width, u32 height)
{
    if (!fb.ptr || width > fb.width || height > fb.height) {
        printf("bootmgr: splash %ux%u does not fit the screen\n", width, height);
        return;
    }
    fb_fill(0, 0, fb.width, fb.height, int2rgb(0));
    fb_blit((fb.width - width) / 2, (fb.height - height) / 2, width, height, (void *)pixels, width,
            PIX_FMT_XBGR);
}

static bool copy_name(char *dst, const char *src)
{
    size_t len = strnlen(src, MAX_NAME);
    if (len == MAX_NAME)
        return false;
    memcpy(dst, src, len + 1);
    return true;
}

/* A gzip kernel goes behind the heap with room for its image_size; an Image stays. */
static void *unpack_kernel(void *image, size_t size)
{
    const u8 *p = image;
    if (size < 2 || p[0] != 0x1f || p[1] != 0x8b)
        return image;
#ifdef __arm__
    printf("bootmgr: a 32-bit kernel is a zImage, not a gzip file\n");
    return NULL;
#else

    /* Nothing may allocate until the result is reserved below. */
    void *dest = heapblock_alloc_aligned(0, KERNEL_ALIGN);
    unsigned int dest_len = 1 << 30, source_len = size;
    int ret = tinf_gzip_uncompress(dest, &dest_len, image, &source_len);
    if (ret != TINF_OK) {
        printf("bootmgr: kernel decompression failed (%d)\n", ret);
        return NULL;
    }
    struct kernel_header *hdr = dest;
    if (dest_len < sizeof(*hdr) || hdr->magic != ARM64_MAGIC) {
        printf("bootmgr: the kernel is not an arm64 Image\n");
        return NULL;
    }
    size_t need = max((size_t)dest_len, (size_t)hdr->image_size);
    void *reserved = heapblock_alloc_aligned(need, KERNEL_ALIGN);
    if (reserved != dest) {
        printf("bootmgr: kernel space moved (%p, %p)\n", dest, reserved);
        return NULL;
    }
    printf("bootmgr: kernel %zu bytes uncompressed to %u\n", size, dest_len);
    return dest;
#endif
}

/*
 * Loads and boots the BLS entry `id` from main storage, which must be up, or
 * the default entry (loader.conf's `default`, else the first bootable one) if
 * `id` is NULL.
 * Storage is shut down only once everything is loaded, so a failure before
 * that leaves it usable for another entry. Returns 0 when the kernel is set
 * up to run after the proxy reply, -1 with the reason on the console, or
 * BOOT_FAILED_LATE if storage is shut down by then.
 */
#define BOOT_FAILED_LATE -2

int bootmgr_start(const char *id_arg, const char *devicetree_arg, u64 flags)
{
    char id[MAX_NAME], devicetree[MAX_NAME];

    /* The arguments live in host memory above m1n1's heap; copy them first. */
    if ((id_arg && !copy_name(id, id_arg)) ||
        (devicetree_arg && !copy_name(devicetree, devicetree_arg))) {
        printf("bootmgr: argument too long\n");
        return -1;
    }
    if (flags & ~BOOTMGR_NO_SPLASH) {
        printf("bootmgr: unsupported flags 0x%lx\n", flags);
        return -1;
    }

    /*
     * Before the work, not behind it: iBoot can leave the cores at a low clock
     * (an iPhone 8's at about a quarter of what they do), and reading and
     * unpacking the kernel is most of the time spent here.
     */
    static bool clocks_up;
    if (!clocks_up)
        cpufreq_init();
    clocks_up = true;

    /* The kernel, initrd and DT are m1n1's now, past any limit the host set. */
    heapblock_set_limit(NULL);

    struct boot_files files;
    u32 map_runs = 0;
#ifdef __arm__
    map_runs = main_storage_map_runs();
#endif
    if (rust_boot_entry_load(id_arg ? id : NULL, devicetree_arg ? devicetree : NULL,
                             !(flags & BOOTMGR_NO_SPLASH), map_runs, &files) < 0)
        return -1;
    void *kernel = unpack_kernel(files.kernel, files.kernel_size);
    if (!kernel)
        return -1;

#ifdef __arm__
    for (size_t i = 0; i < BOOT_EVIDENCE_COUNT; i++) {
        if (!files.evidence[i].name || !files.evidence[i].value ||
            kboot_set_chosen(files.evidence[i].name, files.evidence[i].value) < 0) {
            printf("bootmgr: could not publish installed-boot evidence\n");
            return -1;
        }
    }
#endif

    main_storage_shutdown();
    buttons_shutdown(); /* the SMC is Linux's from here on */

    if (kboot_set_chosen("bootargs", files.options) < 0) {
        printf("bootmgr: could not set the boot arguments; storage is shut down\n");
        return BOOT_FAILED_LATE;
    }
    if (files.initrd_size)
        kboot_set_initrd(files.initrd, files.initrd_size);

    smp_start_secondaries();
    mitigations_perform();

    if (kboot_prepare_dt(files.devicetree)) {
        printf("bootmgr: could not prepare the device tree; storage is shut down\n");
        return BOOT_FAILED_LATE;
    }
    printf("bootmgr: starting %s\n", id_arg ? id : "the default entry");
    int ret = kboot_boot(kernel);
    if (ret)
        return BOOT_FAILED_LATE;
    picker_close();
    return 0;
}

/* What the device's own system is called. */
static const char *apple_system(void)
{
#ifndef __arm__
    const char *model = adt_getprop(adt, 0, "model", NULL);

    /* The A7 iPads end at iOS 12, before iPadOS */
    if (model && !strncmp(model, "iPad", 4) && chip_id != S5L8960X)
        return "iPadOS";
#endif
    return "iOS";
}

/* Called from Rust: a part of the picker's screen, pixels as b, g, r, 0. */
void bootmgr_paint_picker(u32 x, u32 y, u32 width, u32 height, u32 stride, const void *pixels)
{
    fb_blit(x, y, width, height, (void *)pixels, stride, PIX_FMT_XBGR);
}

/* A volume key is down, in two looks so that a glitch is not taken for one. */
static bool volume_held(void)
{
    u32 keys = buttons_read();

    mdelay(PICKER_POLL_MSECS);
    return keys & buttons_read() & (BUTTON_VOLUP | BUTTON_VOLDOWN);
}

/*
 * Never returns: if the power stays on, the device restarts, which is better
 * than a dark screen that empties the battery. With a charger it
 * always does, and the boot program may leave it off then.
 */
static void power_off(void)
{
    printf("bootmgr: switching off\n");
    /* The key that chose this must not count as one that starts the device */
    for (int i = 0; i < 3000 / PICKER_POLL_MSECS && buttons_read(); i++)
        mdelay(PICKER_POLL_MSECS);
    mdelay(100);
    bootmgr_close();
    main_storage_shutdown();
    iodev_console_flush();
    if (!rust_power_off()) { /* waits, too */
        fb_show_text();
        printf("\nThe device is still on, and restarts now.\n");
        mdelay(5000);
    }
    flush_and_reboot();
}

static bool picker_open(bool keys, bool held, bool failed)
{
    if (!fb.ptr || is_mac)
        return false;

    picker = rust_picker_open(fb.width, fb.height, apple_system(), keys, held, failed);
    if (!picker)
        return false;
    printf("bootmgr: boot picker open%s%s\n", held ? ", a volume key is held" : "",
           keys ? "" : ", without keys");
    fb_set_active(false);
    fb_fill(0, 0, fb.width, fb.height, int2rgb(0));
    return true;
}

bool bootmgr_picking(void)
{
    return picker;
}

void bootmgr_close(void)
{
    if (!picker)
        return;
    picker_close();
    fb_fill(0, 0, fb.width, fb.height, int2rgb(0));
}

bool bootmgr_poll(void)
{
    static u64 last;
    char id[MAX_NAME];

    if (!picker)
        return false;
    u64 now = ticks_to_msecs(get_ticks());
    if (now - last < PICKER_POLL_MSECS)
        return false;
#ifdef __arm__
    /* The start-up watchdog must not end a choice */
    if (now / 1000 != last / 1000)
        wdt_extend();
#endif
    last = now;

    switch (rust_picker_poll(picker, now, buttons_read())) {
        case PICKER_START:
            break;
        case PICKER_RESTART:
            printf("bootmgr: restarting into %s\n", apple_system());
            bootmgr_close();
            main_storage_shutdown();
            flush_and_reboot();
        case PICKER_RECOVERY:
            printf("bootmgr: restarting; the Home button leads to recovery mode\n");
            bootmgr_close();
            main_storage_shutdown();
            flush_and_reboot();
        case PICKER_POWER_OFF:
            power_off();
            return false;
        default:
            return false;
    }

    int ret = -1;
    fb_fill(0, 0, fb.width, fb.height, int2rgb(0));
    if (rust_picker_entry(picker, id, sizeof(id)))
        ret = bootmgr_start(id, NULL, 0);
    if (!ret)
        return true;

    fb_fill(0, 0, fb.width, fb.height, int2rgb(0));
    rust_picker_failed(picker);
    rust_picker_poll(picker, now, 0);
    if (ret == BOOT_FAILED_LATE)
        picker_close(); /* the reason stays on the screen; only a host can go on */
    return false;
}

/*
 * Boots with no host, as a boot loader does at power-on: starts the default
 * entry, or opens the boot picker if there is a reason to: a volume key is
 * held, there are several Linux systems, or the default can't start. Once the
 * picker waits for a choice this returns -1 as well, and the proxy polls it,
 * so that the keys and a host can both start an entry.
 * On failure the reason is on the console, and the caller falls back to the
 * proxy with storage still up if it got that far, so a host can list the
 * entries and start another one.
 */
int bootmgr_autoboot(void)
{
    printf("bootmgr: autoboot: looking for systems\n");
    if (!main_storage_init()) {
        printf("bootmgr: autoboot: main storage did not come up\n");
        return -1;
    }
    bool keys = !is_mac && buttons_init();
    if (picker_open(keys, keys && volume_held(), false)) {
        while (rust_picker_counting(picker)) {
            if (bootmgr_poll())
                return 0;
        }
        /* The first picture takes longest, and the host that USB is about to find won't wait */
        return bootmgr_poll() ? 0 : -1;
    }
    int ret = bootmgr_start(NULL, NULL, 0);
    if (!ret)
        return 0;
    /* With storage still up another system can be chosen */
    if (ret != BOOT_FAILED_LATE && picker_open(keys, false, true)) {
        bootmgr_poll();
        return -1;
    }
    buttons_shutdown();
    printf("bootmgr: autoboot failed; waiting for a host (orchard launch --list)\n");
    return -1;
}

#else

int bootmgr_start(const char *id, const char *devicetree, u64 flags)
{
    UNUSED(id);
    UNUSED(devicetree);
    UNUSED(flags);
    printf("bootmgr: not supported in this build\n");
    return -1;
}

int bootmgr_autoboot(void)
{
    printf("bootmgr: not supported in this build\n");
    return -1;
}

bool bootmgr_picking(void)
{
    return false;
}

bool bootmgr_poll(void)
{
    return false;
}

void bootmgr_close(void)
{
}

#endif
