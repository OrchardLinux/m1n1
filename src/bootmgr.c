/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"

#include "adt.h"
#include "bootmgr.h"
#include "cpufreq.h"
#include "fb.h"
#include "heapblock.h"
#include "kboot.h"
#include "mitigations.h"
#include "smp.h"
#include "string.h"
#include "utils.h"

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
 * up to run after the proxy reply, -1 with the reason on the console.
 */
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

    if (kboot_set_chosen("bootargs", files.options) < 0) {
        printf("bootmgr: could not set the boot arguments; storage is shut down\n");
        return -1;
    }
    if (files.initrd_size)
        kboot_set_initrd(files.initrd, files.initrd_size);

    cpufreq_init();
    smp_start_secondaries();
    mitigations_perform();

    if (kboot_prepare_dt(files.devicetree)) {
        printf("bootmgr: could not prepare the device tree; storage is shut down\n");
        return -1;
    }
    printf("bootmgr: starting %s\n", id_arg ? id : "the default entry");
    return kboot_boot(kernel);
}

/*
 * Boots the default entry with no host, as a boot loader does at power-on.
 * On failure the reason is on the console, and the caller falls back to the
 * proxy with storage still up if it got that far, so a host can list the
 * entries and start another one.
 */
int bootmgr_autoboot(void)
{
    printf("bootmgr: autoboot: starting the default entry\n");
    if (!main_storage_init()) {
        printf("bootmgr: autoboot: main storage did not come up\n");
        return -1;
    }
    if (bootmgr_start(NULL, NULL, 0) == 0)
        return 0;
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

#endif
