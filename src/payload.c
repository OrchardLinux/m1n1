/* SPDX-License-Identifier: MIT */

#include "../build/build_cfg.h"
#include "../build/build_tag.h"

#include "payload.h"
#include "adt.h"
#include "assert.h"
#include "bootmgr.h"
#include "chainload.h"
#include "cpufreq.h"
#include "display.h"
#include "heapblock.h"
#include "kboot.h"
#include "mitigations.h"
#include "smp.h"
#include "utils.h"

#include "libfdt/libfdt.h"
#include "minilzlib/minlzma.h"
#include "tinf/tinf.h"

// Kernels must be 2MB aligned
#define KERNEL_ALIGN (2 << 20)

static const u8 gz_magic[] = {0x1f, 0x8b};
static const u8 xz_magic[] = {0xfd, '7', 'z', 'X', 'Z', 0x00};
static const u8 fdt_magic[] = {0xd0, 0x0d, 0xfe, 0xed};
#ifdef __arm__
static const u8 kernel_magic[] = {0x18, 0x28, 0x6f, 0x01}; // a zImage
#define KERNEL_MAGIC_OFFSET 0x24
#else
static const u8 kernel_magic[] = {'A', 'R', 'M', 0x64}; // at 0x38
#define KERNEL_MAGIC_OFFSET 0x38
#endif
static const u8 cpio_magic[] = {'0', '7', '0', '7', '0'};        // '1' or '2' next
static const u8 img4_magic[] = {0x16, 0x04, 'I', 'M', 'G', '4'}; // IA5String 'IMG4'
static const u8 sig_magic[] = {'m', '1', 'n', '1', '_', 's', 'i', 'g'};
static const u8 initramfs_magic[] = {
    'm', '1', 'n', '1', '_', 'i', 'n',
    'i', 't', 'r', 'a', 'm', 'f', 's'}; // followed by size as little endian uint32_t
static const u8 empty[] = {0, 0, 0, 0};

// custom logo is RGBA with 256x256 retina logo followed by half resolution
/*
 * A boot splash (orchard's format: "OSPL", width and height as little-endian
 * u32, then the pixels as b, g, r, 0). In place of a custom logo, it lets a
 * distribution choose the size of the picture drawn while it loads.
 */
static const u8 splash_magic[] = {'O', 'S', 'P', 'L'};
#define SPLASH_MAX_SIDE 4096

static const u8 custom_logo_magic[] = {'m', '1', 'n', '1', '_', 'l', 'o', 'g',
                                       'o', '_', '2', '5', '6', '1', '2', '8'};
#define CUSTOM_LOGO_SIZE (4 * ((256 * 256) + (128 * 128)))

static char expect_compatible[256];
static struct kernel_header *kernel = NULL;
static void *fdt = NULL;
static char *chainload_spec = NULL;

static void *load_one_payload(void *start, size_t size);

static void finalize_uncompression(void *dest, size_t dest_len)
{
    // Actually reserve the space. malloc is safe after this, but...
    assert(dest == heapblock_alloc_aligned(dest_len, KERNEL_ALIGN));

    void *end = ((u8 *)dest) + dest_len;
    void *next = load_one_payload(dest, dest_len);
    assert(!next || next >= dest);

    // If the payload needs padding, we need to reserve more, so it better have not used
    // malloc either.
    if (next > end) {
        // Explicitly *un*aligned or it'll fail this assert, since 64b alignment is the default
        assert(end == heapblock_alloc_aligned((u8 *)next - (u8 *)end, 1));
    }
}

static void *decompress_gz(void *p, size_t size)
{
    unsigned int source_len = size, dest_len = 1 << 30; // 1 GiB should be enough hopefully

    // Start at the end of the heap area, no allocation yet. The following code must not use
    // malloc or heapblock, until finalize_uncompression is called.
    void *dest = heapblock_alloc_aligned(0, KERNEL_ALIGN);

    printf("Uncompressing... ");
    int ret = tinf_gzip_uncompress(dest, &dest_len, p, &source_len);

    if (ret != TINF_OK) {
        printf("Error %d\n", ret);
        return NULL;
    }

    printf("%d bytes uncompressed to %d bytes\n", source_len, dest_len);

    finalize_uncompression(dest, dest_len);

    return ((u8 *)p) + source_len;
}

static void *decompress_xz(void *p, size_t size)
{
    uint32_t source_len = size, dest_len = 1 << 30; // 1 GiB should be enough hopefully

    // Start at the end of the heap area, no allocation yet. The following code must not use
    // malloc or heapblock, until finalize_uncompression is called.
    void *dest = heapblock_alloc_aligned(0, KERNEL_ALIGN);

    printf("Uncompressing... ");
    int ret = XzDecode(p, &source_len, dest, &dest_len);

    if (!ret) {
        printf("XZ decode failed\n");
        return NULL;
    }

    printf("%d bytes uncompressed to %d bytes\n", source_len, dest_len);

    finalize_uncompression(dest, dest_len);

    return ((u8 *)p) + source_len;
}

static void *load_fdt(void *p, size_t size)
{
    if (fdt_node_check_compatible(p, 0, expect_compatible) == 0) {
        printf("Found a devicetree for %s at %p\n", expect_compatible, p);
        fdt = p;
    }
    assert(!size || size == fdt_totalsize(p));
    return ((u8 *)p) + fdt_totalsize(p);
}

static void *load_cpio(void *p, size_t size)
{
    if (!size) {
        // We could handle this, but who uses uncompressed initramfs?
        printf("Uncompressed cpio archives not supported\n");
        return NULL;
    }

    kboot_set_initrd(p, size);
    return ((u8 *)p) + size;
}

#ifdef __arm__
/*
 * A zImage says where it ends. It is entered where it lies, so it gets a
 * word-aligned place of its own, with zeros behind it: a kernel built to
 * accept an appended device tree looks there for one.
 */
static void *load_kernel(void *p, size_t size)
{
    u32 start, end;

    UNUSED(size);
    memcpy(&start, (u8 *)p + 0x28, 4);
    memcpy(&end, (u8 *)p + 0x2c, 4);

    u32 length = end - start;
    u8 *copy = heapblock_alloc_aligned(length + 8, SZ_4K);
    memcpy(copy, p, length);
    memset(copy + length, 0, 8);
    kernel = (void *)copy;
    return ((u8 *)p) + length;
}
#else
static void *load_kernel(void *p, size_t size)
{
    kernel = p;

    assert(size <= kernel->image_size);

    // If this is an in-line kernel, it's probably not aligned, so we need to make a copy
    if (((u64)kernel) & (KERNEL_ALIGN - 1)) {
        void *new_addr = heapblock_alloc_aligned(kernel->image_size, KERNEL_ALIGN);
        memcpy(new_addr, kernel, size ? size : kernel->image_size);
        kernel = new_addr;
    }

    /*
     * Kernel blobs unfortunately do not have an accurate file size header, so
     * this will fail for in-line payloads. However, conversely, this is required for
     * compressed payloads, in order to allocate padding that the kernel needs, which will be
     * beyond the end of the compressed data. So if we know the input size, tell the caller
     * about the true image size; otherwise don't.
     */
    if (size) {
        return ((u8 *)p) + kernel->image_size;
    } else {
        return NULL;
    }
}
#endif

#define MAX_VAR_NAME 64
#define MAX_VAR_SIZE 1024

#define IS_VAR(x) !strncmp((char *)*p, x, strlen(x))

#define MAX_CHOSEN_VARS 16

#ifdef CHAINLOADING
static size_t chosen_cnt = 1;
static char *chosen[MAX_CHOSEN_VARS] = {
    "chosen.asahi,m1n1-stage1-version=" BUILD_TAG,
};
#else
static size_t chosen_cnt = 0;
static char *chosen[MAX_CHOSEN_VARS];
#endif

static bool enable_tso = false;
static bool autoboot = false;

static bool check_var(u8 **p)
{
    char *val = memchr(*p, '=', strnlen((char *)*p, MAX_VAR_NAME + 1));
    if (!val)
        return false;

    val++;

    char *end = memchr(val, '\n', strnlen(val, MAX_VAR_SIZE + 1));
    if (!end)
        return false;

    *end = 0;
    printf("Found a variable at %p: %s\n", *p, (char *)*p);

    if (IS_VAR("chosen.")) {
        if (chosen_cnt >= MAX_CHOSEN_VARS)
            printf("Too many chosen vars, ignoring %s\n", *p);
        else
            chosen[chosen_cnt++] = (char *)*p;
    } else if (IS_VAR("chainload=")) {
        chainload_spec = val;
    } else if (IS_VAR("display=")) {
        display_configure(val);
    } else if (IS_VAR("mitigations=")) {
        mitigations_configure(val);
    } else if (IS_VAR("tso=")) {
        enable_tso = val[0] == '1';
    } else if (IS_VAR("autoboot=")) {
        autoboot = val[0] == '1';
    } else if (IS_VAR("notch=")) {
        kboot_show_notch(strcmp(val, "hide") != 0);
    } else {
        printf("Unknown variable %s\n", *p);
    }

    *p = (u8 *)(end + 1);
    return true;
}

static void *load_one_payload(void *start, size_t size)
{
    u8 *p = start;

    if (!start)
        return NULL;

    if (!memcmp(p, gz_magic, sizeof gz_magic)) {
        printf("Found a gzip compressed payload at %p\n", p);
        return decompress_gz(p, size);
    } else if (!memcmp(p, xz_magic, sizeof xz_magic)) {
        printf("Found an XZ compressed payload at %p\n", p);
        return decompress_xz(p, size);
    } else if (!memcmp(p, fdt_magic, sizeof fdt_magic)) {
        return load_fdt(p, size);
    } else if (!memcmp(p, cpio_magic, sizeof cpio_magic)) {
        printf("Found a cpio initramfs at %p\n", p);
        return load_cpio(p, size);
    } else if (!memcmp(p + KERNEL_MAGIC_OFFSET, kernel_magic, sizeof kernel_magic)) {
        printf("Found a kernel at %p\n", p);
        return load_kernel(p, size);
    } else if (!memcmp(p, sig_magic, sizeof sig_magic)) {
        u32 size;
        memcpy(&size, p + 8, 4);

        printf("Found a m1n1 signature at %p, skipping 0x%x bytes\n", p, size);
        return p + size;
    } else if (!memcmp(p, initramfs_magic, sizeof(initramfs_magic))) {
        u32 size;
        memcpy(&size, p + sizeof(initramfs_magic), 4);
        printf("Found a m1n1 initramfs payload at %p, 0x%x bytes\n", p, size);
        p += sizeof(initramfs_magic) + 4;
        return load_cpio(p, size);
    } else if (!memcmp(p, splash_magic, sizeof(splash_magic))) {
        u32 w, h;
        memcpy(&w, p + 4, 4);
        memcpy(&h, p + 8, 4);
        printf("Found a boot splash payload at %p (%ux%u), skipping it\n", p, w, h);
        return p + 12 + (size_t)w * h * 4;
    } else if (!memcmp(p, custom_logo_magic, sizeof(custom_logo_magic))) {
        printf("Found a m1n1 custom logo payload at %p, skipping 0x%lx bytes\n", p,
               (u64)(sizeof(custom_logo_magic) + CUSTOM_LOGO_SIZE));
        return p + sizeof(custom_logo_magic) + CUSTOM_LOGO_SIZE;
    } else if (check_var(&p)) {
        return p;
    } else if (!memcmp(p, empty, sizeof empty) ||
               !memcmp(p + 0x05, img4_magic, sizeof img4_magic)) { // SEPFW after m1n1
        printf("No more payloads at %p\n", p);
        return NULL;
    } else {
        printf("Unknown payload at %p (magic: %02x%02x%02x%02x)\n", p, p[0], p[1], p[2], p[3]);
        return NULL;
    }
}

#ifndef __arm__
void do_enable_tso(void)
{
    u64 actlr = mrs(ACTLR_EL1);
    actlr |= BIT(1); // Enable TSO
    msr(ACTLR_EL1, actlr);
}
#endif

bool payload_logo(void **custom_128, void **custom_256)
{
    void *p = _payload_start;

    *custom_128 = NULL;
    *custom_256 = NULL;

    if (!memcmp(p, custom_logo_magic, sizeof(custom_logo_magic))) {
        void *data = p + sizeof(custom_logo_magic);
        printf("Found a m1n1 custom logo payload at %p\n", p);
        *custom_256 = data;
        *custom_128 = data + 4 * 256 * 256;

        return true;
    }

    return false;
}

/*
 * The boot splash at the start of the payload, if there is one, as pixels
 * in the logo's byte order (r, g, b, 0): converted in place, once.
 */
bool payload_splash(u32 **pixels, u32 *width, u32 *height)
{
    static bool converted;
    u8 *p = _payload_start;
    u32 w, h;

    if (memcmp(p, splash_magic, sizeof(splash_magic)))
        return false;
    memcpy(&w, p + 4, 4);
    memcpy(&h, p + 8, 4);
    if (!w || !h || w > SPLASH_MAX_SIDE || h > SPLASH_MAX_SIDE) {
        printf("Ignoring a boot splash of %ux%u\n", w, h);
        return false;
    }

    u8 *px = p + 12;
    if (!converted) {
        for (size_t i = 0; i < (size_t)w * h; i++) {
            u8 b = px[i * 4];
            px[i * 4] = px[i * 4 + 2];
            px[i * 4 + 2] = b;
        }
        converted = true;
    }
    printf("Found a boot splash payload at %p (%ux%u)\n", p, w, h);
    *pixels = (u32 *)px;
    *width = w;
    *height = h;
    return true;
}

int payload_run(void)
{
    const char *target = adt_getprop(adt, 0, "target-type", NULL);
#ifdef __arm__
    /* Some 32-bit ADTs (such as iPhone 5 / N42) omit target-type; their board
     * name ("N42AP") is the first string of compatible while model is "iPhone5,2". */
    if (!target)
        target = adt_getprop(adt, 0, "compatible", NULL);
    if (!target)
        target = adt_getprop(adt, 0, "model", NULL);
#endif
    if (target) {
        strcpy(expect_compatible, "apple,");
        char *p = expect_compatible + strlen(expect_compatible);
        while (*target && p != expect_compatible + sizeof(expect_compatible) - 1) {
            *p++ = tolower(*target++);
        }
#ifdef __arm__
        /* The 32-bit trees name a board as iBoot does, with "ap" behind the target type. */
        size_t len = p - expect_compatible;
        if ((len < 2 || p[-2] != 'a' || p[-1] != 'p') &&
            p + 2 < expect_compatible + sizeof(expect_compatible)) {
            *p++ = 'a';
            *p++ = 'p';
        }
#endif
        *p = 0;
        printf("Devicetree compatible value: %s\n", expect_compatible);
    } else {
        printf("Cannot find target type! %p %p\n", target, adt);
        return -1;
    }

    void *p = _payload_start;

    while (p)
        p = load_one_payload(p, 0);

#ifdef __arm__
    /*
     * What does not fit into the image iBoot loads as its kernel can come as
     * iBoot's ramdisk instead: the same payloads, where the Apple device
     * tree says iBoot put it.
     */
    int memory_map = adt_path_offset(adt, "/chosen/memory-map");
    u32 ramdisk[2];
    if (memory_map >= 0 && ADT_GETPROP_ARRAY(adt, memory_map, "RAMDisk", ramdisk) >= 0 &&
        ramdisk[0] && ramdisk[1]) {
        printf("Checking the ramdisk at 0x%x (0x%x bytes) for payloads...\n", ramdisk[0],
               ramdisk[1]);
        p = (void *)ramdisk[0];
        while (p)
            p = load_one_payload(p, 0);
    }
#endif

    if (chainload_spec) {
        return chainload_load(chainload_spec, chosen, chosen_cnt);
    }

    /* No kernel given: boot the default Boot Loader Specification entry from main storage. */
    if (autoboot && !kernel && !fdt)
        return bootmgr_autoboot();

    if (kernel && fdt) {
        cpufreq_init();
        smp_start_secondaries();
        mitigations_perform();
#ifndef __arm__
        if (enable_tso) {

            do_enable_tso();
            for (int i = 0; i < MAX_CPUS; i++) {
                if (i == boot_cpu_idx)
                    continue;
                if (smp_is_alive(i)) {
                    smp_call0(i, do_enable_tso);
                    smp_wait(i);
                }
            }
            kboot_set_chosen("apple,tso", "");
        }
#endif

        for (size_t i = 0; i < chosen_cnt; i++) {
            char *val = memchr(chosen[i], '=', MAX_VAR_NAME + 1);
            char var[MAX_VAR_NAME + 1];

            assert(val);
            memcpy(var, chosen[i], val - chosen[i]);
            var[val - chosen[i]] = 0; // Terminate var name
            if (kboot_set_chosen(var + 7, val + 1) < 0)
                printf("Failed to kboot set %s='%s'\n", chosen[i], val);
        }

        if (kboot_prepare_dt(fdt)) {
            printf("Failed to prepare FDT!\n");
            return -1;
        }

        return kboot_boot(kernel);
    } else if (kernel && !fdt) {
        printf("ERROR: Kernel found but no devicetree for %s available.\n", expect_compatible);
    } else if (!kernel && fdt) {
        printf("ERROR: Devicetree found but no kernel.\n");
    }

    return -1;
}
