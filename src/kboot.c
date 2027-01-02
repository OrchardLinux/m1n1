/* SPDX-License-Identifier: MIT */

#include <stdint.h>

#include "kboot.h"
#include "adt.h"
#include "akf_fw.h"
#include "apcie_nvme.h"
#include "assert.h"
#include "clk.h"
#include "dapf.h"
#include "devicetree.h"
#include "display.h"
#include "exception.h"
#include "firmware.h"
#include "iodev.h"
#include "isp.h"
#include "kboot_atc.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "pcie.h"
#include "pmgr.h"
#include "sep.h"
#include "sio.h"
#include "smc.h"
#include "smp.h"
#include "tunables.h"
#include "types.h"
#include "usb.h"
#include "utils.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"

#define MAX_CHOSEN_PARAMS 16
#define MAX_UBOOT_CONFIGS 4

#define MAX_ATC_DEVS 8
#define MAX_CIO_DEVS 8

#define MAX_DISP_MAPPINGS 8

#define MAX_MEM_REGIONS 32

static void *dt = NULL;
static int dt_bufsize = 0;
static void *initrd_start = NULL;
static size_t initrd_size = 0;
static char *chosen_params[MAX_CHOSEN_PARAMS][2];
static char *uboot_config[MAX_UBOOT_CONFIGS][2];

extern const char *const m1n1_version;

int dt_set_gpu(void *dt);

#define DT_ALIGN 16384

#define bail(...)                                                                                  \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        return -1;                                                                                 \
    } while (0)

#define bail_cleanup(...)                                                                          \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        ret = -1;                                                                                  \
        goto err;                                                                                  \
    } while (0)

// Hand the whole panel, notch included, to the kernel by default: the desktop
// keeps its bar and windows clear of the notch from the board's screen data.
// A payload variable notch=hide, or building with -DSHOW_NOTCH=0, moves the
// framebuffer below the notch instead.
#ifndef SHOW_NOTCH
#define SHOW_NOTCH 1
#endif
static bool show_notch = SHOW_NOTCH;

void kboot_show_notch(bool show)
{
    show_notch = show;
}

void get_notchless_fb(u64 *fb_base, u64 *fb_height)
{
    *fb_base = cur_boot_args.video.base;
    *fb_height = cur_boot_args.video.height;

    if (show_notch) {
        printf("FDT: Showing the notch: framebuffer is the whole panel\n");
        return;
    }

    int node = adt_path_offset(adt, "/product");

    if (node < 0) {
        printf("FDT: /product node not found\n");
        return;
    }

    u32 val;

    if ((ADT_GETPROP(adt, node, "partially-occluded-display", &val) < 0 || !val) &&
        (chip_id != T8015 || (board_id != 0x6 && board_id != 0xe))) {
        printf("FDT: No notch detected\n");
        return;
    }

    u64 hfrac = cur_boot_args.video.height * 16 / cur_boot_args.video.width;
    u64 new_height = cur_boot_args.video.width * hfrac / 16;
    if (chip_id == T8015 && (board_id == 0x6 || board_id == 0xe))
        new_height = 2346;

    if (new_height == cur_boot_args.video.height) {
        printf("FDT: Notch detected, but display aspect is already 16:%lu?\n", hfrac);
        return;
    }

    u64 offset = cur_boot_args.video.height - new_height;

    printf("display: Hiding notch, %lux%lu -> %lux%lu (+%lu, 16:%lu)\n", cur_boot_args.video.width,
           cur_boot_args.video.height, cur_boot_args.video.width, new_height, offset, hfrac);

    *fb_base += cur_boot_args.video.stride * offset;
    *fb_height = new_height;
}

static int dt_set_rng_seed_sep(int node)
{
    u64 kaslr_seed;
    uint8_t rng_seed[128]; // same size used by Linux for kexec

    if (!(sep_get_capabilities() & SEP_CAPABILITY_GETRAND))
        return -1;

    if (sep_get_random(&kaslr_seed, sizeof(kaslr_seed)) != sizeof(kaslr_seed))
        bail("SEP: couldn't get enough random bytes for KASLR seed\n");
    if (sep_get_random(rng_seed, sizeof(rng_seed)) != sizeof(rng_seed))
        bail("SEP: couldn't get enough random bytes for RNG seed\n");

    if (fdt_setprop_u64(dt, node, "kaslr-seed", kaslr_seed))
        bail("FDT: couldn't set kaslr-seed\n");
    if (fdt_setprop(dt, node, "rng-seed", rng_seed, sizeof(rng_seed)))
        bail("FDT: couldn't set rng-seed\n");

    printf("FDT: Passing %ld bytes of KASLR seed and %ld bytes of random seed\n",
           sizeof(kaslr_seed), sizeof(rng_seed));

    return 0;
}

static int dt_set_rng_seed_adt(int node)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    const uint8_t *random_seed;
    u32 seed_length;

    random_seed = adt_getprop(adt, anode, "random-seed", &seed_length);
    if (random_seed) {
        printf("ADT: %d bytes of random seed available\n", seed_length);

        if (seed_length >= sizeof(u64)) {
            u64 kaslr_seed;

            memcpy(&kaslr_seed, random_seed, sizeof(kaslr_seed));

            // Ideally we would throw away the kaslr_seed part of random_seed
            // and avoid reusing it. However, Linux wants 64 bytes of bootloader
            // random seed to consider its CRNG initialized, which is exactly
            // how much iBoot gives us. This probably doesn't matter, since
            // that entropy is going to get shuffled together and Linux makes
            // sure to clear the FDT randomness after using it anyway, but just
            // in case let's mix in a few bits from our own KASLR base to make
            // kaslr_seed unique.

            kaslr_seed ^= (u64)cur_boot_args.virt_base;

            if (fdt_setprop_u64(dt, node, "kaslr-seed", kaslr_seed))
                bail("FDT: couldn't set kaslr-seed\n");

            printf("FDT: KASLR seed initialized\n");
        } else {
            printf("ADT: not enough random data for kaslr-seed\n");
        }

        if (seed_length) {
            if (fdt_setprop(dt, node, "rng-seed", random_seed, seed_length))
                bail("FDT: couldn't set rng-seed\n");

            printf("FDT: Passing %d bytes of random seed\n", seed_length);
        }
    } else {
        printf("ADT: no random-seed available!\n");
    }

    return 0;
}

/*
 * A devicetree whose display driver can give the framebuffer back to the system names a disabled
 * reserved-memory node for it in memory-region. Fill that in: dt_set_memory() then adds it to the
 * RAM map, where it stays reserved until the driver frees it. For any other kernel the framebuffer
 * stays outside of RAM, which it could not map otherwise.
 */
static int dt_set_fb_region(int fb, u64 base, u64 size)
{
    int len;
    const fdt32_t *phandle = fdt_getprop(dt, fb, "memory-region", &len);
    if (!phandle || len != sizeof(*phandle))
        return 0;

    int node = fdt_node_offset_by_phandle(dt, fdt32_ld(phandle));
    if (node < 0)
        bail("FDT: framebuffer memory-region not found\n");

    if (base & (get_page_size() - 1)) {
        printf("FDT: framebuffer is not page-aligned, keeping it out of RAM\n");
        return 0;
    }

    fdt64_t reg[2] = {cpu_to_fdt64(base), cpu_to_fdt64(ALIGN_UP(size, get_page_size()))};
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)))
        bail("FDT: couldn't set framebuffer memory-region\n");

    fdt_delprop(dt, node, "status"); // may fail if it does not exist

    return 0;
}

static int dt_set_fb(void)
{
    if (!cur_boot_args.video.base) {
        printf("FDT: Framebuffer unavailable, skipping framebuffer initialization");
        return 0;
    }

    int fb = fdt_path_offset(dt, "/chosen/framebuffer");

    if (fb < 0) {
        printf("FDT: No framebuffer found\n");
        return 0;
    }

    u64 fb_base, fb_height;
    get_notchless_fb(&fb_base, &fb_height);
    u64 fb_size = cur_boot_args.video.stride * fb_height;
    u64 fbreg[2] = {cpu_to_fdt64(fb_base), cpu_to_fdt64(fb_size)};
    char fbname[32];

    snprintf(fbname, sizeof(fbname), "framebuffer@%lx", fb_base);

    if (fdt_setprop(dt, fb, "reg", fbreg, sizeof(fbreg)))
        bail("FDT: couldn't set framebuffer.reg property\n");

    if (fdt_set_name(dt, fb, fbname))
        bail("FDT: couldn't set framebuffer name\n");

    if (fdt_setprop_u32(dt, fb, "width", cur_boot_args.video.width))
        bail("FDT: couldn't set framebuffer width\n");

    if (fdt_setprop_u32(dt, fb, "height", fb_height))
        bail("FDT: couldn't set framebuffer height\n");

    if (fdt_setprop_u32(dt, fb, "stride", cur_boot_args.video.stride))
        bail("FDT: couldn't set framebuffer stride\n");

    const char *format = NULL;

    switch (cur_boot_args.video.depth & 0xff) {
        case 32:
            format = "x8r8g8b8";
            break;
        case 30:
            format = "x2r10g10b10";
            break;
        case 16:
            format = "r5g6b5";
            break;
        default:
            printf("FDT: unsupported fb depth %lu, not enabling\n", cur_boot_args.video.depth);
            return 0; // Do not error out, but don't set the FB
    }

    if (fdt_setprop_string(dt, fb, "format", format))
        bail("FDT: couldn't set framebuffer format\n");

    fdt_delprop(dt, fb, "status"); // may fail if it does not exist

    printf("FDT: %s base 0x%lx size 0x%lx\n", fbname, fb_base, fb_size);

    // Without a memory-region we do not need to reserve the framebuffer, as it will be excluded
    // from the usable RAM range already.
    if (dt_set_fb_region(fb, fb_base, fb_size))
        return -1;

    // save notch height in the dcp node if present
    if (cur_boot_args.video.height - fb_height) {
        int dcp = fdt_path_offset(dt, "dcp");
        if (dcp >= 0)
            if (fdt_appendprop_u32(dt, dcp, "apple,notch-height",
                                   cur_boot_args.video.height - fb_height))
                printf("FDT: couldn't set apple,notch-height\n");
    }

    return 0;
}

static int dt_set_chosen(void)
{

    int node = fdt_path_offset(dt, "/chosen");
    if (node < 0)
        bail("FDT: /chosen node not found in devtree\n");

    for (int i = 0; i < MAX_CHOSEN_PARAMS; i++) {
        if (!chosen_params[i][0])
            break;

        const char *name = chosen_params[i][0];
        const char *value = chosen_params[i][1];
        if (fdt_setprop(dt, node, name, value, strlen(value) + 1) < 0)
            bail("FDT: couldn't set chosen.%s property\n", name);
        printf("FDT: %s = '%s'\n", name, value);
    }

    /*
     * Where the OS leaves its resume entry for a wake from suspend to RAM
     * (startup.c). m1n1 runs identity mapped, so this is the physical address.
     */
    extern volatile u64 m1n1_resume_entry;
    if (fdt_setprop_u64(dt, node, "apple,m1n1-resume", (u64)&m1n1_resume_entry))
        bail("FDT: couldn't set chosen.apple,m1n1-resume property\n");

    if (initrd_start && initrd_size) {
        if (fdt_setprop_u64(dt, node, "linux,initrd-start", (u64)initrd_start))
            bail("FDT: couldn't set chosen.linux,initrd-start property\n");

        u64 end = ((u64)initrd_start) + initrd_size;
        if (fdt_setprop_u64(dt, node, "linux,initrd-end", end))
            bail("FDT: couldn't set chosen.linux,initrd-end property\n");

        if (fdt_add_mem_rsv(dt, (u64)initrd_start, initrd_size))
            bail("FDT: couldn't add reservation for the initrd\n");

        printf("FDT: initrd at %p size 0x%lx\n", initrd_start, initrd_size);
    }

    if (dt_set_fb())
        return -1;

    node = fdt_path_offset(dt, "/chosen");
    if (node < 0)
        bail("FDT: /chosen node not found in devtree\n");

    if (is_mac) {
        if (fdt_setprop(dt, node, "asahi,iboot1-version", system_firmware.iboot,
                        strlen(system_firmware.iboot) + 1))
            bail("FDT: couldn't set asahi,iboot1-version\n");

        if (fdt_setprop(dt, node, "asahi,system-fw-version", system_firmware.string,
                        strlen(system_firmware.string) + 1))
            bail("FDT: couldn't set asahi,system-fw-version\n");
    }

    if (fdt_setprop(dt, node, "asahi,iboot2-version", os_firmware.iboot,
                    strlen(os_firmware.iboot) + 1))
        bail("FDT: couldn't set asahi,iboot2-version\n");

    if (fdt_setprop(dt, node, "asahi,os-fw-version", os_firmware.string,
                    strlen(os_firmware.string) + 1))
        bail("FDT: couldn't set asahi,os-fw-version\n");

    if (fdt_setprop(dt, node, "asahi,m1n1-stage2-version", m1n1_version, strlen(m1n1_version) + 1))
        bail("FDT: couldn't set asahi,m1n1-stage2-version\n");

    if (dt_set_rng_seed_sep(node))
        return dt_set_rng_seed_adt(node);

    return 0;
}

static int dt_set_uboot_config(void)
{
    // return without modifying dt if no params are set
    if (!uboot_config[0][0])
        return 0;

    int root = fdt_path_offset(dt, "/");
    if (root < 0)
        bail("FDT: root node not found in devtree\n");

    int node = fdt_add_subnode(dt, root, "config");
    if (node < 0)
        bail("FDT: could not add /config node\n");

    for (int i = 0; i < MAX_UBOOT_CONFIGS; i++) {
        if (!uboot_config[i][0])
            break;

        const char *name = uboot_config[i][0];
        const char *value = uboot_config[i][1];
        if (fdt_setprop(dt, node, name, value, strlen(value) + 1) < 0)
            bail("FDT: couldn't set config.%s property\n", name);
        printf("FDT: /config/%s = '%s'\n", name, value);
    }

    return 0;
}

/*
 * The ANS2 NVMe controller on A9-A11 uses a host memory buffer that iBoot
 * already carved out. Publish it when the device tree asks for it.
 */
static int dt_set_nvme_hmb(void)
{
    u64 region[2];
    fdt64_t reg[2];
    int node = fdt_path_offset(dt, "/reserved-memory/nvme-hmb");
    if (node < 0)
        node = fdt_path_offset(dt, "nvme-hmb");
    if (node < 0)
        return 0;
    int adt_node = adt_path_offset(adt, "/arm-io/nvme-mmu0");
    if (adt_node < 0)
        bail("ADT: /arm-io/nvme-mmu0 not found\n");
    if (ADT_GETPROP_ARRAY(adt, adt_node, "sart-region", region) < 0 || !region[0] || !region[1] ||
        (region[0] & 0xfffff) || (region[1] & 0xfffff) || region[0] + region[1] < region[0])
        bail("ADT: invalid NVMe HMB region\n");
    fdt64_st(&reg[0], region[0]);
    fdt64_st(&reg[1], region[1]);
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)))
        bail("FDT: failed to set NVMe HMB region\n");
    printf("FDT: NVMe HMB at 0x%lx size 0x%lx\n", region[0], region[1]);
    /* Linux starts the controller itself; it must boot from its own flash */
    apcie_nvme_release_boot_from_host();
    return 0;
}

static int dt_set_memory(void)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    u64 dram_base = 0, dram_size = 0;

    // iOS 12 and below seems to be missing a bunch of stuff...
    if (ADT_GETPROP(adt, anode, "dram-base", &dram_base) < 0) {
        printf("ADT: Failed to get dram-base\n");
        dram_base = 0x800000000;
    }

    if (ADT_GETPROP(adt, anode, "dram-size", &dram_size) < 0) {
        printf("ADT: Failed to get dram-size\n");
        dram_size = mem_size_actual;
    }

    // Tell the kernel our usable memory range. We cannot declare all of DRAM, and just reserve the
    // bottom and top, because the kernel would still map it (and just not use it), which breaks
    // ioremap (e.g. simplefb).

    u64 dram_min = cur_boot_args.phys_base;
    u64 dram_max = cur_boot_args.phys_base + cur_boot_args.mem_size;

    printf("FDT: DRAM at 0x%lx size 0x%lx\n", dram_base, dram_size);
    printf("FDT: Usable memory is 0x%lx..0x%lx (0x%lx)\n", dram_min, dram_max, dram_max - dram_min);

    struct {
        fdt64_t start;
        fdt64_t size;
    } memreg[MAX_MEM_REGIONS] = {{cpu_to_fdt64(dram_min), cpu_to_fdt64(dram_max - dram_min)}};
    int num_regions = 1;

    int resv_node = fdt_path_offset(dt, "/reserved-memory");
    if (resv_node < 0) {
        printf("FDT: '/reserved-memory' not found\n");
    } else {
        int node;

        /* Find all reserved memory nodes */
        fdt_for_each_subnode(node, dt, resv_node)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            const char *status = fdt_getprop(dt, node, "status", NULL);
            if (status && !strcmp(status, "disabled"))
                continue;

            if (fdt_getprop(dt, node, "no-map", NULL))
                continue;

            const fdt64_t *reg = fdt_getprop(dt, node, "reg", NULL);
            if (!reg)
                continue;

            u64 resv_start = fdt64_to_cpu(reg[0]);
            u64 resv_len = fdt64_to_cpu(reg[1]);
            u64 resv_end = resv_start + resv_len;

            if (resv_start < dram_min) {
                if (resv_end > dram_min) {
                    bail("FDT: reserved-memory node %s intersects start of RAM (%lx..%lx "
                         "%lx..%lx)\n",
                         name, resv_start, resv_end, dram_min, dram_max);
                }
            } else if (resv_end > dram_max) {
                if (resv_start < dram_max) {
                    bail("FDT: reserved-memory node %s intersects end of RAM (%lx..%lx %lx..%lx)\n",
                         name, resv_start, resv_end, dram_min, dram_max);
                }
            } else {
                continue;
            }

            if ((resv_start | resv_len) & (get_page_size() - 1)) {
                bail("FDT: reserved-memory node %s not page-aligned, ignoring (%lx..%lx)\n", name,
                     resv_start, resv_end);
                continue;
            }

            printf("FDT: Adding reserved-memory node %s (%lx..%lx) to RAM map\n", name, resv_start,
                   resv_end);

            if (num_regions >= MAX_MEM_REGIONS) {
                bail("FDT: Out of memory regions for reserved-memory\n");
            }

            memreg[num_regions].start = cpu_to_fdt64(resv_start);
            memreg[num_regions++].size = cpu_to_fdt64(resv_len);
        }
    }

    // Without a DCP nothing uses the part of /vram behind what the boot layer scans out (the
    // framebuffer and any further planes) but the panel's compensation data on the A11. iBoot sizes
    // /vram for several screens, and iOS hands the rest to its allocator as ordinary memory.
    u64 vram_base, vram_size, scanout_end, fb_size, bic_start, bic_end;
    if (!display_get_config() && !display_get_vram(&vram_base, &vram_size) &&
        !display_get_scanout_end(vram_base, vram_size, &scanout_end, &fb_size) &&
        !display_get_bic_range(vram_base, vram_size, &bic_start, &bic_end)) {
        u64 tail_start = ALIGN_UP(scanout_end, get_page_size());
        u64 tail_end = ALIGN_DOWN(vram_base + vram_size, get_page_size());
        u64 parts[2][2] = {{tail_start, tail_end}, {0, 0}};

        // Keep the resource handed to the display driver consistent with the
        // planes withheld from RAM. Leave cropped framebuffers alone.
        if (fb_size > cur_boot_args.video.stride * cur_boot_args.video.height) {
            int fb = fdt_path_offset(dt, "/chosen/framebuffer");
            int len;
            const fdt64_t *reg = fb < 0 ? NULL : fdt_getprop(dt, fb, "reg", &len);
            if (reg && len == 2 * sizeof(*reg) && fdt64_ld(reg) == vram_base &&
                fdt64_ld(reg + 1) == cur_boot_args.video.stride * cur_boot_args.video.height) {
                u64 expanded[2] = {cpu_to_fdt64(vram_base), cpu_to_fdt64(fb_size)};
                if (fdt_setprop_inplace(dt, fb, "reg", expanded, sizeof(expanded)))
                    bail("FDT: couldn't extend framebuffer over boot planes\n");
            }
        }

        // Leave out the pages the compensation data touches, splitting the tail around them
        if (bic_start < bic_end) {
            parts[0][1] = min(tail_end, ALIGN_DOWN(bic_start, get_page_size()));
            parts[1][0] = max(tail_start, ALIGN_UP(bic_end, get_page_size()));
            parts[1][1] = tail_end;
        }

        for (int i = 0; i < 2; i++) {
            u64 start = parts[i][0], end = parts[i][1];

            if (start >= end || (start < dram_max && end > dram_min))
                continue;

            printf("FDT: Adding unused video memory (%lx..%lx) to RAM map\n", start, end);

            if (num_regions >= MAX_MEM_REGIONS) {
                bail("FDT: Out of memory regions for video memory\n");
            }

            memreg[num_regions].start = cpu_to_fdt64(start);
            memreg[num_regions++].size = cpu_to_fdt64(end - start);
        }
    }

    int node = fdt_path_offset(dt, "/memory");
    if (node < 0)
        bail("FDT: /memory node not found in devtree\n");

    if (fdt_setprop(dt, node, "reg", memreg, sizeof(memreg[0]) * num_regions))
        bail("FDT: couldn't set memory.reg property\n");

    return 0;
}

static int dt_set_serial_number(void)
{

    int fdt_root = fdt_path_offset(dt, "/");
    int adt_root = adt_path_offset(adt, "/");

    if (fdt_root < 0)
        bail("FDT: could not open a handle to FDT root.\n");
    if (adt_root < 0)
        bail("ADT: could not open a handle to ADT root.\n");

    u32 sn_len;
    const char *serial_number = adt_getprop(adt, adt_root, "serial-number", &sn_len);
    if (fdt_setprop_string(dt, fdt_root, "serial-number", serial_number))
        bail("FDT: unable to set device serial number!\n");
    printf("FDT: reporting device serial number: %s\n", serial_number);

    return 0;
}

static int dt_set_smbios(void)
{
    int fdt_root = fdt_path_offset(dt, "/");
    int adt_root = adt_path_offset(adt, "/");
    int len, node, smbios_node;

    if (fdt_root < 0)
        bail("FDT: could not open a handle to FDT root.\n");
    if (adt_root < 0)
        bail("ADT: could not open a handle to ADT root.\n");

    node = fdt_add_subnode(dt, fdt_root, "smbios");
    if (node < 0)
        bail("FDT: failed to add node 'smbios' to  '/'\n");
    fdt_setprop_string(dt, node, "compatible", "u-boot,sysinfo-smbios");

    smbios_node = fdt_add_subnode(dt, node, "smbios");
    if (smbios_node < 0)
        bail("FDT: failed to add node 'smbios' to  '/smbios'\n");

    node = fdt_add_subnode(dt, smbios_node, "system");
    if (node < 0)
        bail("FDT: failed to add node 'system' to  '/smbios'\n");

    const char *manuf = adt_getprop(adt, adt_root, "manufacturer", NULL);
    if (!manuf)
        bail("ADT: failed to get manufacturer property\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    const char *model = adt_getprop(adt, adt_root, "model", NULL);
    if (!model)
        bail("ADT: failed to get model property\n");
    fdt_setprop_string(dt, node, "product", model);
    const char *serial = adt_getprop(adt, adt_root, "serial-number", NULL);
    if (!serial)
        bail("ADT: failed to get serial-number property\n");
    fdt_setprop_string(dt, node, "serial", serial);

    node = fdt_add_subnode(dt, smbios_node, "baseboard");
    if (node < 0)
        bail("FDT: failed to add node 'baseboard' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    const char *target_type = adt_getprop(adt, 0, "target-type", NULL);
    if (!target_type)
        bail("ADT: failed to get target-type property\n");
    fdt_setprop_string(dt, node, "product", target_type);

    node = fdt_add_subnode(dt, smbios_node, "chassis");
    if (node < 0)
        bail("FDT: failed to add node 'chassis' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    u32 enclosure = 0x02;
    const char *chassis_type = fdt_getprop(dt, fdt_root, "chassis-type", &len);
    if (chassis_type) {
        if (!strcmp(chassis_type, "desktop"))
            enclosure = 0x03;
        else if (!strcmp(chassis_type, "laptop"))
            enclosure = 0x09;
        else if (!strcmp(chassis_type, "all-in-one"))
            enclosure = 0x0d;
        else if (!strcmp(chassis_type, "server"))
            enclosure = 0x11;
    }
    fdt_setprop_u32(dt, node, "chassis-type", enclosure);

    return 0;
}

static int dt_set_cpus(void)
{
    int ret = 0;

    int cpus = fdt_path_offset(dt, "/cpus");
    if (cpus < 0)
        bail("FDT: /cpus node not found in devtree\n");

    uint32_t *pruned_phandles = calloc(MAX_CPUS, sizeof(uint32_t));
    size_t pruned = 0;
    if (!pruned_phandles)
        bail("FDT: out of memory\n");

    /* Prune CPU nodes */
    int node, cpu = 0;
    for (node = fdt_first_subnode(dt, cpus); node >= 0;) {
        const char *name = fdt_get_name(dt, node, NULL);
        if (strncmp(name, "cpu@", 4))
            goto next_node;

        if (cpu > MAX_CPUS)
            bail_cleanup("Maximum number of CPUs exceeded, consider increasing MAX_CPUS\n");

        const fdt64_t *prop = fdt_getprop(dt, node, "reg", NULL);
        if (!prop)
            bail_cleanup("FDT: failed to get reg property of CPU\n");

        u64 dt_mpidr = fdt64_ld(prop);

        if (dt_mpidr == (mrs(MPIDR_EL1) & 0xFFFFFF))
            goto next_cpu;

        if (!smp_is_alive(cpu)) {
            printf("FDT: CPU %d is not alive, disabling...\n", cpu);
            pruned_phandles[pruned++] = fdt_get_phandle(dt, node);

            int next = fdt_next_subnode(dt, node);
            fdt_nop_node(dt, node);
            cpu++;
            node = next;
            continue;
        } else {
            printf("FDT: Reserving stack for CPU %d 0x%lx\n", cpu, (uint64_t)secondary_stacks[cpu]);
            fdt_add_mem_rsv(dt, (uint64_t)secondary_stacks[cpu], SECONDARY_STACK_SIZE);
            if (has_el3()) {
                printf("FDT: Reserving EL3 stack for CPU %d 0x%lx\n", cpu,
                       (uint64_t)secondary_stacks_el3[cpu]);
                fdt_add_mem_rsv(dt, (uint64_t)secondary_stacks_el3[cpu], SECONDARY_STACK_SIZE);
            }
        }

        u64 mpidr = smp_get_mpidr(cpu);

        if (dt_mpidr != mpidr)
            bail_cleanup("FDT: DT CPU %d MPIDR mismatch: 0x%lx != 0x%lx\n", cpu, dt_mpidr, mpidr);

        u64 release_addr = smp_get_release_addr(cpu);
        if (fdt_setprop_inplace_u64(dt, node, "cpu-release-addr", release_addr))
            bail_cleanup("FDT: couldn't set cpu-release-addr property\n");

        printf("FDT: CPU %d MPIDR=0x%lx release-addr=0x%lx\n", cpu, mpidr, release_addr);

    next_cpu:
        cpu++;
    next_node:
        node = fdt_next_subnode(dt, node);
    }

    if ((node < 0) && (node != -FDT_ERR_NOTFOUND)) {
        bail_cleanup("FDT: error iterating through CPUs\n");
    }

    /* Prune AIC PMU affinities */
    int aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic2");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,t8122-aic3");
    if (aic < 0)
        bail_cleanup("FDT: Failed to find AIC node\n");

    int affinities = fdt_subnode_offset(dt, aic, "affinities");
    if (affinities < 0) {
        printf("FDT: Failed to find AIC affinities node, ignoring...\n");
    } else {
        int node;
        for (node = fdt_first_subnode(dt, affinities); node >= 0;
             node = fdt_next_subnode(dt, node)) {
            int len;
            const fdt32_t *phs = fdt_getprop(dt, node, "cpus", &len);
            if (!phs)
                bail_cleanup("FDT: Failed to find cpus property under AIC affinity\n");

            fdt32_t *new_phs = calloc(len, 1);
            size_t index = 0;
            size_t count = len / sizeof(fdt32_t);

            for (size_t i = 0; i < count; i++) {
                uint32_t phandle = fdt32_ld(&phs[i]);
                bool prune = false;

                for (size_t j = 0; j < pruned; j++) {
                    if (pruned_phandles[j] == phandle) {
                        prune = true;
                        break;
                    }
                }
                if (!prune)
                    new_phs[index++] = phs[i];
            }

            ret = fdt_setprop(dt, node, "cpus", new_phs, sizeof(fdt32_t) * index);
            free(new_phs);

            if (ret < 0)
                bail_cleanup("FDT: Failed to set cpus property under AIC affinity\n");

            const char *name = fdt_get_name(dt, node, NULL);
            printf("FDT: Pruned %ld/%ld CPU references in [AIC]/affinities/%s\n", count - index,
                   count, name);
        }

        if ((node < 0) && (node != -FDT_ERR_NOTFOUND))
            bail_cleanup("FDT: Error iterating through affinity nodes\n");
    }

    /* Prune CPU-map */
    int cpu_map = fdt_path_offset(dt, "/cpus/cpu-map");
    if (cpu_map < 0) {
        printf("FDT: /cpus/cpu-map node not found in devtree, ignoring...\n");
        free(pruned_phandles);
        return 0;
    }

    int cluster_idx = 0;
    int cluster_node;
    for (cluster_node = fdt_first_subnode(dt, cpu_map); cluster_node >= 0;) {
        const char *name = fdt_get_name(dt, cluster_node, NULL);
        int cpu_idx = 0;

        if (strncmp(name, "cluster", 7))
            goto next_cluster;

        int cpu_node;
        for (cpu_node = fdt_first_subnode(dt, cluster_node); cpu_node >= 0;) {
            const char *cpu_name = fdt_get_name(dt, cpu_node, NULL);

            if (strncmp(cpu_name, "core", 4))
                goto next_map_cpu;

            int len;
            const fdt32_t *cpu_ph = fdt_getprop(dt, cpu_node, "cpu", &len);

            if (!cpu_ph || len != sizeof(*cpu_ph))
                bail_cleanup("FDT: Failed to get cpu prop for /cpus/cpu-map/%s/%s\n", name,
                             cpu_name);

            uint32_t phandle = fdt32_ld(cpu_ph);
            bool prune = false;
            for (size_t i = 0; i < pruned; i++) {
                if (pruned_phandles[i] == phandle) {
                    prune = true;
                    break;
                }
            }

            if (prune) {
                printf("FDT: Pruning /cpus/cpu-map/%s/%s\n", name, cpu_name);

                int next = fdt_next_subnode(dt, cpu_node);
                fdt_nop_node(dt, cpu_node);
                cpu_node = next;
                continue;
            } else {
                char new_name[16];

                snprintf(new_name, 16, "core%d", cpu_idx++);
                fdt_set_name(dt, cpu_node, new_name);
            }
        next_map_cpu:
            cpu_node = fdt_next_subnode(dt, cpu_node);
        }

        if ((cpu_node < 0) && (cpu_node != -FDT_ERR_NOTFOUND))
            bail_cleanup("FDT: Error iterating through CPU nodes\n");

        if (cpu_idx == 0) {
            printf("FDT: Pruning /cpus/cpu-map/%s\n", name);

            int next = fdt_next_subnode(dt, cluster_node);
            fdt_nop_node(dt, cluster_node);
            cluster_node = next;
            continue;
        } else {
            char new_name[16];

            snprintf(new_name, 16, "cluster%d", cluster_idx++);
            fdt_set_name(dt, cluster_node, new_name);
        }
    next_cluster:
        cluster_node = fdt_next_subnode(dt, cluster_node);
    }

    if ((cluster_node < 0) && (cluster_node != -FDT_ERR_NOTFOUND))
        bail_cleanup("FDT: Error iterating through CPU clusters\n");

    return 0;

err:
    free(pruned_phandles);
    return ret;
}

static struct {
    const char *alias;
    const char *fdt_property;
    bool swap;
} mac_address_devices[] = {
    {
        .alias = "bluetooth0",
        .fdt_property = "local-bd-address",
        .swap = true,
    },
    {
        .alias = "ethernet0",
        .fdt_property = "local-mac-address",
    },
    {
        .alias = "ethernet1",
        .fdt_property = "local-mac-address",
    },
    {
        .alias = "wifi0",
        .fdt_property = "local-mac-address",
    },
};

static int dt_set_mac_addresses(void)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    for (size_t i = 0; i < sizeof(mac_address_devices) / sizeof(*mac_address_devices); i++) {
        char propname[32];
        snprintf(propname, sizeof(propname), "mac-address-%s", mac_address_devices[i].alias);

        uint8_t addr[6];
        if (ADT_GETPROP_ARRAY(adt, anode, propname, addr) < 0)
            continue;

        if (mac_address_devices[i].swap) {
            for (size_t i = 0; i < sizeof(addr) / 2; ++i) {
                uint8_t tmp = addr[i];
                addr[i] = addr[sizeof(addr) - i - 1];
                addr[sizeof(addr) - i - 1] = tmp;
            }
        }

        const char *path = fdt_get_alias(dt, mac_address_devices[i].alias);
        if (path == NULL)
            continue;

        int node = fdt_path_offset(dt, path);
        if (node < 0)
            continue;

        fdt_setprop(dt, node, mac_address_devices[i].fdt_property, addr, sizeof(addr));
    }

    return 0;
}

static int dt_set_bluetooth_cal(int anode, int node, const char *adt_name, const char *fdt_name)
{
    u32 len;
    const u8 *cal_blob = adt_getprop(adt, anode, adt_name, &len);

    if (!cal_blob || !len) {
        printf("ADT: Failed to get %s. Replaced module?\n", adt_name);
        return 0;
    }

    /*
     * iBoot replaces the IPSW's "syscfg/BCAL" style references with the
     * unit's record. One it left unresolved is no calibration: forwarding
     * the reference's text would hand the chip garbage instead.
     */
    if (len >= 7 && !memcmp(cal_blob, "syscfg/", 7)) {
        printf("ADT: %s is an unresolved syscfg reference, not forwarded\n", adt_name);
        return 0;
    }

    /* Without it only Bluetooth fails, not the boot */
    if (fdt_setprop(dt, node, fdt_name, cal_blob, len))
        printf("FDT: couldn't set %s\n", fdt_name);
    else
        printf("FDT: Bluetooth %s, %u bytes\n", fdt_name, len);
    return 0;
}

static int dt_set_bluetooth(void)
{
    int ret;
    int anode = adt_find_arm_io_function("bluetooth");

    if (anode < 0) {
        /* t8012-based system does not have bluetooth. */
        printf("ADT: bluetooth node not found\n");
        return 0;
    }

    const char *path = fdt_get_alias(dt, "bluetooth0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    ret = dt_set_bluetooth_cal(anode, node, "bluetooth-taurus-calibration-bf",
                               "brcm,taurus-bf-cal-blob");
    if (ret)
        return ret;

    ret = dt_set_bluetooth_cal(anode, node, "bluetooth-taurus-calibration", "brcm,taurus-cal-blob");
    if (ret)
        return ret;

    /*
     * The A10 iPhones have no mac-address-bluetooth0 in /chosen: the address
     * is in the Bluetooth node itself, most significant byte first.
     */
    uint8_t addr[6];
    if (!fdt_getprop(dt, node, "local-bd-address", NULL) &&
        ADT_GETPROP_ARRAY(adt, anode, "local-mac-address", addr) >= 0) {
        for (size_t i = 0; i < sizeof(addr) / 2; i++) {
            uint8_t tmp = addr[i];
            addr[i] = addr[sizeof(addr) - i - 1];
            addr[sizeof(addr) - i - 1] = tmp;
        }
        if (fdt_setprop(dt, node, "local-bd-address", addr, sizeof(addr)))
            bail("FDT: couldn't set local-bd-address\n");
    }

    return 0;
}

/*
 * Ambient light sensor calibration (LSCI). iBoot resolves the ADT's
 * "syscfg/LSCI" reference into the unit's record before m1n1 runs; the
 * sensor sits below an I2C bus (e.g. /arm-io/i2c2/als1).
 *
 * Some boards have two sensors (the iPad Air 2: i2c2/als1 at 0x49 and
 * i2c2/als2 at 0x29), both naming the same syscfg/LSCI record set, which
 * holds one record per sensor. Their nodes are named by als0 and als1;
 * each gets the whole set, and the kernel picks the sensor's record by
 * its placement and orientation.
 */
static const u8 *adt_get_als_calibration(u32 *len)
{
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return NULL;

    int bus = arm_io;
    ADT_FOREACH_CHILD(adt, bus)
    {
        int anode = bus;
        ADT_FOREACH_CHILD(adt, anode)
        {
            const u8 *blob = adt_getprop(adt, anode, "alsCalibration", len);
            if (!blob)
                continue;
            if (!*len || (*len >= 7 && !memcmp(blob, "syscfg/", 7))) {
                printf("ADT: ambient light sensor calibration not provisioned\n");
                return NULL;
            }
            return blob;
        }
    }
    printf("ADT: ambient light sensor not found\n");
    return NULL;
}

static int dt_set_als(void)
{
    static const char *const aliases[] = {"als0", "als1"};
    const u8 *blob = NULL;
    u32 len = 0;

    for (size_t i = 0; i < ARRAY_SIZE(aliases); i++) {
        const char *path = fdt_get_alias(dt, aliases[i]);
        if (path == NULL)
            break;

        int node = fdt_path_offset(dt, path);
        if (node < 0)
            bail("FDT: %s alias points at nonexistent node\n", aliases[i]);

        if (!blob) {
            blob = adt_get_als_calibration(&len);
            if (!blob)
                return 0;
        }
        if (fdt_setprop(dt, node, "apple,als-calibration", blob, len) < 0)
            bail("FDT: failed to set apple,als-calibration\n");
    }
    return 0;
}

/*
 * Touch ID sensor calibration (FSCl). iBoot resolves the ADT's "syscfg/FSCl"
 * and "syscfg/NvMR" references into the unit's signed blob and its modulation
 * ratio. They sit in the sensor's node below its SPI bus (spi3/mesa on the
 * iPhone SE). Boards whose DT names no mesa0 are left alone.
 */
static int dt_set_mesa(void)
{
    const char *path = fdt_get_alias(dt, "mesa0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: mesa0 alias points at nonexistent node\n");

    int bus = adt_path_offset(adt, "/arm-io");
    if (bus < 0)
        return 0;

    ADT_FOREACH_CHILD(adt, bus)
    {
        int anode = adt_subnode_offset(adt, bus, "mesa");
        if (anode < 0)
            continue;

        u32 len;
        const u8 *blob = adt_getprop(adt, anode, "calibration-blob", &len);
        /* "CALB" is the blob's magic; unprovisioned units have zeroes */
        if (!blob || len < 0x200 || memcmp(blob + 0x10, "CALB", 4)) {
            printf("ADT: Touch ID calibration not provisioned\n");
            return 0;
        }
        if (fdt_setprop(dt, node, "apple,calibration-blob", blob, len) < 0)
            bail("FDT: failed to set apple,calibration-blob\n");

        const u8 *ratio = adt_getprop(adt, anode, "modulation-ratio", &len);
        if (ratio && len == 8 && (ratio[0] || ratio[1]) &&
            fdt_setprop(dt, node, "apple,modulation-ratio", ratio, len) < 0)
            bail("FDT: failed to set apple,modulation-ratio\n");
        return 0;
    }
    printf("ADT: Touch ID sensor not found\n");
    return 0;
}

/*
 * The D2355 Lightning charger (A9X iPad Pro 9.7-inch and A10X iPad Pro 2) and
 * the D2231 (A9X iPad Pro 12.9-inch) scale their input-current limit by the
 * unit's calibration in the ADT's /charger node. Copy the table into the
 * charger's node.
 */
static const char *const charger_compatibles[] = {
    "apple,d2355-tristar-charger",
    "apple,d2231-tristar-charger",
};

static int dt_set_charger_calibration(void)
{
    int node = -1;

    for (size_t i = 0; node < 0 && i < ARRAY_SIZE(charger_compatibles); i++)
        node = fdt_node_offset_by_compatible(dt, -1, charger_compatibles[i]);
    if (node < 0)
        return 0;

    int anode = adt_path_offset(adt, "/charger");
    if (anode < 0) {
        printf("ADT: /charger not found\n");
        return 0;
    }

    u32 len;
    const u8 *table = adt_getprop(adt, anode, "usb-input-limit-calibration-hv", &len);
    if (table && len == 84) {
        if (fdt_setprop(dt, node, "apple,usb-input-limit-calibration-hv", table, len) < 0)
            bail("FDT: failed to set apple,usb-input-limit-calibration-hv\n");
        return 0;
    }

    table = adt_getprop(adt, anode, "usb-input-limit-calibration", &len);
    if (table && len == 24) {
        if (fdt_setprop(dt, node, "apple,usb-input-limit-calibration", table, len) < 0)
            bail("FDT: failed to set apple,usb-input-limit-calibration\n");
        return 0;
    }

    printf("ADT: charger input-limit calibration missing\n");
    return 0;
}

/*
 * The iPhone 7's Taptic Engine is driven by the Maggie FPGA, with the unit's
 * calibration of its position sensor and its coefficients from the ADT's
 * maggie-arc node. The kernel leaves the actuator off without both.
 */
static int dt_set_maggie(void)
{
    static const struct {
        const char *adt, *fdt;
    } props[] = {
        {"maggie-calibration", "apple,maggie-calibration"},
        {"maggie_coefficients", "apple,maggie-coefficients"},
    };
    const u8 *blobs[ARRAY_SIZE(props)];
    u32 lens[ARRAY_SIZE(props)];

    int node = fdt_node_offset_by_compatible(dt, -1, "apple,t8010-maggie");
    if (node < 0)
        return 0;

    int anode = adt_path_offset(adt, "/arm-io/spi1/maggie-arc");
    if (anode < 0) {
        printf("ADT: maggie-arc not found\n");
        return 0;
    }

    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        blobs[i] = adt_getprop(adt, anode, props[i].adt, &lens[i]);
        if (!blobs[i] || !lens[i] || (lens[i] >= 7 && !memcmp(blobs[i], "syscfg/", 7))) {
            printf("ADT: %s missing or unresolved, not forwarded\n", props[i].adt);
            return 0;
        }
    }

    for (size_t i = 0; i < ARRAY_SIZE(props); i++)
        if (fdt_setprop(dt, node, props[i].fdt, blobs[i], lens[i]) < 0)
            bail("FDT: failed to set %s\n", props[i].fdt);
    return 0;
}

/*
 * The battery's charge-voltage limit. The ADT's gas-gauge node (below a UART
 * of arm-io, e.g. arm-io/uart5/gas-gauge) has vac-levels: 16-bit pairs of a
 * charge-voltage limit in mV and the cycle count up to which it applies,
 * newest first (4350 mV up to 99 cycles, ... 4240 mV beyond on the A10X iPad
 * Pro; a single 4350 mV stage on the A9X one). The highest stage is the
 * pack's design maximum; give it to every simple-battery node, whose
 * chargers and gauges read voltage-max-design-microvolt.
 */
static u32 adt_get_battery_vmax_mv(void)
{
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return 0;

    int bus = arm_io;
    ADT_FOREACH_CHILD(adt, bus)
    {
        int anode = adt_subnode_offset(adt, bus, "gas-gauge");
        if (anode < 0)
            continue;

        u32 len;
        const u16 *levels = adt_getprop(adt, anode, "vac-levels", &len);
        if (!levels || len < 4)
            return 0;

        u32 vmax = 0;
        for (u32 i = 0; i + 1 < len / 2; i += 2)
            if (levels[i] > vmax)
                vmax = levels[i];
        if (vmax < 3800 || vmax > 4600) {
            printf("ADT: battery vac-levels out of range (%u mV)\n", vmax);
            return 0;
        }
        return vmax;
    }
    return 0;
}

static int dt_set_battery_vmax(void)
{
    int node = fdt_node_offset_by_compatible(dt, -1, "simple-battery");
    if (node < 0)
        return 0;

    u32 vmax = adt_get_battery_vmax_mv();
    if (!vmax)
        return 0;

    for (; node >= 0; node = fdt_node_offset_by_compatible(dt, node, "simple-battery"))
        if (fdt_setprop_u32(dt, node, "voltage-max-design-microvolt", vmax * 1000) < 0)
            bail("FDT: failed to set voltage-max-design-microvolt\n");
    printf("FDT: battery voltage maximum %u mV\n", vmax);
    return 0;
}

/*
 * The A9's AOP firmware also takes the AOP target number and the chip's ID and
 * revision in its boot arguments, and each sensor's factory calibration, which
 * iBoot resolves from syscfg into the sensor's node below iop-aop-nub. Copy
 * them into the AOP's node and its matching sensor child nodes (by exact name,
 * falling back to device_type when boards suffix ADT sensor names such as
 * als-1-c4 / als-2-c3).
 */
static const struct {
    const char *adt;
    const char *fdt;
} aop_sensor_calibrations[] = {
    {"low-temp-accel-offset", "apple,low-temp-accel-offset"},
    {"accel-sensitivity-calibration", "apple,accel-sensitivity-calibration"},
    {"accel-range-sensitivity-cal", "apple,accel-range-sensitivity-cal"},
    {"accel-interrupt-calibration", "apple,accel-interrupt-calibration"},
    {"gyro-sensitivity-calibration", "apple,gyro-sensitivity-calibration"},
    {"gyro-range-sensitivity-cal", "apple,gyro-range-sensitivity-cal"},
    {"gyro-interrupt-calibration", "apple,gyro-interrupt-calibration"},
    {"gyro-trim-calibration", "apple,gyro-trim-calibration"},
    {"pressure-offset-calibration", "apple,pressure-offset-calibration"},
    {"pressure-accel-sensitivity", "apple,pressure-accel-sensitivity"},
    {"pressure-heater-resistance", "apple,pressure-heater-resistance"},
    /* compass: the A11 AOP's magnetometer */
    {"compass-calibration", "apple,compass-calibration"},
    {"compass-orientation", "apple,compass-orientation"},
    {"compass-sens-calibration", "apple,compass-sens-calibration"},
    /* als: AOP ambient light sensor calibration (syscfg/CSCI or syscfg/LSCI) */
    {"alsCalibration", "apple,als-calibration"},
};

static int dt_set_aop_sensors(int node)
{
    int nub = adt_path_offset(adt, "/arm-io/aop/iop-aop-nub");
    if (nub < 0)
        return 0;

    u32 val;
    if (ADT_GETPROP(adt, nub, "aop-target", &val) >= 0 &&
        fdt_setprop_u32(dt, node, "apple,aop-target", val))
        bail("FDT: failed to set apple,aop-target\n");

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0 && ADT_GETPROP(adt, chosen, "chip-id", &val) >= 0 &&
        fdt_setprop_u32(dt, node, "apple,chip-id", val))
        bail("FDT: failed to set apple,chip-id\n");

    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io >= 0 && ADT_GETPROP(adt, arm_io, "chip-revision", &val) >= 0 &&
        fdt_setprop_u32(dt, node, "apple,chip-revision", val))
        bail("FDT: failed to set apple,chip-revision\n");

    int sensor = nub;
    ADT_FOREACH_CHILD(adt, sensor)
    {
        const char *name = adt_get_name(adt, sensor);
        const char *target = name;
        int child = fdt_subnode_offset(dt, node, target);
        if (child < 0) {
            u32 type_len;
            const char *type = adt_getprop(adt, sensor, "device_type", &type_len);
            if (type && type_len > 1 && type[type_len - 1] == '\0') {
                target = type;
                child = fdt_subnode_offset(dt, node, target);
            }
        }
        if (child < 0)
            continue;

        for (size_t i = 0; i < ARRAY_SIZE(aop_sensor_calibrations); i++) {
            u32 len;
            const u8 *blob = adt_getprop(adt, sensor, aop_sensor_calibrations[i].adt, &len);
            if (!blob || !len || (len >= 7 && !memcmp(blob, "syscfg/", 7)))
                continue;

            /* Earlier properties may have moved the sensor's node. */
            child = fdt_subnode_offset(dt, node, target);
            if (child < 0)
                break;

            if (fdt_setprop(dt, child, aop_sensor_calibrations[i].fdt, blob, len))
                bail("FDT: failed to set %s/%s\n", target, aop_sensor_calibrations[i].fdt);
        }
    }
    return 0;
}

/*
 * The AOP's firmware carries the chip's ECID in its boot arguments. Pass it
 * only to the AOP's node; the driver removes it from the tree once read.
 */
static int dt_set_aop(void)
{
    const char *path = fdt_get_alias(dt, "aop");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: aop alias points at nonexistent node\n");

    int chosen = adt_path_offset(adt, "/chosen");
    u64 ecid;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "unique-chip-id", &ecid) < 0 || !ecid) {
        printf("ADT: no unique-chip-id for the AOP\n");
        return 0;
    }

    if (fdt_setprop_u64(dt, node, "apple,ecid", ecid))
        bail("FDT: failed to set apple,ecid\n");
    return dt_set_aop_sensors(node);
}

/*
 * The A8X's GPU (apple,t7001-gpu) writes its two bus bridges' settings after
 * every power-on. They are the device's own: /arm-io/pmgr has them as
 * bridge-settings-9 and bridge-settings-10, 33 little-endian {offset, value}
 * pairs each (offsets relative to the bridge). The FDT property
 * apple,bridge-settings is the same rows as big-endian cells, relative to the
 * "bridges" region (the second bridge at +0x80000).
 */
#define GPU_BRIDGE_ROWS   33
#define GPU_BRIDGE_STRIDE 0x80000

static int dt_set_gpu_bridges(void)
{
    int node = fdt_node_offset_by_compatible(dt, -1, "apple,t7001-gpu");
    if (node < 0)
        return 0;

    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    if (pmgr < 0) {
        printf("ADT: GPU bridges: /arm-io/pmgr not found\n");
        return 0;
    }

    static const char *const names[2] = {"bridge-settings-9", "bridge-settings-10"};
    fdt32_t cells[2 * GPU_BRIDGE_ROWS * 2];

    for (int b = 0; b < 2; b++) {
        u32 len;
        const u8 *row = adt_getprop(adt, pmgr, names[b], &len);
        if (!row || len != GPU_BRIDGE_ROWS * 8) {
            printf("ADT: GPU bridges: %s missing or not %d bytes, no settings\n", names[b],
                   GPU_BRIDGE_ROWS * 8);
            return 0;
        }
        for (int i = 0; i < GPU_BRIDGE_ROWS; i++) {
            u32 off = (u32)row[8 * i] | (u32)row[8 * i + 1] << 8 | (u32)row[8 * i + 2] << 16 |
                      (u32)row[8 * i + 3] << 24;
            u32 val = (u32)row[8 * i + 4] | (u32)row[8 * i + 5] << 8 | (u32)row[8 * i + 6] << 16 |
                      (u32)row[8 * i + 7] << 24;
            cells[(b * GPU_BRIDGE_ROWS + i) * 2] = cpu_to_fdt32(off + b * GPU_BRIDGE_STRIDE);
            cells[(b * GPU_BRIDGE_ROWS + i) * 2 + 1] = cpu_to_fdt32(val);
        }
    }

    if (fdt_setprop(dt, node, "apple,bridge-settings", cells, sizeof(cells)))
        printf("FDT: GPU bridges: failed to set apple,bridge-settings\n");
    return 0;
}

static int dt_set_multitouch(void)
{
    const char *path = fdt_get_alias(dt, "touchbar0");
    if (path == NULL)
        return dt_set_touchscreen(dt);

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: alias points at nonexistent node\n");

    const char *adt_touchbar;
    if (fdt_node_check_compatible(dt, 0, "apple,j293") == 0)
        adt_touchbar = "/arm-io/spi0/multi-touch";
    else if (fdt_node_check_compatible(dt, 0, "apple,j493") == 0)
        adt_touchbar = "/arm-io/spi3/touch-bar";
    else
        return 0;

    int anode = adt_path_offset(adt, adt_touchbar);
    if (anode < 0)
        bail("ADT: touchbar node %s not found\n", adt_touchbar);

    u32 len;
    const u8 *cal_blob = adt_getprop(adt, anode, "multi-touch-calibration", &len);
    if (!cal_blob || !len) {
        printf("ADT: Failed to get multi-touch-calibration from %s\n", adt_touchbar);
        return 0;
    }

    fdt_setprop(dt, node, "apple,z2-cal-blob", cal_blob, len);
    return 0;
}

#include "keyboard_types.h"

static int dt_set_ipd(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        bail("FDT: /chosen node not found in devtree\n");

    int ipd = adt_path_offset(adt, "/arm-io/spi3/ipd");
    if (ipd < 0)
        ipd = adt_path_offset(adt, "/arm-io/dockchannel-mtp/mtp-transport/keyboard");

    if (ipd < 0) {
        printf("ADT: no keyboard found\n");
        return 0;
    }

    u32 len;
    const u8 *kblang = adt_getprop(adt, ipd, "kblang-calibration", &len);
    if (!kblang || len < 2) {
        printf("ADT: kblang-calibration not found, no keyboard layout\n");
        return 0;
    }
    u8 code = kblang[1];

    if (fdt_setprop_u32(dt, chosen, "asahi,kblang-code", code))
        bail("FDT: couldn't set asahi,kblang-code\n");

    const char *path = fdt_get_alias(dt, "keyboard");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: keyboard alias points at nonexistent node\n");

    if (fdt_setprop_u32(dt, node, "apple,keyboard-layout-id", code))
        bail("FDT: couldn't set apple,keyboard-layout-id\n");

    if (code >= ARRAY_SIZE(keyboard_types))
        printf("ADT: kblang code out of range, not setting country code\n");
    else if (fdt_setprop_u32(dt, node, "hid-country-code", keyboard_types[code]))
        bail("FDT: couldn't set hid-country-code\n");

    return 0;
}

#define NVRAM_START    0x700000
#define NVRAM_MAX_SIZE SZ_1M

static int dt_set_nvram(void)
{
    int adt_path[8];
    u64 start, size;

    int anode = adt_path_offset_trace(adt, "/arm-io/spi1/spinor/anvram", adt_path);
    if (anode < 0) {
        printf("ADT: nvram partition not found\n");
        return 0;
    }

    int pp = 0;
    while (adt_path[pp])
        pp++;
    adt_path[pp + 1] = 0;

    int ret = adt_get_reg(adt, adt_path, "reg", 0, &start, &size);
    if (ret < 0) {
        printf("ADT: could not read nvram partition start/size\n");
        return 0;
    }

    if (start != NVRAM_START || size > NVRAM_MAX_SIZE) {

        printf("ADT: unexpected nvram partition start (0x%lx) size (0x%lx)\n", start, size);
        return 0;
    }

    int node = fdt_path_offset(dt, "nvram");
    if (node < 0) {
        printf("DT: nvram alias/partition not found\n");
        return 0;
    }

    fdt32_t reg[2];
    fdt32_st(reg + 0, start);
    fdt32_st(reg + 1, size);
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg))) {
        printf("FDT: couldn't set nvram.reg\n");
        return 0;
    }

    if (fdt_setprop_string(dt, node, "status", "okay") < 0)
        printf("FDT: failed to enable nvram partition node\n");

    return 0;
}

static int dt_set_wifi(void)
{
    int anode = adt_find_arm_io_function("wlan");

    if (anode < 0) {
        /*
         * t8012-based system does not have wifi, and on some other
         * devices WIFI is connected via an internal EHCI controller.
         */
        printf("ADT: wlan node not found\n");
        return 0;
    }

    const char *path = fdt_get_alias(dt, "wifi0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    u32 len;

    /*
     * brcmfmac picks its firmware by brcm,board-type. A board's DT may name
     * the module itself; otherwise take it from the ADT's module-instance
     * (e.g. pegasusk on the D211), so boards that share one DT each still
     * load their own module's firmware.
     */
    if (!fdt_getprop(dt, node, "brcm,board-type", NULL)) {
        const char *module = adt_getprop(adt, anode, "module-instance", &len);
        if (module && len > 1 && strnlen(module, len) < len) {
            char board_type[64];
            snprintf(board_type, sizeof(board_type), "apple,%s", module);
            if (fdt_setprop_string(dt, node, "brcm,board-type", board_type) < 0)
                printf("FDT: couldn't set brcm,board-type\n");
            else
                printf("FDT: Wi-Fi board type %s from the ADT\n", board_type);
        } else {
            printf("ADT: wlan has no module-instance\n");
        }
    }

    /* Macs carry an antenna SKU; iPhones and iPads have none. */
    uint8_t info[16];
    if (ADT_GETPROP_ARRAY(adt, anode, "wifi-antenna-sku-info", info) >= 0) {
        char antenna[9] = {0};
        memcpy(antenna, &info[8], 8);
        fdt_setprop_string(dt, node, "apple,antenna-sku", antenna);
    }

    const u8 *cal_blob = adt_getprop(adt, anode, "wifi-calibration-msf", &len);

    if (!cal_blob || !len) {
        printf("ADT: Failed to get wifi-calibration-msf. Replaced module?\n");
        return 0;
    }

    fdt_setprop(dt, node, "brcm,cal-blob", cal_blob, len);

    return 0;
}

static void dt_set_uboot_dm_preloc(int node)
{
    // Tell U-Boot to bind this node early
    fdt_setprop_empty(dt, node, "u-boot,dm-pre-reloc");
    fdt_setprop_empty(dt, node, "bootph-all");

    // Make sure the power domains are bound early as well
    int pds_size;
    const fdt32_t *pds = fdt_getprop(dt, node, "power-domains", &pds_size);
    if (!pds)
        return;

    fdt32_t *phandles = calloc(pds_size, 1);
    if (!phandles) {
        printf("FDT: out of memory\n");
        return;
    }
    memcpy(phandles, pds, pds_size);

    for (int i = 0; i < pds_size / 4; i++) {
        node = fdt_node_offset_by_phandle(dt, fdt32_ld(&phandles[i]));
        if (node < 0)
            continue;
        dt_set_uboot_dm_preloc(node);

        // restore node offset after DT update
        node = fdt_node_offset_by_phandle(dt, fdt32_ld(&phandles[i]));
        if (node < 0)
            continue;

        // And make sure the PMGR node is bound early too
        node = fdt_parent_offset(dt, node);
        if (node < 0)
            continue;
        dt_set_uboot_dm_preloc(node);
    }

    free(phandles);
}

static int dt_set_uboot(void)
{
    // Make sure that U-Boot can initialize the serial port in its
    // pre-relocation phase by marking its node and the nodes of the
    // power domains it depends on with a "u-boot,dm-pre-reloc"
    // property.

    const char *path = fdt_get_alias(dt, "serial0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    dt_set_uboot_dm_preloc(node);
    return 0;
}

struct adt_tunable_info {
    const char *adt_name;
    const char *fdt_name;
    size_t reg_offset;
    size_t reg_size;
    bool required;
};

static const struct adt_tunable_info usb4_nhi_tunables[] = {
    {"hi_up_tx_desc_fabric_tunables", "apple,tunable-nhi", 0xf0000, 0x4000, true},
    {"hi_up_tx_data_fabric_tunables", "apple,tunable-nhi", 0xec000, 0x4000, true},
    {"hi_up_rx_desc_fabric_tunables", "apple,tunable-nhi", 0xe8000, 0x4000, true},
    {"hi_up_wr_fabric_tunables", "apple,tunable-nhi", 0xf4000, 0x4000, true},
    {"hi_up_merge_fabric_tunables", "apple,tunable-nhi", 0xf8000, 0x4000, true},
    {"hi_dn_merge_fabric_tunables", "apple,tunable-nhi", 0xfc000, 0x4000, true},
    {"fw_int_ctl_management_tunables", "apple,tunable-nhi", 0x4000, 0x4000, true},
};

static const struct adt_tunable_info usb4_rc_tunables[] = {
    {"top_tunables", "apple,tunable-rc", 0x0, 0x4000, true},
    {"hbw_fabric_tunables", "apple,tunable-rc", 0x4000, 0x4000, true},
    {"lbw_fabric_tunables", "apple,tunable-rc", 0x8000, 0x4000, true},
};

static const struct adt_tunable_info usb4_pcie_adapter_tunables[] = {
    {"pcie_adapter_regs_tunables", "apple,tunable-pcie-adapter", 0x0, 0x4000, true},
};

struct acio_tunable {
    u32 offset;
    u32 size;
    u64 mask;
    u64 value;
} PACKED;
static_assert(sizeof(struct acio_tunable) == 24, "Invalid acio_tunable size");

/*
 * This is *almost* identical to dt_append_atc_tunable except for the different
 * tunable struct and that tunable->size is in bytes instead of bits.
 * If only C had generics that aren't macros :-(
 */
static int dt_append_acio_tunable(int adt_node, int fdt_node,
                                  const struct adt_tunable_info *tunable_info)
{
    u32 tunables_len;
    const struct acio_tunable *tunable_adt =
        adt_getprop(adt, adt_node, tunable_info->adt_name, &tunables_len);

    if (!tunable_adt) {
        printf("ADT: tunable %s not found\n", tunable_info->adt_name);

        if (tunable_info->required)
            return -1;
        else
            return 0;
    }

    if (tunables_len % sizeof(*tunable_adt)) {
        printf("ADT: tunable %s with invalid length %d\n", tunable_info->adt_name, tunables_len);
        return -1;
    }

    u32 n_tunables = tunables_len / sizeof(*tunable_adt);
    for (size_t j = 0; j < n_tunables; j++) {
        const struct acio_tunable *tunable = &tunable_adt[j];

        if (tunable->size != 4) {
            printf("kboot: ACIO tunable has invalid size %d\n", tunable->size);
            return -1;
        }

        if (tunable->offset % tunable->size) {
            printf("kboot: ACIO tunable has unaligned offset %x\n", tunable->offset);
            return -1;
        }

        if (tunable->offset + tunable->size > tunable_info->reg_size) {
            printf("kboot: ACIO tunable has invalid offset %x\n", tunable->offset);
            return -1;
        }

        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name,
                               tunable->offset + tunable_info->reg_offset) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name, tunable->mask) < 0)
            return -1;
        if (fdt_appendprop_u32(dt, fdt_node, tunable_info->fdt_name, tunable->value) < 0)
            return -1;
    }

    return 0;
}

static u8 crc8(u8 *b, size_t len)
{
    u8 value = 0xff;

    for (unsigned i = 0; i < len; i++) {
        value /*= value*/ ^= b[i];
        for (unsigned j = 0; j < 8; j++)
            value = (value << 1) ^ ((value & 0x80) ? 7 : 0);
    }

    return value;
}

static int dt_copy_usb4_drom(const char *adt_path, const char *dt_alias, u64 router_uuid)
{
    u8 drom[256];

    int adt_node = adt_path_offset(adt, adt_path);
    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    u32 drom_len;
    const u8 *drom_blob = adt_getprop(adt, adt_node, "thunderbolt-drom", &drom_len);
    if (!drom_blob || !drom_len)
        bail("ADT: Failed to get thunderbolt-drom\n");

    if (drom_len > sizeof(drom))
        bail("ADT: thunderbolt-drom exceed buffer size (%u > %zu)\n", drom_len, sizeof(drom));

    memcpy(drom, drom_blob, drom_len);
    memcpy(&drom[1], &router_uuid, sizeof(router_uuid));

    drom[0] = crc8(&drom[1], 8);

    return fdt_setprop(dt, fdt_node, "apple,thunderbolt-drom", drom, drom_len);
}

static int dt_copy_acio_tunables(const char *adt_path, const char *dt_alias,
                                 const struct adt_tunable_info *tunables, size_t n_tunables)
{
    int ret;
    int adt_node = adt_path_offset(adt, adt_path);
    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    for (size_t i = 0; i < n_tunables; ++i) {
        ret = dt_append_acio_tunable(adt_node, fdt_node, &tunables[i]);
        if (ret)
            bail_cleanup("ADT: unable to convert '%s' tunable", tunables[i].adt_name);
    }

    return 0;

err:
    for (size_t i = 0; i < n_tunables; ++i)
        fdt_delprop(dt, fdt_node, tunables[i].fdt_name);

    return -1;
}

static int dt_set_acio_tunables(void)
{
    char adt_path[32];
    char fdt_alias[32];
    u64 router_uuid = rust_usb4_router_uuid();

    if (!router_uuid)
        bail("ADT: unable to generate USB4 router UUID\n");

    for (int i = 0; i < MAX_CIO_DEVS; ++i) {
        memset(adt_path, 0, sizeof(adt_path));
        snprintf(adt_path, sizeof(adt_path), "/arm-io/acio%d", i);

        memset(fdt_alias, 0, sizeof(fdt_alias));
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_rc", i);
        dt_copy_acio_tunables(adt_path, fdt_alias, usb4_rc_tunables,
                              sizeof(usb4_rc_tunables) / sizeof(*usb4_rc_tunables));

        memset(fdt_alias, 0, sizeof(fdt_alias));
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_pcie_adapter", i);
        dt_copy_acio_tunables(adt_path, fdt_alias, usb4_pcie_adapter_tunables,
                              sizeof(usb4_pcie_adapter_tunables) /
                                  sizeof(*usb4_pcie_adapter_tunables));

        memset(fdt_alias, 0, sizeof(fdt_alias));
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_nhi", i);
        dt_copy_acio_tunables(adt_path, fdt_alias, usb4_nhi_tunables,
                              sizeof(usb4_nhi_tunables) / sizeof(*usb4_nhi_tunables));
        dt_copy_usb4_drom(adt_path, fdt_alias, router_uuid | i);
    }

    return 0;
}

static int dt_copy_ausb_tunable(int adt_node, int fdt_node, char *name)
{
    u32 cfg;
    char fdt_name[32];

    snprintf(fdt_name, 32, "apple,%s", name);

    if (adt_getprop_copy(adt, adt_node, name, &cfg, sizeof(u32)) < 0)
        bail("ADT: Could not get cfg0-device property\n");

    if (fdt_setprop_u32(dt, fdt_node, fdt_name, cfg))
        bail("FDT: Could not set property %s\n", fdt_name);

    return 0;
}

static int dt_set_ausb_tunables(void)
{
    const char *fdt_path = fdt_get_alias(dt, "ausbphy0");
    if (!fdt_path)
        return 0;

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find node for path %s from alias ausbphy0", fdt_path);

    int adt_node = adt_path_offset(adt, "/arm-io/otgphyctrl");
    if (adt_node < 0)
        bail("ADT: Could not get /arm-io/otgphyctrl path\n");

    if (dt_copy_ausb_tunable(adt_node, fdt_node, "cfg0-device"))
        return -1;

    if (dt_copy_ausb_tunable(adt_node, fdt_node, "cfg1-device"))
        return -1;

    if (dt_copy_ausb_tunable(adt_node, fdt_node, "cfg0-host"))
        return -1;

    if (dt_copy_ausb_tunable(adt_node, fdt_node, "cfg1-host"))
        return -1;

    return 0;
}

static const struct adt_tunable_info pciec_tunables[] = {
    {"atc-apcie-debug-tunables", "apple,tunable-debug", 0, 0x2000, true},
    {"atc-apcie-fabric-tunables", "apple,tunable-fabric", 0, 0x4000, true},
    {"atc-apcie-rc-tunables", "apple,tunable-rc", 0, 0x4000, true},
};
static const struct adt_tunable_info pciec_port_tunable = {
    .adt_name = "apcie-config-tunables",
    .fdt_name = "apple,tunable",
    .reg_offset = 0,
    .reg_size = 0x4000,
    .required = true,
};

static int dt_copy_pciec_tunables(const char *adt_path, const char *dt_alias)
{
    int ret;
    int adt_node = adt_path_offset(adt, adt_path);

    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    int fdt_port_node = fdt_first_subnode(dt, fdt_node);
    if (fdt_port_node < 0)
        bail("FDT: Unable to find port node for %s\n", fdt_path);

    ret = dt_append_acio_tunable(adt_node, fdt_port_node, &pciec_port_tunable);
    if (ret)
        bail_cleanup("PCIEC: unable to convert '%s' tunable", pciec_tunables[0].adt_name);

    for (size_t i = 0; i < sizeof(pciec_tunables) / sizeof(*pciec_tunables); ++i) {
        ret = dt_append_acio_tunable(adt_node, fdt_node, &pciec_tunables[i]);
        if (ret)
            bail_cleanup("PCIEC: unable to convert '%s' tunable", pciec_tunables[i].adt_name);
    }

    return 0;

err:
    for (size_t i = 0; i < sizeof(pciec_tunables) / sizeof(*pciec_tunables); ++i)
        fdt_delprop(dt, fdt_node, pciec_tunables[i].fdt_name);
    fdt_delprop(dt, fdt_port_node, pciec_port_tunable.fdt_name);

    return -1;
}

struct apcie_t8027_tunable_info {
    const char *adt_name;
    const char *fdt_name;
    int adt_reg_idx;
    size_t fallback_size;
};

static const struct apcie_t8027_tunable_info apcie_t8027_host_tunables[] = {
    {"apcie-axi2af-tunables", "apple,tunable-axi", 4, 0x8000},
    {"apcie-common-tunables", "apple,tunable-common", 1, 0x4000},
    {"apcie-phy-tunables", "apple,tunable-phy", 2, 0x1c000},
    {"apcie-phy-ip-tunables", "apple,tunable-phy-ip", 3, 0x20000},
};

static bool adt_has_nonempty_prop(int adt_node, const char *name)
{
    u32 len = 0;

    return adt_getprop(adt, adt_node, name, &len) && len > 0;
}

/*
 * Forward the runtime ADT PCIe tunable blobs injected by iBSS on T8027 onto
 * the Linux apple,t8027-pcie host and root-port nodes so Linux pcie-apple can
 * replay them after ps_apcie_gp is power-gated during s2idle.
 */
static int dt_copy_apcie_t8027_tunables(void)
{
    int fdt_node = fdt_node_offset_by_compatible(dt, -1, "apple,t8027-pcie");
    if (fdt_node < 0)
        return 0;

    const char *status = fdt_getprop(dt, fdt_node, "status", NULL);
    if (status && !strcmp(status, "disabled"))
        return 0;

    const char *adt_path = "/arm-io/apcie";
    int adt_trace[8];
    int adt_node = adt_path_offset_trace(adt, adt_path, adt_trace);
    if (adt_node < 0) {
        adt_path = "/arm-io/apcie0";
        adt_node = adt_path_offset_trace(adt, adt_path, adt_trace);
    }
    if (adt_node < 0 || !adt_is_compatible(adt, adt_node, "apcie,t8027"))
        return 0;

    u32 port_count = 0;
    if (ADT_GETPROP(adt, adt_node, "#ports", &port_count) < 0 || port_count == 0)
        return 0;

    u32 reg_len = 0;
    int port_reg_cnt = 0;
    if (adt_getprop(adt, adt_node, "reg", &reg_len)) {
        int port_regs = (int)(reg_len / 16) - 6;
        if (port_regs > 0 && (port_regs % (int)port_count) == 0)
            port_reg_cnt = port_regs / (int)port_count;
    }

    int forwarded = 0;

    /* Mutate parent host node first so subnode offsets remain valid below. */
    for (size_t i = 0; i < ARRAY_SIZE(apcie_t8027_host_tunables); ++i) {
        const struct apcie_t8027_tunable_info *t = &apcie_t8027_host_tunables[i];

        if (!adt_has_nonempty_prop(adt_node, t->adt_name))
            continue;

        u64 reg_size = 0;
        if (adt_get_reg(adt, adt_trace, "reg", t->adt_reg_idx, NULL, &reg_size) < 0 || !reg_size)
            reg_size = t->fallback_size;

        struct adt_tunable_info info = {
            .adt_name = t->adt_name,
            .fdt_name = t->fdt_name,
            .reg_offset = 0,
            .reg_size = reg_size,
            .required = false,
        };

        fdt_delprop(dt, fdt_node, info.fdt_name);
        if (dt_append_acio_tunable(adt_node, fdt_node, &info) < 0) {
            printf("FDT: APCIE: failed to convert '%s' tunable\n", info.adt_name);
            fdt_delprop(dt, fdt_node, info.fdt_name);
            continue;
        }
        forwarded++;
    }

    int fdt_port_node;
    fdt_for_each_subnode(fdt_port_node, dt, fdt_node)
    {
        const char *port_status = fdt_getprop(dt, fdt_port_node, "status", NULL);
        if (port_status && !strcmp(port_status, "disabled"))
            continue;

        int reg_prop_len;
        const fdt32_t *reg = fdt_getprop(dt, fdt_port_node, "reg", &reg_prop_len);
        if (!reg || reg_prop_len < (int)sizeof(*reg))
            continue;

        u32 port_idx = fdt32_ld(&reg[0]) >> 11;
        if (port_idx >= port_count)
            continue;

        char bridge_path[64];
        snprintf(bridge_path, sizeof(bridge_path), "%s/pci-bridge%u", adt_path, port_idx);
        int adt_bridge = adt_path_offset(adt, bridge_path);
        if (adt_bridge < 0)
            continue;

        if (adt_has_nonempty_prop(adt_bridge, "apcie-config-tunables")) {
            u64 port_cfg_size = 0;
            if (port_reg_cnt < 3 ||
                adt_get_reg(adt, adt_trace, "reg", 6 + (int)port_idx * port_reg_cnt, NULL,
                            &port_cfg_size) < 0 ||
                !port_cfg_size)
                port_cfg_size = 0x8000;

            struct adt_tunable_info cfg_info = {
                .adt_name = "apcie-config-tunables",
                .fdt_name = "apple,tunable-config",
                .reg_offset = 0,
                .reg_size = port_cfg_size,
                .required = false,
            };

            fdt_delprop(dt, fdt_port_node, cfg_info.fdt_name);
            if (dt_append_acio_tunable(adt_bridge, fdt_port_node, &cfg_info) < 0) {
                printf("FDT: APCIE: failed to convert '%s' tunable for %s\n", cfg_info.adt_name,
                       bridge_path);
                fdt_delprop(dt, fdt_port_node, cfg_info.fdt_name);
            } else {
                forwarded++;
            }
        }

        static const char *const rc_adt_names[] = {
            "pcie-rc-tunables",
            "pcie-rc-gen3-shadow-tunables",
            "pcie-rc-gen4-shadow-tunables",
        };
        bool rc_present = false;
        for (size_t i = 0; i < ARRAY_SIZE(rc_adt_names); ++i)
            rc_present |= adt_has_nonempty_prop(adt_bridge, rc_adt_names[i]);

        if (rc_present) {
            bool rc_added = false;
            fdt_delprop(dt, fdt_port_node, "apple,tunable-rc");
            for (size_t i = 0; i < ARRAY_SIZE(rc_adt_names); ++i) {
                if (!adt_has_nonempty_prop(adt_bridge, rc_adt_names[i]))
                    continue;

                struct adt_tunable_info rc_info = {
                    .adt_name = rc_adt_names[i],
                    .fdt_name = "apple,tunable-rc",
                    .reg_offset = 0,
                    .reg_size = 0x8000,
                    .required = false,
                };
                if (dt_append_acio_tunable(adt_bridge, fdt_port_node, &rc_info) < 0) {
                    printf("FDT: APCIE: failed to convert '%s' tunable for %s\n", rc_info.adt_name,
                           bridge_path);
                    fdt_delprop(dt, fdt_port_node, "apple,tunable-rc");
                    rc_added = false;
                    break;
                }
                rc_added = true;
            }
            if (rc_added)
                forwarded++;
        }
    }

    if (forwarded)
        printf("FDT: APCIE: forwarded %d T8027 PCIe tunable set(s) from %s\n", forwarded, adt_path);

    return 0;
}

static int dt_set_pcie_tunables(void)
{
    char adt_path[32];
    char fdt_alias[32];

    for (int i = 0; i < MAX_CIO_DEVS; ++i) {
        memset(adt_path, 0, sizeof(adt_path));
        snprintf(adt_path, sizeof(adt_path), "/arm-io/apciec%d", i);

        memset(fdt_alias, 0, sizeof(adt_path));
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_pcie", i);

        dt_copy_pciec_tunables(adt_path, fdt_alias);
    }

    dt_copy_apcie_t8027_tunables();

    return 0;
}

static int dt_get_iommu_node(int node, u32 num)
{
    int len;
    assert(num < 32);
    const void *prop = fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len < 0 || (u32)len < 8 * (num + 1)) {
        printf("FDT: unexpected 'iommus' prop / len %d\n", len);
        return -FDT_ERR_NOTFOUND;
    }

    const fdt32_t *iommus = prop;
    uint32_t phandle = fdt32_ld(&iommus[num * 2]);

    return fdt_node_offset_by_phandle(dt, phandle);
}

static dart_dev_t *dt_init_dart_by_node(int node, u32 num)
{
    int len;
    assert(num < 32);
    const void *prop = fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len < 0 || (u32)len < 8 * (num + 1)) {
        printf("FDT: unexpected 'iommus' prop / len %d\n", len);
        return NULL;
    }

    const fdt32_t *iommus = prop;
    u32 iommu_phandle = fdt32_ld(&iommus[num * 2]);
    u32 iommu_stream = fdt32_ld(&iommus[num * 2 + 1]);

    printf("FDT: iommu phande:%u stream:%u\n", iommu_phandle, iommu_stream);

    return dart_init_fdt(dt, iommu_phandle, iommu_stream, true);
}

static u64 dart_get_mapping(dart_dev_t *dart, const char *path, u64 paddr, size_t size)
{
    u64 iova = dart_search(dart, (void *)paddr);
    if (DART_IS_ERR(iova)) {
        printf("ADT: %s paddr: 0x%lx is not mapped\n", path, paddr);
        return iova;
    }

    u64 pend = (u64)dart_translate(dart, iova + size - 1);
    if (pend != (paddr + size - 1)) {
        printf("ADT: %s is not continuously mapped: 0x%lx\n", path, pend);
        return DART_PTR_ERR;
    }

    return iova;
}

static int dt_device_set_reserved_mem(int node, const char *name, uint32_t phandle, u64 iova,
                                      u64 size)
{
    int ret;

    ret = fdt_appendprop_u32(dt, node, "iommu-addresses", phandle);
    if (ret != 0)
        bail("FDT: could not append phandle to '%s.iommu-addresses' property: %d\n", name, ret);

    ret = fdt_appendprop_u64(dt, node, "iommu-addresses", iova);
    if (ret != 0)
        bail("FDT: could not append iova to '%s.iommu-addresses' property: %d\n", name, ret);

    ret = fdt_appendprop_u64(dt, node, "iommu-addresses", size);
    if (ret != 0)
        bail("FDT: could not append size to '%s.iommu-addresses' property: %d\n", name, ret);

    return 0;
}

static int dt_device_set_reserved_mem_from_dart(int node, dart_dev_t *dart, const char *name,
                                                uint32_t phandle, u64 paddr, u64 size)
{
    u64 iova = dart_get_mapping(dart, name, paddr, size);
    if (DART_IS_ERR(iova)) {
        printf("ADT: no mapping found for '%s' (0x%012lx iova:0x%08lx)\n", name, paddr, iova);
        return 0;
    }

    return dt_device_set_reserved_mem(node, name, phandle, iova, size);
}

static int dt_get_or_add_reserved_mem(const char *node_name, const char *compat, bool nomap,
                                      u64 paddr, size_t size)
{
    int ret;
    int resv_node = fdt_path_offset(dt, "/reserved-memory");
    if (resv_node < 0)
        bail("FDT: '/reserved-memory' not found\n");

    int node = fdt_subnode_offset(dt, resv_node, node_name);
    if (node < 0) {
        node = fdt_add_subnode(dt, resv_node, node_name);
        if (node < 0)
            bail("FDT: failed to add node '%s' to  '/reserved-memory'\n", node_name);

        uint32_t phandle;
        ret = fdt_generate_phandle(dt, &phandle);
        if (ret)
            bail("FDT: failed to generate phandle: %d\n", ret);

        ret = fdt_setprop_u32(dt, node, "phandle", phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", node_name, ret);
    }

    u64 reg[2] = {cpu_to_fdt64(paddr), cpu_to_fdt64(size)};
    ret = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    if (ret != 0)
        bail("FDT: couldn't set '%s.reg' property: %d\n", node_name, ret);

    ret = fdt_setprop_string(dt, node, "compatible", compat);
    if (ret != 0)
        bail("FDT: couldn't set '%s.compatible' property: %d\n", node_name, ret);

    if (nomap) {
        ret = fdt_setprop_empty(dt, node, "no-map");
        if (ret != 0)
            bail("FDT: couldn't set '%s.no-map' property: %d\n", node_name, ret);
    }

    return node;
}

static int dt_device_add_mem_region(const char *alias, uint32_t phandle, const char *name)
{
    int ret;
    int dev_node = fdt_path_offset(dt, alias);
    if (dev_node < 0)
        bail("FDT: failed to get node for alias '%s'\n", alias);

    ret = fdt_appendprop_u32(dt, dev_node, "memory-region", phandle);
    if (ret != 0)
        bail("FDT: failed to append to 'memory-region' property\n");

    dev_node = fdt_path_offset(dt, alias);
    if (dev_node < 0)
        bail("FDT: failed to update node for alias '%s'\n", alias);

    if (!name)
        return 0;

    ret = fdt_appendprop_string(dt, dev_node, "memory-region-names", name);
    if (ret != 0)
        bail("FDT: failed to append to 'memory-region-names' property\n");

    return 0;
}

static int dt_set_dcp_firmware(const char *alias)
{
    const char *path = fdt_get_alias(dt, alias);

    if (!path)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    if (firmware_set_fdt(dt, node, "apple,firmware-version", &os_firmware) < 0)
        bail("FDT: Could not set apple,firmware-version for %s\n", path);

    const struct fw_version_info *compat;

    switch (os_firmware.version) {
        case V12_3_1:
        case V12_4:
            compat = &fw_versions[V12_3];
            break;
        case V13_5B4:
        case V13_5:
        case V13_6_1:
            compat = &fw_versions[V13_5];
            break;
        case V14_7:
            compat = &fw_versions[V14_7];
            break;
        default:
            compat = &os_firmware;
            break;
    }

    if (firmware_set_fdt(dt, node, "apple,firmware-compat", compat) < 0)
        bail("FDT: Could not set apple,firmware-compat for %s\n", path);

    return 0;
}

struct disp_mapping {
    char region_adt[24];
    char mem_fdt[24];
    bool map_dcp;
    bool map_disp;
    bool map_piodma;
};

struct mem_region {
    u64 paddr;
    u64 size;
};

static int dt_add_reserved_regions(const char *dcp_alias, const char *disp_alias,
                                   const char *piodma_alias, const char *compat,
                                   struct disp_mapping *maps, struct mem_region *region,
                                   u32 num_maps)
{
    int ret = 0;
    dart_dev_t *dart_dcp = NULL, *dart_disp = NULL, *dart_piodma = NULL;
    uint32_t dcp_phandle = 0, disp_phandle = 0, piodma_phandle = 0;

    /* Check for display device aliases, if one is missing assume it is an old DT
     * without display nodes and return without error.
     * Otherwise init each dart and retrieve the node's phandle.
     */
    if (dcp_alias) {
        int dcp_node = fdt_path_offset(dt, dcp_alias);
        if (dcp_node < 0) {
            printf("FDT: could not resolve '%s' alias\n", dcp_alias);
            goto err; // cleanup
        }
        dart_dcp = dt_init_dart_by_node(dcp_node, 0);
        if (!dart_dcp)
            bail_cleanup("FDT: failed to init DART for '%s'\n", dcp_alias);
        dcp_phandle = fdt_get_phandle(dt, dcp_node);
    }

    if (disp_alias) {
        int disp_node = fdt_path_offset(dt, disp_alias);
        if (disp_node < 0) {
            printf("FDT: could not resolve '%s' alias\n", disp_alias);
            goto err; // cleanup
        }
        dart_disp = dt_init_dart_by_node(disp_node, 0);
        if (!dart_disp)
            bail_cleanup("FDT: failed to init DART for '%s'\n", disp_alias);
        disp_phandle = fdt_get_phandle(dt, disp_node);
    }

    if (piodma_alias) {
        int piodma_node = fdt_path_offset(dt, piodma_alias);
        if (piodma_node < 0) {
            printf("FDT: could not resolve '%s' alias\n", piodma_alias);
            goto err; // cleanup
        }

        dart_piodma = dt_init_dart_by_node(piodma_node, 0);
        if (!dart_piodma)
            bail_cleanup("FDT: failed to init DART for '%s'\n", piodma_alias);
        piodma_phandle = fdt_get_phandle(dt, piodma_node);
    }

    for (unsigned i = 0; i < num_maps; i++) {
        const char *name = maps[i].mem_fdt;
        char node_name[64];

        snprintf(node_name, sizeof(node_name), "%s@%lx", name, region[i].paddr);
        int mem_node =
            dt_get_or_add_reserved_mem(node_name, compat, true, region[i].paddr, region[i].size);
        if (mem_node < 0)
            goto err;

        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        if (maps[i].map_dcp && dart_dcp) {
            ret = dt_device_set_reserved_mem_from_dart(mem_node, dart_dcp, node_name, dcp_phandle,
                                                       region[i].paddr, region[i].size);
            if (ret != 0)
                goto err;
        }
        if (maps[i].map_disp && dart_disp) {
            ret = dt_device_set_reserved_mem_from_dart(mem_node, dart_disp, node_name, disp_phandle,
                                                       region[i].paddr, region[i].size);
            if (ret != 0)
                goto err;
        }
        if (maps[i].map_piodma && dart_piodma) {
            ret = dt_device_set_reserved_mem_from_dart(
                mem_node, dart_piodma, node_name, piodma_phandle, region[i].paddr, region[i].size);
            if (ret != 0)
                goto err;
        }

        /* modify device nodes after filling /reserved-memory to avoid
         * reloading mem_node's offset */
        if (maps[i].map_dcp && dcp_alias) {
            ret = dt_device_add_mem_region(dcp_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
        if (maps[i].map_disp && disp_alias) {
            ret = dt_device_add_mem_region(disp_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
        if (maps[i].map_piodma && piodma_alias) {
            ret = dt_device_add_mem_region(piodma_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
    }

    /* enable dart-disp0, it is disabled in device tree to avoid resetting
     * it and breaking display scanout when booting with old m1n1 which
     * does not lock dart-disp0.
     */
    if (disp_alias) {
        int disp_node = fdt_path_offset(dt, disp_alias);

        int dart_disp0 = dt_get_iommu_node(disp_node, 0);
        if (dart_disp0 < 0)
            bail_cleanup("FDT: failed to find 'dart-disp0'\n");

        if (fdt_setprop_string(dt, dart_disp0, "status", "okay") < 0)
            bail_cleanup("FDT: failed to enable 'dart-disp0'\n");
    }
    /* enable dcp* */
    int dcp_node = fdt_path_offset(dt, dcp_alias);
    if (dcp_node < 0 || fdt_setprop_string(dt, dcp_node, "status", "okay") < 0)
        bail_cleanup("FDT: failed to enable '%s'\n", dcp_alias);

err:
    if (dart_dcp)
        dart_shutdown(dart_dcp);
    if (dart_disp)
        dart_shutdown(dart_disp);
    if (dart_piodma)
        dart_shutdown(dart_piodma);

    return ret;
}

static int dt_carveout_reserved_regions(const char *dcp_alias, const char *disp_alias,
                                        const char *piodma_alias, struct disp_mapping *maps,
                                        u32 num_maps)
{
    int ret = 0;

    struct mem_region region[MAX_DISP_MAPPINGS];

    assert(num_maps <= MAX_DISP_MAPPINGS);

    // return early if dcp_alias does not exists
    if (!fdt_get_alias(dt, dcp_alias))
        return 0;

    ret = dt_set_dcp_firmware(dcp_alias);
    if (ret)
        return ret;

    int node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (node < 0)
        bail("ADT: '/chosen/carveout-memory-map' not found\n");

    /* read physical addresses of reserved memory regions */
    /* do this up front to avoid errors after modifying the DT */
    for (unsigned i = 0; i < num_maps; i++) {

        int ret;
        u64 phys_map[2];
        struct disp_mapping *map = &maps[i];
        const char *name = map->region_adt;

        ret = ADT_GETPROP_ARRAY(adt, node, name, phys_map);
        if (ret != sizeof(phys_map))
            bail("ADT: could not get carveout memory '%s'\n", name);
        if (!phys_map[0] || !phys_map[1])
            bail("ADT: carveout memory '%s'\n", name);

        region[i].paddr = phys_map[0];
        region[i].size = phys_map[1];
    }

    return dt_add_reserved_regions(dcp_alias, disp_alias, piodma_alias, "apple,asc-mem", maps,
                                   region, num_maps);
}

static struct disp_mapping disp_reserved_regions_vram[] = {
    // boot framebuffer, mapped to dart-disp0 sid 0 and dart-dcp sid 0/5
    {"vram", "framebuffer", true, true, false},
};

static int dt_vram_reserved_region(const char *dcp_alias, const char *disp_alias)
{
    int ret = 0;
    int adt_path[4];
    struct mem_region region;

    // return early if dcp_alias does not exists
    if (!fdt_get_alias(dt, dcp_alias))
        return 0;

    int node = adt_path_offset_trace(adt, "/vram", adt_path);

    if (node < 0)
        bail("ADT: '/vram' not found\n");

    int pp = 0;
    while (adt_path[pp])
        pp++;
    adt_path[pp + 1] = 0;

    ret = adt_get_reg(adt, adt_path, "reg", 0, &region.paddr, &region.size);
    if (ret < 0)
        bail("ADT: failed to read /vram/reg\n");

    return dt_add_reserved_regions(dcp_alias, disp_alias, NULL, "framebuffer",
                                   disp_reserved_regions_vram, &region, 1);
}

static int dt_reserve_asc_firmware(const char *adt_path, const char *adt_path_alt,
                                   const char *fdt_path, bool remap, u64 base)
{
    int ret = 0;

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0) {
        printf("FDT: '%s' not found\n", fdt_path);
        return 0;
    }

    int node = adt_path_offset(adt, adt_path);
    if (node < 0 && adt_path_alt)
        node = adt_path_offset(adt, adt_path_alt);
    if (node < 0)
        bail("ADT: '%s' not found\n", adt_path);

    uint32_t dev_phandle = fdt_get_phandle(dt, fdt_node);
    if (!dev_phandle) {
        ret = fdt_generate_phandle(dt, &dev_phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, fdt_node, "phandle", dev_phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_path, ret);
    }

    const struct adt_segment_ranges *seg;
    u32 segments_len;

    seg = adt_getprop(adt, node, "segment-ranges", &segments_len);
    if (!seg) {
        /* Nothing loaded it (e.g. SmartIO on the A12's DFU route): the OS does */
        printf("ADT: %s has no firmware segments\n", adt_path);
        return 0;
    }
    unsigned int num_maps = segments_len / sizeof(*seg);

    for (unsigned i = 0; i < num_maps; i++) {
        u64 iova = (remap ? seg->remap : seg->iova) | base;

        char node_name[64];
        snprintf(node_name, sizeof(node_name), "asc-firmware@%lx", seg->phys);

        size_t seg_size = seg->size;
        if (seg->size & (SZ_16K - 1)) {
            printf("ADT: segment %s uses non 16k aligned size: 0x%06zx\n", node_name, seg_size);
            seg_size = ALIGN_UP(seg_size, SZ_16K);
        }

        int mem_node =
            dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", true, seg->phys, seg_size);
        if (mem_node < 0)
            return ret;
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        ret = dt_device_set_reserved_mem(mem_node, node_name, dev_phandle, iova, seg_size);
        if (ret < 0)
            return ret;

        ret = dt_device_add_mem_region(fdt_path, mem_phandle, NULL);
        if (ret < 0)
            return ret;

        seg++;
    }

    return 0;
}

static const char dcpext_aliases[][8] = {
    "dcpext",  "dcpext0", "dcpext1", "dcpext2", "dcpext3",
    "dcpext4", "dcpext5", "dcpext6", "dcpext7",
};

static int dt_reserve_dcpext_firmware(void)
{
    /* reserve asc for all  */
    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        const char *dcpext_alias = dcpext_aliases[n];
        char adt_path[48];

        snprintf(adt_path, sizeof(adt_path) - 1, "/arm-io/%s/iop-%s-nub", dcpext_alias,
                 dcpext_alias);
        adt_path[sizeof(adt_path) - 1] = '\0';

        if (adt_path_offset(adt, adt_path) < 0)
            continue;

        int dcpext_node = fdt_path_offset(dt, dcpext_alias);
        if (dcpext_node < 0)
            continue;

        int ret = dt_reserve_asc_firmware(adt_path, NULL, dcpext_alias, true, 0);
        if (ret < 0)
            bail("FDT: reserving ASC firmware for %s failed!\n", dcpext_alias);

        ret = dt_set_dcp_firmware(dcpext_alias);
        if (ret)
            continue;

        // refresh dcpext_node
        dcpext_node = fdt_path_offset(dt, dcpext_alias);
        if ((dcpext_node < 0) || (fdt_setprop_string(dt, dcpext_node, "status", "okay") < 0))
            printf("FDT: failed to enable '%s'\n", dcpext_alias);
    }

    return 0;
}

static struct disp_mapping disp_reserved_regions_t8103[] = {
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
};

static struct disp_mapping dcpext_reserved_regions_t8103[] = {
    {"region-id-73", "dcpext_data", true, false, false},
    {"region-id-74", "region74", true, false, false},
};

static struct disp_mapping disp_reserved_regions_t8112[] = {
    {"region-id-49", "asc-firmware", true, false, false},
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 5 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
};

static struct disp_mapping disp_reserved_regions_t600x[] = {
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
    // used on M1 Pro/Max/Ultra, mapped to dcp and disp0
    {"region-id-157", "region157", true, true, false},
};

#define MAX_DCPEXT 8

static struct disp_mapping dcpext_reserved_regions_t600x[MAX_DCPEXT][2] = {
    {
        {"region-id-73", "dcpext0_data", true, false, false},
        {"region-id-74", "", true, false, false},
    },
    {
        {"region-id-88", "dcpext1_data", true, false, false},
        {"region-id-89", "region89", true, false, false},
    },
    {
        {"region-id-111", "dcpext2_data", true, false, false},
        {"region-id-112", "region112", true, false, false},
    },
    {
        {"region-id-119", "dcpext3_data", true, false, false},
        {"region-id-120", "region120", true, false, false},
    },
    {
        {"region-id-127", "dcpext4_data", true, false, false},
        {"region-id-128", "region128", true, false, false},
    },
    {
        {"region-id-135", "dcpext5_data", true, false, false},
        {"region-id-136", "region136", true, false, false},
    },
    {
        {"region-id-143", "dcpext6_data", true, false, false},
        {"region-id-144", "region144", true, false, false},
    },
    {
        {"region-id-151", "dcpext7_data", true, false, false},
        {"region-id-152", "region152", true, false, false},
    },
};

static struct disp_mapping disp_reserved_regions_t602x[] = {
    {"region-id-49", "asc-firmware", true, false, false},
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
    // used on M1 Pro/Max/Ultra, mapped to dcp and disp0
    {"region-id-157", "region157", true, true, false},
};

static int dt_set_display(void)
{
    /* lock dart-disp0 to prevent old software from resetting it */
    dart_lock_adt("/arm-io/dart-disp0", 0);

    /* Add "/reserved-memory" nodes with iommu mapping and link them to their
     * devices. The memory is already excluded from usable RAM so these nodes
     * are only required to inform the OS about the existing mappings.
     * Required for disp0, dcp and all dcpext.
     * Checks for dcp* / disp*_piodma / disp* aliases and fails silently if
     * they are missing. */

    int ret = 0;

    if (!fdt_node_check_compatible(dt, 0, "apple,t8103")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", "disp0_piodma",
                                           disp_reserved_regions_t8103,
                                           ARRAY_SIZE(disp_reserved_regions_t8103));
        if (ret)
            return ret;

        ret = dt_carveout_reserved_regions("dcpext", NULL, NULL, dcpext_reserved_regions_t8103,
                                           ARRAY_SIZE(dcpext_reserved_regions_t8103));
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t8112")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", "disp0_piodma",
                                           disp_reserved_regions_t8112,
                                           ARRAY_SIZE(disp_reserved_regions_t8112));
        if (ret)
            return ret;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6000") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6001") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6002")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", "disp0_piodma",
                                           disp_reserved_regions_t600x,
                                           ARRAY_SIZE(disp_reserved_regions_t600x));
        if (ret)
            return ret;

        if (os_firmware.version >= V13_5) {
            for (int n = 0; n < MAX_DCPEXT && ret == 0; n++) {
                char dcpext_alias[16];

                snprintf(dcpext_alias, sizeof(dcpext_alias), "dcpext%d", n);
                ret = dt_carveout_reserved_regions(dcpext_alias, NULL, NULL,
                                                   dcpext_reserved_regions_t600x[n],
                                                   ARRAY_SIZE(dcpext_reserved_regions_t600x[n]));
            }
        }
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6020") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6021")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", "disp0_piodma",
                                           disp_reserved_regions_t602x,
                                           ARRAY_SIZE(disp_reserved_regions_t602x));
        if (ret)
            return ret;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6022")) {
        /* noop */
    } else {
        printf("FDT: unknown compatible, skip display reserved-memory setup\n");
        return 0;
    }
    if (ret)
        return ret;

    /*
     * Ignore errors for dcpext firmware reservation, nodes should be disabled
     * if the reservation fails allowing basic operation with just dcp.
     */
    if (!fdt_node_check_compatible(dt, 0, "apple,t8112") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6020") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6021") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6022"))
        dt_reserve_dcpext_firmware();

    const display_config_t *disp_cfg = display_get_config();

    if (disp_cfg)
        return dt_vram_reserved_region(disp_cfg->dcp_alias, "disp0");
    else
        return dt_vram_reserved_region("dcp", "disp0");
}

static const char *excluded_pmp_props[] = {
    "compatible",    "AAPL,phandle",    "region-base", "region-size",
    "segment-names", "segment-ranges",  "pre-loaded",  "firmware-name",
    "dram-capacity", "coredump-enable", "name",        NULL,
};

static bool skip_pmp_prop(const char *prop_name)
{
    for (int i = 0; excluded_pmp_props[i]; i++)
        if (!strcmp(prop_name, excluded_pmp_props[i]))
            return true;
    return false;
}

static int dt_set_pmp(void)
{
    int pmp_node = fdt_path_offset(dt, "pmp");
    if (pmp_node < 0) {
        printf("FDT: pmp not found in devtree\n");
        return 0;
    }
    int chosen_anode = adt_path_offset(adt, "/chosen");
    if (chosen_anode < 0)
        bail("ADT: /chosen not found \n");
    int pmp_iop_anode = adt_path_offset(adt, "/arm-io/pmp/iop-pmp-nub");
    if (pmp_iop_anode < 0)
        bail("ADT: /arm-io/pmp/iop-pmp-nub not found \n");

    u32 board_id, dram_vendor_id, dram_capacity = 0xFFFFFFFF;
    if (ADT_GETPROP(adt, chosen_anode, "board-id", &board_id) < 0)
        bail("ADT: failed to get board id\n");
    if (ADT_GETPROP(adt, chosen_anode, "dram-vendor-id", &dram_vendor_id) < 0)
        bail("ADT: failed to get dram vendor id\n");
    ADT_GETPROP(adt, pmp_iop_anode, "dram-capacity", &dram_capacity);

    if (fdt_setprop_u32(dt, pmp_node, "apple,board-id", board_id))
        bail("FDT: failed to set board id\n");
    if (fdt_setprop_u32(dt, pmp_node, "apple,dram-vendor-id", dram_vendor_id))
        bail("FDT: failed to set dram vendor id\n");
    if (dram_capacity != 0xFFFFFFFF &&
        fdt_setprop_u32(dt, pmp_node, "apple,dram-capacity", dram_capacity))
        bail("FDT: failed to set dram capacity\n");

    ADT_FOREACH_PROPERTY(adt, pmp_iop_anode, prop)
    {
        if (skip_pmp_prop(prop->name))
            continue;
        char prop_name[128];
        snprintf(prop_name, sizeof(prop_name), "apple,tunable-%s", prop->name);
        if (fdt_setprop(dt, pmp_node, prop_name, prop->value, prop->size))
            bail("FDT: failed to transfer pmp tunable");
    }
    pmp_node = fdt_path_offset(dt, "pmp");
    fdt_setprop_string(dt, pmp_node, "status", "okay");
    return 0;
}

static int dt_set_sep(void)
{
    const char *path = fdt_get_alias(dt, "sep");
    if (path == NULL) {
        printf("FDT: sep alias not found in devtree\n");
        return 0;
    }

    int anode_mmap = adt_path_offset(adt, "/chosen/memory-map");
    if (anode_mmap < 0)
        bail("ADT: /chosen/memory-map not found \n");

    u64 phys_map[2];
    size_t ret = ADT_GETPROP_ARRAY(adt, anode_mmap, "SEPFW", phys_map);
    if (ret != sizeof(phys_map))
        bail("ADT: could not get sepfw memory\n");

    const char *node_name = "sep-firmware";
    int mem_node =
        dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", false, phys_map[0], phys_map[1]);
    if (mem_node < 0)
        bail("FDT: failed to reserve sepfw");

    uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);
    ret = dt_device_add_mem_region(path, mem_phandle, "sepfw");
    if (ret < 0)
        bail("FDT: failed to add sepfw region");

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: sep not not found in devtree\n");

    int anode_manifest = adt_path_offset(adt, "/chosen/boot-object-manifests");
    if (anode_manifest < 0)
        bail("ADT: /chosen/boot-object-manifests not found \n");

    ret = ADT_GETPROP_ARRAY(adt, anode_manifest, "lpol", phys_map);
    if (ret != sizeof(phys_map))
        bail("ADT: could not get local policy\n");
    fdt_setprop(dt, node, "local-policy-manifest", (void *)phys_map[0], phys_map[1]);

    ret = ADT_GETPROP_ARRAY(adt, anode_manifest, "ibot", phys_map);
    if (ret != sizeof(phys_map))
        bail("ADT: could not get iboot manifest\n");
    fdt_setprop(dt, node, "iboot-manifest", (void *)phys_map[0], phys_map[1]);

    return 0;
}

static int dt_set_smc(void)
{
    const char *region;
    int reboot_node;
    char smc_reboot[32];
    int ret;

    const char *path = fdt_get_alias(dt, "smc");
    if (path == NULL)
        return 0;

    snprintf(smc_reboot, 32, "%s/reboot", path);

    if ((reboot_node = fdt_path_offset(dt, smc_reboot)) < 0)
        return 0;

    if (fdt_node_check_compatible(dt, reboot_node, "apple,t8015-smc-reboot"))
        return 0;

    if (!(region = adt_getprop(adt, 0, "region-info", NULL))) {
        printf("ADT: could not get region-info\n");
        return 0;
    }

    if (strcmp(region, "CH/A")) // PRC
        return 0;

    ret = fdt_setprop_empty(dt, reboot_node, "prc-poweroff");

    if (ret)
        bail("FDT: could not set %s.prc-poweroff\n", smc_reboot);

    return 0;
}

static int dt_set_sio_fwdata(const char *adt_path, const char *fdt_alias)
{
    int node = fdt_path_offset(dt, fdt_alias);
    if (node < 0) {
        printf("FDT: '%s' node not found\n", fdt_alias);
        return 0;
    }

    int phandle = fdt_get_phandle(dt, node);
    uint32_t max_phandle;
    int ret = fdt_find_max_phandle(dt, &max_phandle);
    if (ret)
        bail("FDT: failed to get max phandle: %d\n", ret);

    if (!phandle) {
        phandle = ++max_phandle;
        ret = fdt_setprop_u32(dt, node, "phandle", phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_alias, ret);
    }

    struct sio_data *siodata = sio_setup_fwdata(adt_path);
    if (!siodata)
        bail("FDT: failed to set up SIO(%s) firmware data\n", adt_path);

    for (int i = 0; i < siodata->num_fwdata; i++) {
        struct sio_mapping *mapping = &siodata->fwdata[i];

        char node_name[64];
        snprintf(node_name, sizeof(node_name), "sio-firmware-data@%lx", mapping->phys);

        int mem_node = dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", true, mapping->phys,
                                                  mapping->size);
        if (mem_node < 0)
            return ret;
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        int ret =
            dt_device_set_reserved_mem(mem_node, node_name, phandle, mapping->iova, mapping->size);
        if (ret < 0)
            return ret;

        ret = dt_device_add_mem_region(fdt_alias, mem_phandle, NULL);
        if (ret < 0)
            return ret;
    }

    node = fdt_path_offset(dt, fdt_alias);
    if (node < 0)
        bail_cleanup("FDT: '%s' not found\n", fdt_alias);

    for (int i = 0; i < siodata->num_fwparams; i++) {
        struct sio_fwparam *param = &siodata->fwparams[i];

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params", param->key))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params", param->value))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");
    }

err:
    free(siodata);
    return 0;
}

static int dt_setup_sio(void)
{
    static const char *sio_names[2] = {"sio", "sio1"};

    for (size_t i = 0; i < ARRAY_SIZE(sio_names); i++) {

        int node = fdt_path_offset(dt, sio_names[i]);
        if (node < 0)
            continue;

        char adt_path[16];
        snprintf(adt_path, sizeof(adt_path), "/arm-io/%s", sio_names[i]);

        /* Only a firmware the boot loader started can be used: leave it off otherwise */
        int adt_node = adt_path_offset(adt, adt_path);
        if (adt_node < 0 || !adt_getprop(adt, adt_node, "segment-ranges", NULL)) {
            printf("FDT: %s has no resident firmware, leaving it disabled\n", sio_names[i]);
            continue;
        }

        if (dt_reserve_asc_firmware(adt_path, NULL, sio_names[i], true, 0))
            continue;
        if (dt_set_sio_fwdata(adt_path, sio_names[i]))
            continue;

        node = fdt_path_offset(dt, sio_names[i]);
        fdt_setprop_string(dt, node, "status", "okay");
    }

    return 0;
}

/*
 * The A12's GPU (gfx-asc, /arm-io/sgx): iBoot loads its firmware when the boot
 * chain hands it the GFX image, as it does on iOS, and then lists the
 * firmware's buffers in /arm-io/gfx-asc segment-ranges. Reserve those, pass
 * the live performance tables and every 4-byte gpu-* power-policy word of
 * /arm-io/sgx (iBoot fills the tables at boot; boards differ in which policy
 * words they carry), and enable the coprocessor and its mailbox. Without
 * segment-ranges nothing loaded the firmware and both stay disabled, as they
 * do when a segment fails its checks; the boot goes on. Performance tables
 * that are absent or fail their checks are left out and the GPU still starts.
 */
#define GFX_MAX_SEGMENTS 256
#define GFX_MAX_STATES   16
#define GFX_MAX_TABLES   8
#define GFX_MAX_POLICY   64

static bool gfx_segments_ok(const struct adt_segment_ranges *seg, unsigned int n)
{
    u64 dram = 0x800000000, dram_size = mem_size_actual;
    int achosen = adt_path_offset(adt, "/chosen");
    if (achosen >= 0) {
        ADT_GETPROP(adt, achosen, "dram-base", &dram);
        ADT_GETPROP(adt, achosen, "dram-size", &dram_size);
    }
    if (!dram_size || dram + dram_size < dram) {
        printf("FDT: gfxasc: invalid DRAM extent\n");
        return false;
    }

    for (unsigned int i = 0; i < n; i++) {
        u64 start = seg[i].phys, size = ALIGN_UP((u64)seg[i].size, SZ_16K);
        if (!seg[i].size || (start & (SZ_16K - 1)) || start < dram || start + size < start ||
            start + size > dram + dram_size || seg[i].iova + size < seg[i].iova) {
            printf("FDT: gfxasc: invalid firmware segment %u\n", i);
            return false;
        }
        for (unsigned int j = 0; j < i; j++) {
            u64 other_end = seg[j].phys + ALIGN_UP((u64)seg[j].size, SZ_16K);
            if (start < other_end && seg[j].phys < start + size) {
                printf("FDT: gfxasc: overlapping firmware segments %u/%u\n", i, j);
                return false;
            }
        }
        printf("FDT: gfxasc: segment %u: PA 0x%lx IOVA 0x%lx size 0x%lx flags 0x%x\n", i, start,
               seg[i].iova, size, seg[i].unk);
    }
    return true;
}

static int dt_setup_gfx(void)
{
    if (fdt_path_offset(dt, "gfxasc") < 0)
        return 0;

    int asc = adt_path_offset(adt, "/arm-io/gfx-asc");
    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    u32 len = 0;
    const struct adt_segment_ranges *seg =
        asc < 0 ? NULL : adt_getprop(adt, asc, "segment-ranges", &len);
    if (!seg || !len || len % sizeof(*seg) || len / sizeof(*seg) > GFX_MAX_SEGMENTS) {
        printf("FDT: gfxasc: no GFX segments, leaving it disabled\n");
        return 0;
    }
    unsigned int n = len / sizeof(*seg);
    if (sgx < 0 || !gfx_segments_ok(seg, n))
        return 0;

    /*
     * The live performance tables, for a driver that programs the GPU's
     * power policy itself (the 21B91 backend). The GPU starts without them
     * (the 20G81 backend needs only the segments): tables that are absent or
     * fail a check are left out, never published half-checked.
     */
    u32 count = 0, tables = 0, states = 0, core_len = 0, sram_len = 0, expected = 0;
    const u32 *core = NULL, *sram = NULL;
    bool have_tables = ADT_GETPROP(adt, sgx, "gpu-num-perf-states", &states) == 4 &&
                       ADT_GETPROP(adt, sgx, "perf-state-count", &count) == 4 &&
                       ADT_GETPROP(adt, sgx, "perf-state-table-count", &tables) == 4 &&
                       count >= 2 && count <= GFX_MAX_STATES && states + 1 == count && tables &&
                       tables <= GFX_MAX_TABLES;
    if (have_tables) {
        core = adt_getprop(adt, sgx, "perf-states", &core_len);
        sram = adt_getprop(adt, sgx, "perf-states-sram", &sram_len);
        expected = count * tables * 8;
        have_tables = core && sram && core_len == expected && sram_len == expected;
    }

    /* Boot-only and not reentrant: keep the bounded scratch off the stack */
    static fdt32_t core_be[GFX_MAX_STATES * GFX_MAX_TABLES * 2];
    static fdt32_t sram_be[GFX_MAX_STATES * GFX_MAX_TABLES * 2];
    for (u32 t = 0; have_tables && t < tables; t++) {
        for (u32 i = 0; have_tables && i < count; i++) {
            u32 k = 2 * (t * count + i), freq = core[k];
            if (freq != sram[k] || freq != core[2 * i] || !core[k + 1] || !sram[k + 1] ||
                (i == 0 ? freq != 0 : freq <= core[k - 2]) || freq % 1000000) {
                have_tables = false;
                break;
            }
            core_be[k] = cpu_to_fdt32(freq);
            core_be[k + 1] = cpu_to_fdt32(core[k + 1]);
            sram_be[k] = cpu_to_fdt32(freq);
            sram_be[k + 1] = cpu_to_fdt32(sram[k + 1]);
        }
    }
    if (!have_tables)
        printf("FDT: gfxasc: no valid live performance tables, passing the segments only\n");

    /*
     * Every 4-byte gpu-* word as the ADT has it (some are IEEE-754 bit
     * patterns): absent stays absent, so the driver applies its own defaults
     * only where a board's ADT has none.
     */
    static char policy_names[GFX_MAX_POLICY][48];
    static fdt32_t policy_words[GFX_MAX_POLICY];
    unsigned int policies = 0;
    ADT_FOREACH_PROPERTY(adt, sgx, prop)
    {
        if (strncmp(prop->name, "gpu-", 4) || prop->size != sizeof(u32))
            continue;
        if (policies == GFX_MAX_POLICY) {
            printf("FDT: gfxasc: too many policy words, leaving it disabled\n");
            return 0;
        }
        u32 word;
        memcpy(&word, prop->value, sizeof(word));
        snprintf(policy_names[policies], sizeof(policy_names[policies]), "apple,g11-policy-%s",
                 prop->name);
        policy_words[policies++] = cpu_to_fdt32(word);
    }

    if (dt_reserve_asc_firmware("/arm-io/gfx-asc", NULL, "gfxasc", false, 0)) {
        printf("FDT: gfxasc: could not reserve the firmware, leaving it disabled\n");
        return 0;
    }

    /* Node offsets move with every FDT change: look the node up each time */
#define GFX_PROP(name, value, bytes)                                                               \
    do {                                                                                           \
        int gpu = fdt_path_offset(dt, "gfxasc");                                                   \
        if (gpu < 0 || fdt_setprop(dt, gpu, name, value, bytes))                                   \
            bail("FDT: gfxasc: cannot set %s\n", name);                                            \
    } while (0)
    GFX_PROP("apple,segment-ranges", seg, len);
    if (have_tables) {
        GFX_PROP("apple,g11-core-perf-states", core_be, expected);
        GFX_PROP("apple,g11-sram-perf-states", sram_be, expected);
        fdt32_t v = cpu_to_fdt32(count);
        GFX_PROP("apple,g11-state-count", &v, sizeof(v));
        v = cpu_to_fdt32(tables);
        GFX_PROP("apple,g11-table-count", &v, sizeof(v));
    }
    for (unsigned int i = 0; i < policies; i++)
        GFX_PROP(policy_names[i], &policy_words[i], sizeof(policy_words[i]));
    GFX_PROP("status", "okay", sizeof("okay"));
#undef GFX_PROP

    int gpu = fdt_path_offset(dt, "gfxasc");
    const fdt32_t *mbox = fdt_getprop(dt, gpu, "mboxes", NULL);
    int mb = mbox ? fdt_node_offset_by_phandle(dt, fdt32_to_cpu(*mbox)) : -1;
    if (mb < 0 || fdt_setprop_string(dt, mb, "status", "okay"))
        bail("FDT: gfxasc: cannot enable its mailbox\n");

    printf("FDT: gfxasc: %u firmware segments, %u states in %u tables, %u policy words\n", n,
           have_tables ? count : 0, have_tables ? tables : 0, policies);
    return 0;
}

struct isp_segment_ranges {
    u64 phys;
    u64 iova;
    u64 remap;
    u32 size;
    u32 unk;
} PACKED;

static int dt_set_isp_fwdata(void)
{
    const char *fdt_path = "isp";
    int ret = 0;

    u64 phys, iova, size;

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0) {
        printf("FDT: '%s' not found\n", fdt_path);
        return 0;
    }

    if (firmware_set_fdt(dt, fdt_node, "apple,firmware-version", &os_firmware) < 0)
        bail("FDT: Could not set apple,firmware-version for %s\n", fdt_path);

    const struct fw_version_info *compat;

    switch (os_firmware.version) {
        case V13_6_1:
            compat = &fw_versions[V13_5];
            break;
        default:
            compat = &os_firmware;
            break;
    }

    if (firmware_set_fdt(dt, fdt_node, "apple,firmware-compat", compat) < 0)
        bail("FDT: Could not set apple,firmware-compat for %s\n", fdt_path);

    if (isp_get_heap(&phys, &iova, &size)) {
        const char *status = fdt_getprop(dt, fdt_node, "status", NULL);

        if (!status || strcmp(status, "disabled")) {
            printf("FDT: ISP enabled but not initialized, disabling\n");
            if (fdt_setprop_string(dt, fdt_node, "status", "disabled") < 0)
                bail("FDT: failed to set status property of ISP\n");
        }

        return 0;
    }

    int adt_node = adt_path_offset(adt, "/arm-io/isp");
    if (adt_node < 0)
        adt_node = adt_path_offset(adt, "/arm-io/isp0");
    if (adt_node < 0)
        return 0;

    uint32_t dev_phandle = fdt_get_phandle(dt, fdt_node);
    if (!dev_phandle) {
        ret = fdt_generate_phandle(dt, &dev_phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, fdt_node, "phandle", dev_phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_path, ret);
    }

    int mem_node = dt_get_or_add_reserved_mem("isp-heap", "apple,asc-mem", true, phys, size);
    if (mem_node < 0)
        return ret;

    ret = dt_device_set_reserved_mem(mem_node, "isp-heap", dev_phandle, iova, size);
    if (ret < 0)
        return ret;

    return 0;
}

static int dt_set_asp_fwdata(void)
{
    /* to avoid generating noise on A9+, check ADT first */
    int adt_node = adt_path_offset(adt, "/arm-io/ans");
    if (adt_node < 0)
        return 0;

    const char *fdt_path = "asp";
    int ret = 0;

    u64 phys, iova, size;

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0) {
        printf("FDT: '%s' not found\n", fdt_path);
        return 0;
    }

    uint32_t dev_phandle = fdt_get_phandle(dt, fdt_node);
    if (!dev_phandle) {
        ret = fdt_generate_phandle(dt, &dev_phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, fdt_node, "phandle", dev_phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_path, ret);
    }

    int fw_node = adt_first_child_offset(adt, adt_node);
    if (!fw_node)
        bail("ADT: IOP Firmware node not found\n");

    if (!akf_fw_get_region(fw_node, &phys, &iova, &size))
        return -1;

    int mem_node = dt_get_or_add_reserved_mem("ans-firmware", "apple,iop-mem", true, phys, size);
    if (mem_node < 0)
        return ret;

    ret = dt_device_set_reserved_mem(mem_node, "firmware", dev_phandle, iova, size);
    if (ret < 0)
        return ret;

    return 0;
}

static int dt_disable_missing_devs(const char *adt_prefix, const char *dt_prefix, int max_devs,
                                   int regnum)
{
    int ret = -1;
    int adt_prefix_len = strlen(adt_prefix);
    int dt_prefix_len = strlen(dt_prefix);

    int acnt = 0, phcnt = 0;
    u64 *addrs = calloc(max_devs, sizeof(u64));
    u32 *phandles = calloc(max_devs * 5, sizeof(u32)); // Allow up to 5 extra nodes per device
    if (!addrs || !phandles)
        bail_cleanup("FDT: out of memory\n");

    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io", path);
    if (node < 0)
        bail_cleanup("ADT: /arm-io not found\n");

    int pp = 0;
    while (path[pp])
        pp++;
    path[pp + 1] = 0;

    u32 die_count;
    if (ADT_GETPROP(adt, node, "die-count", &die_count) < 0) {
        die_count = 1;
    }
    if (die_count > 8) {
        printf("ADT: limiting die-count from %u to 8\n", die_count);
        die_count = 8;
    }

    /* Find ADT registers */
    ADT_FOREACH_CHILD(adt, node)
    {
        const char *name = adt_get_name(adt, node);
        const char *match = name;

        /* The AP also drives I2C buses named smc-i2cN on the A12. */
        if (!strcmp(adt_prefix, "i2c") && !strncmp(name, "smc-", 4))
            match += 4;
        if (strncmp(match, adt_prefix, adt_prefix_len))
            continue;

        /* Numbered (usb-drd0, usb-drd1, ...) or a single unnumbered node: the
           A13 ADT (N104) has just "usb-drd" */
        char suffix = match[adt_prefix_len];
        if (suffix && (suffix < '0' || suffix > '9'))
            continue;

        if (acnt >= max_devs)
            bail_cleanup("ADT: too many %s devices\n", adt_prefix);
        path[pp] = node;
        if (adt_get_reg(adt, path, "reg", regnum, &addrs[acnt++], NULL) < 0)
            bail_cleanup("Error getting /arm-io/%s regs\n", name);
    }

    for (u32 die = 0; die < die_count; ++die) {
        char path[32] = "/soc";

        if (die_count > 1) {
            // pre-linux submission multi-die path
            // can probably removed the next time someone read this comment.
            snprintf(path, sizeof(path), "/soc/die%u", die);
            int die_node = fdt_path_offset(dt, path);
            if (die_node < 0) {
                /* this should use aliases for the soc nodes */
                u64 die_unit_addr = die * PMGR_DIE_OFFSET + 0x200000000;
                snprintf(path, sizeof(path), "/soc@%lx", die_unit_addr);
            }
        }

        int soc = fdt_path_offset(dt, path);
        if (soc < 0)
            bail("FDT: %s node not found in devtree\n", path);

        // parse ranges for address translation
        struct dt_ranges_tbl ranges[DT_MAX_RANGES] = {0};
        dt_parse_ranges(dt, soc, ranges);

        /* Disable primary devices */
        fdt_for_each_subnode(node, dt, soc)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            if (strncmp(name, dt_prefix, dt_prefix_len))
                continue;

            const fdt64_t *reg = fdt_getprop(dt, node, "reg", NULL);
            if (!reg)
                bail_cleanup("FDT: failed to get reg property of %s\n", name);

            u64 addr = dt_translate(ranges, reg);

            int i;
            for (i = 0; i < acnt; i++)
                if (addrs[i] == addr)
                    break;
            if (i < acnt)
                continue;

            int iommus_size;
            const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &iommus_size);
            if (iommus) {
                if (iommus_size & 7 || iommus_size > 4 * 8) {
                    printf("FDT: bad iommus property for %s/%s\n", path, name);
                } else {
                    for (int i = 0; i < iommus_size / 8; i++)
                        phandles[phcnt++] = fdt32_ld(&iommus[i * 2]);
                }
            }

            int phys_size;
            const fdt32_t *phys = fdt_getprop(dt, node, "phys", &phys_size);
            if (phys) {
                if (phys_size & 7 || phys_size > 4 * 8) {
                    printf("FDT: bad phys property for %s/%s\n", path, name);
                } else {
                    for (int i = 0; i < phys_size / 8; i++)
                        phandles[phcnt++] = fdt32_ld(&phys[i * 2]);
                }
            }

            const char *status = fdt_getprop(dt, node, "status", NULL);
            if (!status || strcmp(status, "disabled")) {
                printf("FDT: Disabling missing device %s/%s\n", path, name);

                if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
                    bail_cleanup("FDT: failed to set status property of %s/%s\n", path, name);
            }

            // disable child devices
            int child;
            fdt_for_each_subnode(child, dt, node)
            {
                if (fdt_setprop_string(dt, child, "status", "disabled") < 0) {
                    const char *child_name = fdt_get_name(dt, child, NULL);
                    bail_cleanup("FDT: failed to set status property of %s/%s/%s\n", path, name,
                                 child_name);
                }
            }
        }

        /* Disable secondary devices */
        fdt_for_each_subnode(node, dt, soc)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            u32 phandle = fdt_get_phandle(dt, node);
            if (!phandle)
                continue;

            for (int i = 0; i < phcnt; i++) {
                if (phandles[i] != phandle)
                    continue;

                phandles[i] = 0;

                const char *status = fdt_getprop(dt, node, "status", NULL);
                if (status && !strcmp(status, "disabled"))
                    continue;

                printf("FDT: Disabling secondary device %s/%s (%d)\n", path, name, phandle);

                if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
                    bail_cleanup("FDT: failed to set status property of %s/%s\n", path, name);
            }
        }
    }

    for (int i = 0; i < phcnt; i++) {
        if (!phandles[i])
            continue;

        int node = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (node < 0)
            bail_cleanup("FDT: failed to find secondary phandle %d\n", phandles[i]);

        const char *name = fdt_get_name(dt, node, NULL);

        // Should be usb-pd/connector/ports/port/endpoint
        if (!strcmp(name, "endpoint")) {
            for (int i = 0; i < 4; i++)
                if (node >= 0)
                    node = fdt_parent_offset(dt, node);
            if (node < 0) {
                printf("FDT: failed to walk up from endpoint phandle %d\n", phandles[i]);
                continue;
            }
            name = fdt_get_name(dt, node, NULL);
            if (strncmp(name, "usb-pd", 6)) {
                printf("FDT: unexpected secondary device %s walking up from endpoint\n", name);
                continue;
            }
        } else {
            printf("FDT: unexpected secondary device %s (%d)\n", name, phandles[i]);
            continue;
        }

        const char *status = fdt_getprop(dt, node, "status", NULL);
        if (status && !strcmp(status, "disabled"))
            continue;

        printf("FDT: Disabling secondary device %s\n", name);

        if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
            bail_cleanup("FDT: failed to set status property of %s\n", name);
        break;
    }

    ret = 0;
err:
    free(phandles);
    free(addrs);

    return ret;
}

__attribute__((unused)) static int dt_transfer_virtios(void)
{
    int path[3];
    path[0] = adt_path_offset(adt, "/arm-io/");
    if (path[0] < 0)
        bail("ADT: /arm-io not found\n");

    int aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic2");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,t8122-aic3");
    if (aic < 0)
        bail("FDT: failed to find AIC node\n");

    u32 aic_phandle = fdt_get_phandle(dt, aic);
    const fdt32_t *ic_prop = fdt_getprop(dt, aic, "#interrupt-cells", NULL);
    u32 intcells = 0;
    if (ic_prop)
        intcells = fdt32_ld(ic_prop);
    if (intcells < 3 || intcells > 4)
        bail("FDT: bad '#interrupt-cells' on AIC node (%d)\n", intcells);

    for (u32 i = 0; i < 16; i++) {
        char name[16], fullname[32];
        snprintf(name, sizeof(name) - 1, "virtio%d", i);

        path[1] = adt_subnode_offset(adt, path[0], name);
        if (path[1] < 0)
            break;
        path[2] = 0;

        u64 addr, size;
        if (adt_get_reg(adt, path, "reg", 0, &addr, &size) < 0)
            bail("ADT: error getting /arm-io/%s regs\n", name);

        u32 irq;
        ADT_GETPROP(adt, path[1], "interrupts", &irq);

        snprintf(fullname, sizeof(fullname) - 1, "virtio@%lx", addr);
        printf("FDT: Adding %s found in ADT\n", name);

        int fnode = fdt_add_subnode(dt, 0, fullname);
        if (fnode < 0)
            bail("FDT: failed to create %s\n", fullname);

        if (fdt_setprop_string(dt, fnode, "compatible", "virtio,mmio"))
            bail("FDT: couldn't set %s.compatible\n", fullname);

        fdt64_t reg[2];
        fdt64_st(reg + 0, addr);
        fdt64_st(reg + 1, size);
        if (fdt_setprop(dt, fnode, "reg", reg, sizeof(reg)))
            bail("FDT: couldn't set %s.reg\n", fullname);

        if (fdt_setprop_u32(dt, fnode, "interrupt-parent", aic_phandle))
            bail("FDT: couldn't set %s.interrupt-parent\n", fullname);

        fdt32_t intprop[4];
        fdt32_st(intprop + 0, 0); // AIC_IRQ
        fdt32_st(intprop + 1, 0);
        fdt32_st(intprop + intcells - 2, irq);
        fdt32_st(intprop + intcells - 1, 4); // IRQ_TYPE_LEVEL_HIGH
        if (fdt_setprop(dt, fnode, "interrupts", intprop, 4 * intcells))
            bail("FDT: couldn't set %s.interrupts\n", fullname);
    }

    return 0;
}

/*
 * Remove unneeded apple,always-on from unused memory channels on T8012.
 * This is needed because the amount of memory and the amount of used
 * memory channels depends on the storage configuration of the host Mac
 * and can only be determined at runtime.
 */
static int dt_set_pmgr(void)
{
    if (chip_id != T8012)
        return 0;

    if (mem_size_actual > 0x40000000)
        return 0;

    int pmgr_node = fdt_path_offset(dt, "/soc/power-management@20e000000");
    if (pmgr_node < 0) {
        printf("FDT: Failed to find pmgr node\n");
        return 0;
    }

    int dcs2_node = fdt_path_offset(dt, "/soc/power-management@20e000000/power-controller@80258");
    if (dcs2_node < 0)
        bail("FDT: failed to find ps_dcs2 node\n");

    /* Allow failure */
    fdt_delprop(dt, dcs2_node, "apple,always-on");

    int dcs3_node = fdt_path_offset(dt, "/soc/power-management@20e000000/power-controller@80260");
    if (dcs3_node < 0)
        bail("FDT: failed to find ps_dcs3 node\n");

    /* Allow failure */
    fdt_delprop(dt, dcs3_node, "apple,always-on");

    return 0;
}

void kboot_set_initrd(void *start, size_t size)
{
    initrd_start = start;
    initrd_size = size;
}

/*
 * A ramdisk iBoot loaded as well (`irecovery -c ramdisk`, an rdsk image) is a
 * second initramfs: iBoot notes it in /chosen/memory-map as RAMDisk, below
 * top_of_kernel_data (so below m1n1's heap). Copy it right after the first
 * one; Linux unpacks both, the zeros between them skipped. The kernel image
 * itself stays small -- iBoot refuses a large rkrn.
 */
static void kboot_append_iboot_ramdisk(void)
{
    int node = adt_path_offset(adt, "/chosen/memory-map");
    u64 rd[2];

    if (node < 0 || ADT_GETPROP_ARRAY(adt, node, "RAMDisk", rd) != sizeof(rd) || !rd[1])
        return;
    if (rd[0] >= cur_boot_args.virt_base)
        rd[0] = rd[0] - cur_boot_args.virt_base + cur_boot_args.phys_base;
    printf("kboot: iBoot ramdisk at 0x%lx, 0x%lx bytes (top of kernel data 0x%lx)\n", rd[0], rd[1],
           cur_boot_args.top_of_kernel_data);

    const u8 *src = (const u8 *)rd[0];
    if (src[0] != 0x1f || src[1] != 0x8b) {
        printf("kboot: the ramdisk is not a gzip'd cpio, left out\n");
        return;
    }

    size_t first = ALIGN_UP(initrd_size, 4);
    u8 *buf = memalign(SZ_16K, first + rd[1]);
    if (!buf) {
        printf("kboot: no memory for the ramdisk, left out\n");
        return;
    }
    if (initrd_start)
        memcpy(buf, initrd_start, initrd_size);
    memset(buf + initrd_size, 0, first - initrd_size);
    memcpy(buf + first, src, rd[1]);
    initrd_start = buf;
    initrd_size = first + rd[1];
    printf("kboot: initrd + ramdisk: 0x%lx bytes\n", initrd_size);
}

int kboot_set_chosen(const char *name, const char *value)
{
    int i = 0;

    if (!name)
        return -1;

    for (i = 0; i < MAX_CHOSEN_PARAMS; i++) {
        if (!chosen_params[i][0]) {
            chosen_params[i][0] = calloc(strlen(name) + 1, 1);
            strcpy(chosen_params[i][0], name);
            break;
        }

        if (!strcmp(name, chosen_params[i][0])) {
            free(chosen_params[i][1]);
            chosen_params[i][1] = NULL;
            break;
        }
    }

    if (i >= MAX_CHOSEN_PARAMS)
        return -1;

    if (value) {
        chosen_params[i][1] = calloc(strlen(value) + 1, 1);
        strcpy(chosen_params[i][1], value);
    }

    return i;
}

int kboot_set_uboot(const char *name, const char *value)
{
    int i = 0;

    if (!name)
        return -1;

    for (i = 0; i < MAX_UBOOT_CONFIGS; i++) {
        if (!uboot_config[i][0]) {
            uboot_config[i][0] = calloc(strlen(name) + 1, 1);
            strcpy(uboot_config[i][0], name);
            break;
        }

        if (!strcmp(name, uboot_config[i][0])) {
            free(uboot_config[i][1]);
            uboot_config[i][1] = NULL;
            break;
        }
    }

    if (i >= MAX_UBOOT_CONFIGS)
        return -1;

    if (value) {
        uboot_config[i][1] = calloc(strlen(value) + 1, 1);
        strcpy(uboot_config[i][1], value);
    }

    return i;
}

#define LOGBUF_SIZE SZ_16K

struct {
    void *buffer;
    size_t wp;
} logbuf;

static bool log_console_iodev_can_write(void *opaque)
{
    UNUSED(opaque);
    return !!logbuf.buffer;
}

static ssize_t log_console_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);

    if (!logbuf.buffer)
        return 0;

    ssize_t wrote = 0;
    size_t remain = LOGBUF_SIZE - logbuf.wp;
    while (remain < len) {
        memcpy(logbuf.buffer + logbuf.wp, buf, remain);
        logbuf.wp = 0;
        wrote += remain;
        buf += remain;
        len -= remain;
        remain = LOGBUF_SIZE;
    }
    memcpy(logbuf.buffer + logbuf.wp, buf, len);
    wrote += len;
    logbuf.wp = (logbuf.wp + len) % LOGBUF_SIZE;

    return wrote;
}

const struct iodev_ops iodev_log_ops = {
    .can_write = log_console_iodev_can_write,
    .write = log_console_iodev_write,
};

struct iodev iodev_log = {
    .ops = &iodev_log_ops,
    .usage = USAGE_CONSOLE,
    .lock = SPINLOCK_INIT,
};

static int dt_setup_mtd_phram(void)
{
    char node_name[64];
    snprintf(node_name, sizeof(node_name), "flash@%lx", (u64)adt);

    int node = dt_get_or_add_reserved_mem(node_name, "phram", false, (u64)adt,
                                          ALIGN_UP(cur_boot_args.devtree_size, SZ_16K));

    if (node > 0) {
        int ret = fdt_setprop_string(dt, node, "label", "adt");
        if (ret)
            bail("FDT: failed to setup ADT MTD phram label\n");
    }

    // init memory backed iodev for console log
    logbuf.buffer = (void *)top_of_memory_alloc(LOGBUF_SIZE);
    if (!logbuf.buffer)
        bail("FDT: failed to allocate m1n1 log buffer\n");

    snprintf(node_name, sizeof(node_name), "flash@%lx", (u64)logbuf.buffer);
    node = dt_get_or_add_reserved_mem(node_name, "phram", false, (u64)logbuf.buffer, SZ_16K);

    if (node > 0) {
        int ret = fdt_setprop_string(dt, node, "label", "m1n1_stage2.log");
        if (ret)
            bail("FDT: failed to setup m1n1 log MTD phram label\n");
    }

    return 0;
}

int kboot_prepare_dt(void *fdt)
{
    if (dt) {
        free(dt);
        dt = NULL;
    }

    /* Need to init ISP early to carve out heap */
    isp_init();

    dt_bufsize = fdt_totalsize(fdt);
    assert(dt_bufsize);

    dt_bufsize += 6 * SZ_16K; // Add 96K of buffer for modifications
    dt = memalign(DT_ALIGN, dt_bufsize);

    if (fdt_open_into(fdt, dt, dt_bufsize) < 0)
        bail("FDT: fdt_open_into() failed\n");

    if (fdt_add_mem_rsv(dt, (u64)dt, dt_bufsize))
        bail("FDT: couldn't add reservation for the devtree\n");

    if (fdt_add_mem_rsv(dt, (u64)_base, ((u64)_end) - ((u64)_base)))
        bail("FDT: couldn't add reservation for m1n1\n");

    /* A13 (chip 0x8030) uses features_unknown, whose false apple_sysregs_unlocked
     * does NOT imply the M4-only CTRR registers exist; they trap at EL1 on N104.
     * A12X/Z (0x8027) has the A12's Vortex/Tempest cores. */
    if (chip_id != 0x8020 && chip_id != 0x8027 && chip_id != 0x8030 &&
        !cpu_features->apple_sysregs_unlocked) {
        // On M4* / A18 Pro / M5*, there is a CTRR instance left enabled only
        // on the secondary (non-boot) cores. Add a reserved-memory region to
        // prevent Linux from crashing when allocating this memory and writing
        // to it from a secondary core.
        u64 ro_start = mrs(CTRR_M4_LWR_EL2);
        u64 ro_end = ALIGN_UP(mrs(CTRR_M4_UPR_EL2), SZ_4K);
        if (ro_end - ro_start > 12 * SZ_4K)
            printf("WARNING: M4+ SMP-RO is large (48KB)");
        if (fdt_add_mem_rsv(dt, ro_start, ro_end - ro_start))
            bail("FDT: couldn't add reservation for M4+ SMP-RO CTRR area\n");
    } else if (chip_id == 0x8020 || chip_id == 0x8027 || chip_id == 0x8030) {
        printf("FDT: skipping M4-only CTRR reservation on A12/A13\n");
    }

    /* setup console log buffer early to capture as much log as possible */
    dt_setup_mtd_phram();

    kboot_append_iboot_ramdisk();

    if (dt_set_chosen())
        return -1;
    if (dt_set_uboot_config())
        return -1;
    if (dt_set_serial_number())
        return -1;
    if (dt_set_smbios())
        return -1;
    if (dt_set_cpus())
        return -1;
    if (dt_set_mac_addresses())
        return -1;
    if (dt_set_wifi())
        return -1;
    if (dt_set_bluetooth())
        return -1;
    if (dt_set_uboot())
        return -1;
    if (kboot_setup_atc(dt))
        return -1;
    if (dt_set_ausb_tunables())
        return -1;
    if (dt_set_acio_tunables())
        return -1;
    if (dt_set_pcie_tunables())
        return -1;
    if (dt_set_display())
        return -1;
    if (dt_set_gpu(dt))
        return -1;
    if (dt_set_gpu_bridges())
        return -1;
    if (dt_set_multitouch())
        return -1;
    if (dt_set_als())
        return -1;
    if (dt_set_mesa())
        return -1;
    if (dt_set_charger_calibration())
        return -1;
    if (dt_set_maggie())
        return -1;
    if (dt_set_battery_vmax())
        return -1;
    if (dt_set_aop())
        return -1;
    if (dt_set_sep())
        return -1;
    if (dt_set_pmp())
        return -1;
    if (dt_set_smc())
        return -1;
    if (dt_set_nvram())
        return -1;
    if (dt_set_ipd())
        return -1;
    if (dt_disable_missing_devs("usb-drd", "usb@", 8, 0))
        return -1;
    if (dt_disable_missing_devs("acio", "cio@", 8, 2))
        return -1;
    if (dt_disable_missing_devs("i2c", "i2c@", 8, 0))
        return -1;
    if (dt_setup_sio())
        return -1;
    if (dt_setup_gfx())
        return -1;
    if (dt_reserve_asc_firmware("/arm-io/isp", "/arm-io/isp0", "isp", false, isp_iova_base()))
        return -1;
    if (dt_set_isp_fwdata())
        return -1;
    if (dt_set_asp_fwdata())
        return -1;
    if (dt_set_pmgr())
        return -1;
#ifndef RELEASE
    if (dt_transfer_virtios())
        return 1;
#endif

    /*
     * Append generic "apple,*" not carried in the upstream Linux DT for t602x
     * devices.
     * DO NOT remove before 2027-07-01
     */
    if (fdt_node_check_compatible(dt, 0, "apple,t6020") == 0 ||
        fdt_node_check_compatible(dt, 0, "apple,t6021") == 0 ||
        fdt_node_check_compatible(dt, 0, "apple,t6022") == 0)
        dt_fixup_t6020_compat(dt);

    /*
     * Set the /memory node late since we might be allocating from the top of memory
     * in one of the above devicetree prep functions, and we want an up-to-date value
     * for the usable memory span to make it into the devicetree.
     */
    if (dt_set_memory())
        return -1;
    if (dt_set_nvme_hmb())
        return -1;

    if (fdt_pack(dt))
        bail("FDT: fdt_pack() failed\n");

    u32 dt_remain = dt_bufsize - fdt_totalsize(dt);
    if (dt_remain < SZ_16K)
        printf("FDT: free dt buffer space low, %u bytes left\n", dt_remain);

    printf("FDT prepared at %p\n", dt);

    return 0;
}

int kboot_boot(void *kernel)
{
    mcc_enable_cache();
    tunables_apply_static();
    clk_init();

    usb_init();
    pcie_init();
    dapf_init_all();

    if (chip_id == T8015 || chip_id == T8012) {
        smc_power_on();
        asc_dev_t *smc = asc_init("/arm-io/smc");
        asc_cpu_start(smc);
        asc_free(smc);
    }

    printf("Setting SMP mode to WFE...\n");
    smp_set_wfe_mode(true);
    printf("Preparing to boot kernel at %p with fdt at %p\n", kernel, dt);

    /*
     * Apple cores: mmu_shutdown() flushes via set/way (DCCISW), which on this
     * cache hierarchy does not reach the Point of Coherency. With caches then
     * turned off, the CPU fetches stale payload bytes and reads a stale FDT /
     * initrd from RAM, faulting silently. Clean the payload regions to PoC by
     * VA and invalidate the icache, mirroring the chainload path.
     */
    {
        struct kernel_header *hdr = kernel;
        dc_civac_range(kernel, hdr->image_size);
        if (dt && dt_bufsize)
            dc_civac_range(dt, dt_bufsize);
        if (initrd_start && initrd_size)
            dc_civac_range(initrd_start, initrd_size);
        /*
         * m1n1 stays resident: cores the OS powers down and starts again
         * re-enter it through IORVBAR with caches off and read its SMP state
         * from RAM, as the boot CPU reads the resume slot on a wake from
         * suspend to RAM.
         */
        smp_clean_for_reentry();
        sysop("dsb sy");
        ic_ivau_range(kernel, hdr->image_size);
        sysop("dsb sy");
        sysop("isb");
    }

    next_stage.entry = kernel;
    next_stage.args[0] = (u64)dt;
    next_stage.args[1] = 0;
    next_stage.args[2] = 0;
    next_stage.args[3] = 0;
    next_stage.args[4] = 0;
    next_stage.restore_logo = false;

    return 0;
}
