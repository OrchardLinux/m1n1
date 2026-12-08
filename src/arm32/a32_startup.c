/* SPDX-License-Identifier: MIT */

#include "../adt.h"
#include "../exception.h"
#include "../firmware.h"
#include "../memory.h"
#include "../smp.h"
#include "string.h"
#include "../types.h"
#include "../uart.h"
#include "../utils.h"
#include "../wdt.h"
#include "../xnuboot.h"
#include "a32_crumb.h"

#ifdef M1N1_DIAG_FB
extern u8 _binary_build_font_bin_start[];
extern char con_buf[];
extern size_t con_wp;

static void diag_flush_band(u32 y, u32 h)
{
    u32 base = (u32)cur_boot_args.video.base;
    u32 stride = (u32)cur_boot_args.video.stride;
    u32 height = (u32)cur_boot_args.video.height;

    if (!base || !stride || y >= height)
        return;
    if (y + h > height)
        h = height - y;

    sysop("dsb");
    if (mmu_active())
        dc_cvac_range((void *)(base + y * stride), h * stride);
}

static void diag_rect(u32 x, u32 y, u32 w, u32 h, u32 rgb)
{
    u32 base = (u32)cur_boot_args.video.base;
    u32 stride_px = (u32)cur_boot_args.video.stride / 4;
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;

    if (!base || !stride_px || x >= width || y >= height)
        return;
    if (x + w > width)
        w = width - x;
    if (y + h > height)
        h = height - y;

    volatile u32 *fbp = (volatile u32 *)base;
    for (u32 row = 0; row < h; row++) {
        volatile u32 *line = fbp + (y + row) * stride_px + x;
        for (u32 col = 0; col < w; col++)
            line[col] = rgb;
    }
}

static void diag_draw_char(u32 x, u32 y, u8 c, u32 fg, u32 bg, u32 scale)
{
    u32 base = (u32)cur_boot_args.video.base;
    u32 stride_px = (u32)cur_boot_args.video.stride / 4;
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;

    if (!base || !stride_px || c < 0x20 || c >= 0x7f)
        c = '?';

    const u8 *glyph = _binary_build_font_bin_start + (u32)(c - 0x20) * 8 * 16;
    volatile u32 *fbp = (volatile u32 *)base;

    for (u32 gy = 0; gy < 16; gy++) {
        for (u32 gx = 0; gx < 8; gx++) {
            u32 px = (glyph[gy * 8 + gx] >= 0x40) ? fg : bg;
            for (u32 sy = 0; sy < scale; sy++) {
                u32 py = y + gy * scale + sy;
                if (py >= height)
                    continue;
                volatile u32 *line = fbp + py * stride_px;
                for (u32 sx = 0; sx < scale; sx++) {
                    u32 px_x = x + gx * scale + sx;
                    if (px_x < width)
                        line[px_x] = px;
                }
            }
        }
    }
}

static void diag_puts_xy(u32 x, u32 y, u32 fg, u32 bg, u32 scale, const char *s)
{
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;
    u32 cx = x;
    u32 cy = y;
    u32 cw = 8 * scale;
    u32 ch = 16 * scale;

    for (; *s && cy + ch <= height; s++) {
        if (*s == '\n' || cx + cw > width) {
            cx = x;
            cy += ch;
            if (*s == '\n')
                continue;
            if (cy + ch > height)
                break;
        }
        if (*s == '\r')
            continue;
        diag_draw_char(cx, cy, (u8)*s, fg, bg, scale);
        cx += cw;
    }
}

static void diag_hex8(char *dst, u32 v)
{
    static const char hex[] = "0123456789abcdef";
    for (int i = 7; i >= 0; i--) {
        dst[i] = hex[v & 0xf];
        v >>= 4;
    }
    dst[8] = '\0';
}

static char *diag_cat(char *p, const char *s)
{
    while (*s)
        *p++ = *s++;
    *p = '\0';
    return p;
}

static char *diag_cat_hex(char *p, u32 v)
{
    diag_hex8(p, v);
    return p + 8;
}

void a32_diag_clear(void)
{
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;
    diag_rect(0, 0, width, height, 0x00101018);
    diag_flush_band(0, height);
}

void a32_diag_stripe(u32 idx, u32 rgb, const char *label)
{
    u32 y = idx * 60;
    u32 width = (u32)cur_boot_args.video.width;

    diag_rect(0, y, 88, 56, rgb);
    diag_rect(88, y, width > 88 ? width - 88 : 0, 56, 0x00181822);
    diag_rect(0, y + 56, width, 4, 0x00000000);
    if (label)
        diag_puts_xy(96, y + 12, 0x00ffffff, 0x00181822, 2, label);
    diag_flush_band(y, 60);
}

void a32_diag_exc(u32 type, u32 pc, u32 rel, u32 lr, u32 fsr, u32 far)
{
    u32 width = (u32)cur_boot_args.video.width;
    char l1[80], l2[80];
    char *p = l1;

    p = diag_cat(p, "EXC t=");
    *p++ = '0' + (type & 7);
    p = diag_cat(p, " pc=");
    p = diag_cat_hex(p, pc);
    p = diag_cat(p, " rel=");
    p = diag_cat_hex(p, rel);

    p = l2;
    p = diag_cat(p, "lr=");
    p = diag_cat_hex(p, lr);
    p = diag_cat(p, " fsr=");
    p = diag_cat_hex(p, fsr);
    p = diag_cat(p, " far=");
    p = diag_cat_hex(p, far);

    diag_rect(0, 660, width, 88, 0x00700050);
    diag_puts_xy(8, 668, 0x00ffffff, 0x00700050, 2, l1);
    diag_puts_xy(8, 704, 0x00ffff00, 0x00700050, 2, l2);
    diag_flush_band(660, 88);
}

void a32_diag_dump_panic(void)
{
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;

    if (height <= 756)
        return;

    diag_rect(0, 756, width, height - 756, 0x00400000);
    diag_puts_xy(8, 760, 0x00ffff00, 0x00400000, 2, "PANIC / CONSOLE TAIL:");

    /* Copy up to the last 600 bytes of con_buf (8192 ring) into a flat string */
    char tmp[604];
    size_t total = con_wp;
    size_t n = total > 600 ? 600 : total;
    size_t start = total - n;
    for (size_t i = 0; i < n; i++) {
        char c = con_buf[(start + i) & 8191];
        tmp[i] = c ? c : ' ';
    }
    tmp[n] = '\0';

    diag_puts_xy(8, 796, 0x00ffffff, 0x00400000, 1, tmp);
    diag_flush_band(756, height - 756);
}

void a32_diag_usb(u32 rgb, const char *l1, const char *l2)
{
    u32 width = (u32)cur_boot_args.video.width;
    u32 height = (u32)cur_boot_args.video.height;

    if (height < 1020)
        return;

    diag_rect(0, 880, 64, 128, rgb);
    diag_rect(64, 880, width > 64 ? width - 64 : 0, 128, 0x00101828);
    if (l1)
        diag_puts_xy(72, 892, 0x00ffffff, 0x00101828, 2, l1);
    if (l2)
        diag_puts_xy(72, 948, 0x00ffff00, 0x00101828, 2, l2);
    diag_flush_band(880, 128);
}
#endif

/* What the 32-bit iBoot passes its kernel (XNU pexpert/arm/boot.h, revision 1) */
struct boot_args32 {
    u16 revision;
    u16 version;
    u32 virt_base;
    u32 phys_base;
    u32 mem_size;
    u32 top_of_kernel_data;
    struct {
        u32 base;
        u32 display;
        u32 stride;
        u32 width;
        u32 height;
        u32 depth;
    } video;
    u32 machine_type;
    u32 devtree;
    u32 devtree_size;
    char cmdline[CMDLINE_LENGTH_RV1];
    u32 boot_flags;
    u32 mem_size_actual;
};

u64 boot_args_addr;
struct boot_args cur_boot_args;
void *adt;
u64 boot_flags, mem_size_actual;

struct rel_entry {
    u32 off, info;
};

void m1n1_main(void);
void get_device_info(void);
void time_init(void);
void apply_rel(u32 base, struct rel_entry *rel_start, struct rel_entry *rel_end);
void _start_c(void *boot_args, void *base);

extern char _bss_start[0];
extern char _bss_end[0];
extern char _vectors_start[0];

#define R_ARM_NONE     0
#define R_ARM_RELATIVE 23

/* Runs before relocation: no globals, no calls */
void apply_rel(u32 base, struct rel_entry *rel_start, struct rel_entry *rel_end)
{
    for (struct rel_entry *e = rel_start; e < rel_end; e++) {
        u32 type = e->info & 0xff;

        if (type == R_ARM_NONE)
            continue; /* left behind by sections the linker dropped */
        if (type != R_ARM_RELATIVE)
            while (1)
                ;
        *(u32 *)(base + e->off) += base;
    }
}

static void dump_boot_args(struct boot_args *ba)
{
    printf("  revision:     %d\n", ba->revision);
    printf("  version:      %d\n", ba->version);
    printf("  virt_base:    0x%lx\n", ba->virt_base);
    printf("  phys_base:    0x%lx\n", ba->phys_base);
    printf("  mem_size:     0x%lx\n", ba->mem_size);
    printf("  top_of_kdata: 0x%lx\n", ba->top_of_kernel_data);
    printf("  video:\n");
    printf("    base:       0x%lx\n", ba->video.base);
    printf("    display:    0x%lx\n", ba->video.display);
    printf("    stride:     0x%lx\n", ba->video.stride);
    printf("    width:      %lu\n", ba->video.width);
    printf("    height:     %lu\n", ba->video.height);
    printf("    depth:      %lubpp\n", ba->video.depth & 0xff);
    printf("    density:    %lu\n", ba->video.depth >> 16);
    printf("  machine_type: %d\n", ba->machine_type);
    printf("  devtree:      %p\n", ba->devtree);
    printf("  devtree_size: 0x%x\n", ba->devtree_size);
    printf("  cmdline:      %s\n", ba->rv1.cmdline);
    printf("  boot_flags:   0x%lx\n", ba->rv1.boot_flags);
    printf("  mem_size_act: 0x%lx\n", ba->rv1.mem_size_actual);

    boot_flags = ba->rv1.boot_flags;
    mem_size_actual = ba->rv1.mem_size_actual;
    if (!mem_size_actual) {
        /* The usable size stops short of what iBoot keeps at the top (framebuffer) */
        mem_size_actual = ALIGN_UP(ba->mem_size, BIT(26));
        printf("Correcting mem_size_actual to 0x%lx\n", mem_size_actual);
    }
}

void _start_c(void *boot_args, void *base)
{
    UNUSED(base);
    struct boot_args32 *ba = boot_args;

    memset(_bss_start, 0, _bss_end - _bss_start);
    boot_args_addr = (u32)boot_args;

    /* The shared code reads the 64-bit shape of the boot arguments */
    cur_boot_args.revision = ba->revision;
    cur_boot_args.version = ba->version;
    cur_boot_args.virt_base = ba->virt_base;
    cur_boot_args.phys_base = ba->phys_base;
    cur_boot_args.mem_size = ba->mem_size;
    cur_boot_args.top_of_kernel_data = ba->top_of_kernel_data;
    cur_boot_args.video.base = ba->video.base;
    cur_boot_args.video.display = ba->video.display;
    cur_boot_args.video.stride = ba->video.stride;
    cur_boot_args.video.width = ba->video.width;
    cur_boot_args.video.height = ba->video.height;
    cur_boot_args.video.depth = ba->video.depth;
    cur_boot_args.machine_type = ba->machine_type;
    cur_boot_args.devtree = (void *)ba->devtree;
    cur_boot_args.devtree_size = ba->devtree_size;
    memcpy(cur_boot_args.rv1.cmdline, ba->cmdline, sizeof(ba->cmdline));
    cur_boot_args.rv1.boot_flags = ba->boot_flags;
    cur_boot_args.rv1.mem_size_actual = ba->mem_size_actual;

    adt = (void *)(ba->devtree - ba->virt_base + ba->phys_base);
    a32_crumb_stage(CRUMB_START_C);

#ifdef M1N1_DIAG_FB
    a32_diag_clear();
    {
        char line[80];
        char *p = diag_cat(line, "0:ENTRY dt=");
        p = diag_cat_hex(p, ba->devtree);
        p = diag_cat(p, " sz=");
        p = diag_cat_hex(p, ba->devtree_size);
        a32_diag_stripe(0, 0x00ff0000, line); /* 0: RED */
        /* Also show virt/phys/adt/sctlr right at y=600 before we overwrite it */
        p = diag_cat(line, "v=");
        p = diag_cat_hex(p, ba->virt_base);
        p = diag_cat(p, " p=");
        p = diag_cat_hex(p, ba->phys_base);
        p = diag_cat(p, " s=");
        p = diag_cat_hex(p, cp15_read(CP15_SCTLR));
        diag_puts_xy(8, 608, 0x00cccccc, 0x00101018, 2, line);
        diag_flush_band(600, 56);
    }
    a32_crumb_stage(CRUMB_DIAG_FB0);
#endif

    /*
     * iBEC arch_cpu_quiesce leaves SCTLR.A=1 (strict alignment checking).
     * Clear it immediately before exception/ADT/Rust code runs.
     */
    cp15_write(CP15_SCTLR, cp15_read(CP15_SCTLR) & ~SCTLR_A);
    sysop("isb");

    cp15_write(CP15_TPIDRPRW, 0);
    a32_crumb_stage(CRUMB_TPIDR);

#ifdef M1N1_DIAG_FB
    a32_diag_stripe(1, 0x00ff8000, "1:TPIDR+SCTLR.A=0 OK"); /* 1: ORANGE */
#endif

    exception_initialize();
    a32_crumb_stage(CRUMB_EXC_INIT);

#ifdef M1N1_DIAG_FB
    {
        char line[80];
        char *p = diag_cat(line, cpu_has_vbar() ? "3:VBAR SET pfr1=" : "3:NO-VBAR pfr1=");
        p = diag_cat_hex(p, cp15_read(CP15_ID_PFR1));
        p = diag_cat(p, " v0=");
        p = diag_cat_hex(p, read32((u32)_vectors_start));
        a32_diag_stripe(3, 0x00ffff00, line); /* 3: YELLOW */
    }
#endif

    int ret = uart_init();
    a32_crumb_stage(CRUMB_UART_INIT);
    UNUSED(ret);

#ifdef M1N1_DIAG_FB
    {
        char line[64];
        char *p = diag_cat(line, "4:UART_INIT ret=");
        p = diag_cat_hex(p, (u32)ret);
        a32_diag_stripe(4, 0x0080ff00, line); /* 4: LIME */
    }
#endif

    uart_puts("Initializing");
    get_device_info();
    a32_crumb_stage(CRUMB_DEVINFO);
    wdt_early_init();

#ifdef M1N1_DIAG_FB
    {
        char line[64];
        char *p = diag_cat(line, "5:DEVINFO chip=");
        p = diag_cat_hex(p, chip_id);
        a32_diag_stripe(5, 0x0000ff00, line); /* 5: GREEN */
    }
#endif

    time_init();
    a32_crumb_stage(CRUMB_TIME_INIT);

#ifdef M1N1_DIAG_FB
    a32_diag_stripe(6, 0x0000ff80, "6:TIME_INIT OK"); /* 6: TEAL */
#endif

    printf("CPU init (MIDR: 0x%x)...\n", cp15_read(CP15_MIDR));
    printf("boot_args at %p\n", boot_args);

    dump_boot_args(&cur_boot_args);
    printf("\n");

    m1n1_main();
}
