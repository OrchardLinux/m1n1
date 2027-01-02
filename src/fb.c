/* SPDX-License-Identifier: MIT */

#include "fb.h"
#include "assert.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "payload.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

#define FB_DEPTH_MASK 0xff

fb_t fb;

struct image {
    u32 *ptr;
    u32 width;
    u32 height;
};

static struct {
    struct {
        u8 *ptr;
        u32 width;
        u32 height;
    } font;

    struct {
        u32 row;
        u32 col;

        u32 max_row;
        u32 max_col;
    } cursor;

    struct {
        u32 rows;
        u32 cols;
    } margin;

    bool initialized;
    bool active;
} console;

extern u8 _binary_build_bootlogo_48_bin_start[];
extern u8 _binary_build_bootlogo_128_bin_start[];
extern u8 _binary_build_bootlogo_256_bin_start[];

extern u8 _binary_build_font_bin_start[];
extern u8 _binary_build_font_retina_bin_start[];

const struct image logo_48 = {
    .ptr = (void *)_binary_build_bootlogo_48_bin_start,
    .width = 48,
    .height = 48,
};

const struct image logo_128 = {
    .ptr = (void *)_binary_build_bootlogo_128_bin_start,
    .width = 128,
    .height = 128,
};

const struct image logo_256 = {
    .ptr = (void *)_binary_build_bootlogo_256_bin_start,
    .width = 256,
    .height = 256,
};

struct image custom_logo = {};

const struct image *logo;
struct image orig_logo;

void fb_update(void)
{
    memcpy128(fb.hwptr, fb.ptr, fb.size);
}

static void fb_clear_font_row(u32 row)
{
    const u32 row_size = (console.margin.cols + console.cursor.max_col) * console.font.width * 4;
    const u32 ystart = (console.margin.rows + row) * console.font.height * fb.stride;

    for (u32 y = 0; y < console.font.height; ++y)
        memset32(fb.ptr + ystart + y * fb.stride, 0, row_size);
}

static void fb_move_font_row(u32 dst, u32 src)
{
    const u32 row_size = (console.margin.cols + console.cursor.max_col) * console.font.width * 4;
    u32 ysrc = (console.margin.rows + src) * console.font.height;
    u32 ydst = (console.margin.rows + dst) * console.font.height;

    ysrc *= fb.stride;
    ydst *= fb.stride;

    for (u32 y = 0; y < console.font.height; ++y)
        memcpy32(fb.ptr + ydst + y * fb.stride, fb.ptr + ysrc + y * fb.stride, row_size);

    fb_clear_font_row(src);
}

/*
 * The A11 to A13 boot with a 10-bit framebuffer in Apple's extended range, in
 * which 384 is black and 895 is white, and which the display pipe takes as
 * linear light: 384 + 511 * EOTF(v / 255) for an sRGB value v. Linux converts
 * the same way (apple,extended-range-linear, drm_format_helper.c).
 */
static const u16 srgb_to_linear[256] = {
    384, 384, 384, 384, 385, 385, 385, 385, 385, 385, 386, 386, 386, 386, 386, 386, 387, 387, 387,
    387, 388, 388, 388, 388, 389, 389, 389, 390, 390, 390, 391, 391, 391, 392, 392, 393, 393, 393,
    394, 394, 395, 395, 396, 396, 397, 397, 398, 399, 399, 400, 400, 401, 402, 402, 403, 404, 404,
    405, 406, 406, 407, 408, 409, 409, 410, 411, 412, 413, 414, 414, 415, 416, 417, 418, 419, 420,
    421, 422, 423, 424, 425, 426, 427, 428, 429, 430, 432, 433, 434, 435, 436, 437, 439, 440, 441,
    442, 444, 445, 446, 448, 449, 450, 452, 453, 455, 456, 458, 459, 461, 462, 464, 465, 467, 468,
    470, 472, 473, 475, 477, 478, 480, 482, 483, 485, 487, 489, 491, 492, 494, 496, 498, 500, 502,
    504, 506, 508, 510, 512, 514, 516, 518, 520, 522, 524, 527, 529, 531, 533, 535, 538, 540, 542,
    544, 547, 549, 551, 554, 556, 559, 561, 564, 566, 569, 571, 574, 576, 579, 581, 584, 587, 589,
    592, 595, 598, 600, 603, 606, 609, 611, 614, 617, 620, 623, 626, 629, 632, 635, 638, 641, 644,
    647, 650, 653, 657, 660, 663, 666, 669, 673, 676, 679, 682, 686, 689, 693, 696, 699, 703, 706,
    710, 713, 717, 720, 724, 728, 731, 735, 739, 742, 746, 750, 753, 757, 761, 765, 769, 773, 777,
    780, 784, 788, 792, 796, 800, 804, 809, 813, 817, 821, 825, 829, 833, 838, 842, 846, 851, 855,
    859, 864, 868, 873, 877, 881, 886, 890, 895,
};

static bool fb_linear;

static bool fb_is_linear(void)
{
    if ((cur_boot_args.video.depth & 0xff) != 30)
        return false;

    return chip_id == T8015 || chip_id == T8020 || chip_id == T8030;
}

static inline u32 rgb2pixel_linear(rgb_t c)
{
    return srgb_to_linear[c.b] | (srgb_to_linear[c.g] << 10) | (srgb_to_linear[c.r] << 20);
}

/* The brightest sRGB value that is stored as v or less. */
static u8 linear2srgb(u32 v)
{
    u32 low = 0, high = 255;

    while (low < high) {
        u32 mid = (low + high + 1) / 2;
        if (srgb_to_linear[mid] <= v)
            low = mid;
        else
            high = mid - 1;
    }
    /* The darkest values share a step; black stays black. */
    return srgb_to_linear[low] == srgb_to_linear[0] ? 0 : low;
}

static inline rgb_t pixel2rgb_linear(u32 c)
{
    return (rgb_t){linear2srgb((c >> 20) & 0x3ff), linear2srgb((c >> 10) & 0x3ff),
                   linear2srgb(c & 0x3ff)};
}

static inline u32 rgb2pixel_30(rgb_t c)
{
    return (c.b << 2) | (c.g << 12) | (c.r << 22);
}

static inline rgb_t pixel2rgb_30(u32 c)
{
    return (rgb_t){(c >> 22) & 0xff, (c >> 12) & 0xff, c >> 2};
}

static inline u32 rgb2pixel_24(rgb_t c)
{
    return c.b | (c.g << 8) | (c.r << 16);
}

static inline rgb_t pixel2rgb_24(u32 c)
{
    return (rgb_t){(c >> 16) & 0xff, (c >> 8) & 0xff, c};
}

static inline u32 rgb2pixel(rgb_t c)
{
    if ((cur_boot_args.video.depth & 0xff) == 32) {
        return rgb2pixel_24(c);
    } else if (fb_linear) {
        return rgb2pixel_linear(c);
    } else {
        return rgb2pixel_30(c);
    }
}

static inline rgb_t pixel2rgb(u32 c)
{
    if ((cur_boot_args.video.depth & 0xff) == 32) {
        return pixel2rgb_24(c);
    } else if (fb_linear) {
        return pixel2rgb_linear(c);
    } else {
        return pixel2rgb_30(c);
    }
}

static inline void fb_set_pixel(u32 x, u32 y, rgb_t c)
{
    fb.ptr[x + y * fb.stride] = rgb2pixel(c);
}

static inline rgb_t fb_get_pixel(u32 x, u32 y)
{
    return pixel2rgb(fb.ptr[x + y * fb.stride]);
}

void fb_blit(u32 x, u32 y, u32 w, u32 h, void *data, u32 stride, pix_fmt_t pix_fmt)
{
    u8 *p = data;

    for (u32 i = 0; i < h; i++) {
        for (u32 j = 0; j < w; j++) {
            rgb_t color;
            switch (pix_fmt) {
                default:
                case PIX_FMT_XRGB:
                    color.r = p[(j + i * stride) * 4];
                    color.g = p[(j + i * stride) * 4 + 1];
                    color.b = p[(j + i * stride) * 4 + 2];
                    break;
                case PIX_FMT_XBGR:
                    color.r = p[(j + i * stride) * 4 + 2];
                    color.g = p[(j + i * stride) * 4 + 1];
                    color.b = p[(j + i * stride) * 4];
                    break;
            }
            fb_set_pixel(x + j, y + i, color);
        }
    }
    fb_update();
}

void fb_unblit(u32 x, u32 y, u32 w, u32 h, void *data, u32 stride)
{
    u8 *p = data;

    if (!console.initialized)
        return;

    for (u32 i = 0; i < h; i++) {
        for (u32 j = 0; j < w; j++) {
            rgb_t color = fb_get_pixel(x + j, y + i);
            p[(j + i * stride) * 4] = color.r;
            p[(j + i * stride) * 4 + 1] = color.g;
            p[(j + i * stride) * 4 + 2] = color.b;
            p[(j + i * stride) * 4 + 3] = 0xff;
        }
    }
}

void fb_fill(u32 x, u32 y, u32 w, u32 h, rgb_t color)
{
    if (!console.initialized)
        return;

    u32 c = rgb2pixel(color);
    for (u32 i = 0; i < h; i++)
        memset32(&fb.ptr[x + (y + i) * fb.stride], c, w * 4);
    fb_update();
}

void fb_clear(rgb_t color)
{
    if (!console.initialized)
        return;

    u32 c = rgb2pixel(color);
    memset32(fb.ptr, c, fb.stride * fb.height * 4);
    fb_update();
}

void fb_blit_image(u32 x, u32 y, const struct image *img)
{
    if (!console.initialized)
        return;

    fb_blit(x, y, img->width, img->height, img->ptr, img->width, PIX_FMT_XRGB);
}

void fb_unblit_image(u32 x, u32 y, struct image *img)
{
    if (!console.initialized)
        return;

    fb_unblit(x, y, img->width, img->height, img->ptr, img->width);
}

void fb_blit_logo(const struct image *logo)
{
    if (!console.initialized)
        return;

    fb_blit_image((fb.width - logo->width) / 2, (fb.height - logo->height) / 2, logo);
}

void fb_display_logo(void)
{
    if (!console.initialized)
        return;

#ifdef QUIET_BOOT
    /* Clear the inherited framebuffer; publish a black frame only once. A
       custom logo or splash payload (a distribution's mark) is the only picture drawn. */
    memset32(fb.ptr, 0, fb.size);
    if (logo == &custom_logo)
        fb_blit_logo(logo);
    else
        fb_update();
#else
    printf("fb: display logo\n");
    fb_blit_logo(logo);
#endif
}

void fb_restore_logo(void)
{
    if (!console.initialized)
        return;

#ifdef QUIET_BOOT
    fb_display_logo();
#else
    if (!orig_logo.ptr)
        return;
    fb_blit_logo(&orig_logo);
#endif
}

void fb_improve_logo(void)
{
    const u8 magic[] = "BY;iX2gK0b89P9P*Qa";
    u8 *p = (void *)orig_logo.ptr;

    if (!p || p[orig_logo.width * (orig_logo.height + 1) * 2] <= 250)
        return;

    for (u32 i = 0; i < orig_logo.height; i++) {
        const u8 *c = &magic[min((max(i * 128 / orig_logo.height, 41) - 41) / 11, 5) * 3];
        for (u32 j = 0; j < (orig_logo.width * 4); j++, p++)
            *p = (*p * (c[(j - (j >> 2)) % 3] - 42)) / 63;
    }
}

static inline rgb_t font_get_pixel(u8 c, u32 x, u32 y)
{
    c -= 0x20;
    u8 v =
        console.font.ptr[c * console.font.width * console.font.height + y * console.font.width + x];

    rgb_t col = {.r = v, .g = v, .b = v};
    return col;
}

static void fb_putbyte(u8 c)
{
    u32 x = (console.margin.cols + console.cursor.col) * console.font.width;
    u32 y = (console.margin.rows + console.cursor.row) * console.font.height;

    for (u32 i = 0; i < console.font.height; i++)
        for (u32 j = 0; j < console.font.width; j++)
            fb_set_pixel(x + j, y + i, font_get_pixel(c, j, i));
}

static void fb_putchar(u8 c)
{
    if (c == '\r') {
        console.cursor.col = 0;
    } else if (c == '\n') {
        console.cursor.row++;
        console.cursor.col = 0;
    } else if (c >= 0x20 && c < 0x7f) {
        fb_putbyte(c);
        console.cursor.col++;
    } else {
        fb_putbyte('?');
        console.cursor.col++;
    }

    if (console.cursor.col == console.cursor.max_col) {
        console.cursor.row++;
        console.cursor.col = 0;
    }

    if (console.cursor.row == console.cursor.max_row)
        fb_console_scroll(1);
}

void fb_console_scroll(u32 n)
{
    if (!console.initialized)
        return;

    u32 row = 0;
    n = min(n, console.cursor.row);
    for (; row < console.cursor.max_row - n; ++row)
        fb_move_font_row(row, row + n);
    for (; row < console.cursor.max_row; ++row)
        fb_clear_font_row(row);
    console.cursor.row -= n;
}

void fb_console_reserve_lines(u32 n)
{
    if (!console.initialized)
        return;

    if ((console.cursor.max_row - console.cursor.row) <= n)
        fb_console_scroll(1 + n - (console.cursor.max_row - console.cursor.row));
    fb_update();
}

ssize_t fb_console_write(const char *bfr, size_t len)
{
    ssize_t wrote = 0;

    if (!console.initialized || !console.active)
        return 0;

    while (len--) {
        fb_putchar(*bfr++);
        wrote++;
    }

    fb_update();

    return wrote;
}

static bool fb_console_iodev_can_write(void *opaque)
{
    UNUSED(opaque);
    return console.initialized && console.active;
}

static ssize_t fb_console_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);
    return fb_console_write(buf, len);
}

const struct iodev_ops iodev_fb_ops = {
    .can_write = fb_console_iodev_can_write,
    .write = fb_console_iodev_write,
};

struct iodev iodev_fb = {
    .ops = &iodev_fb_ops,
    .usage = USAGE_CONSOLE,
    .lock = SPINLOCK_INIT,
};

static void fb_clear_console(void)
{
#ifdef QUIET_BOOT
    /* Do not erase the inherited splash during init or the Linux handoff. */
    console.cursor.col = 0;
    console.cursor.row = 0;
    return;
#endif
    for (u32 row = 0; row < console.cursor.max_row; ++row)
        fb_clear_font_row(row);

    console.cursor.col = 0;
    console.cursor.row = 0;
    fb_update();
}

void fb_clear_direct(void)
{
    size_t fb_size = cur_boot_args.video.stride * cur_boot_args.video.height;

    mmu_add_mapping(cur_boot_args.video.base, cur_boot_args.video.base, ALIGN_UP(fb_size, 0x4000),
                    MAIR_IDX_NORMAL_NC, PERM_RW);

    memset64((void *)cur_boot_args.video.base, 0, fb_size);
}

void fb_init(bool clear)
{
    void *custom_128, *custom_256;
    fb.hwptr = (void *)cur_boot_args.video.base;
    fb.stride = cur_boot_args.video.stride / 4;
    fb.width = cur_boot_args.video.width;
    fb.height = cur_boot_args.video.height;
    fb.depth = cur_boot_args.video.depth & FB_DEPTH_MASK;
    fb_linear = fb_is_linear();
    fb.size = cur_boot_args.video.stride * cur_boot_args.video.height;
    printf("fb init: %dx%d (%d) [s=%d] @%p\n", fb.width, fb.height, fb.depth, fb.stride, fb.hwptr);

    if (!cur_boot_args.video.base || !fb.size) {
        printf("fb: no framebuffer from boot_args\n");
        return;
    }

    mmu_add_mapping(cur_boot_args.video.base, cur_boot_args.video.base, ALIGN_UP(fb.size, 0x4000),
                    MAIR_IDX_NORMAL_NC, PERM_RW);

    fb.ptr = malloc(fb.size);
    memcpy(fb.ptr, fb.hwptr, fb.size);

    // This is the touchbar, make everything tiny
    if (chip_id == T8012) {
        logo = &logo_48;
        console.font.ptr = _binary_build_font_bin_start;
        console.font.width = 8;
        console.font.height = 16;
    } else if (cur_boot_args.video.depth & FB_DEPTH_FLAG_RETINA) {
        logo = &logo_256;
        console.font.ptr = _binary_build_font_retina_bin_start;
        console.font.width = 16;
        console.font.height = 32;
    } else {
        logo = &logo_128;
        console.font.ptr = _binary_build_font_bin_start;
        console.font.width = 8;
        console.font.height = 16;
    }

    console.margin.rows = 2;
    console.margin.cols = 4;
    console.cursor.col = 0;
    console.cursor.row = 0;

    if (fb.height < fb.width) {
        console.cursor.max_row = (fb.height / console.font.height) - 2 * console.margin.rows;
        console.cursor.max_col =
            ((fb.width - logo->width) / 2) / console.font.width - 2 * console.margin.cols;
    } else { // there aren't much screen real estate for us to waste here
        console.cursor.max_row = (fb.height / console.font.height);
        console.cursor.max_col = (fb.width / console.font.width);
        console.margin.rows = 0;
        console.margin.cols = 0;
    }

    console.initialized = true;
    console.active = false;

    if (!orig_logo.ptr) {
        orig_logo = *logo;
        orig_logo.ptr = malloc(orig_logo.width * orig_logo.height * 4);
        fb_unblit_image((fb.width - orig_logo.width) / 2, (fb.height - orig_logo.height) / 2,
                        &orig_logo);
    }

    u32 *splash, splash_w, splash_h;
    if (payload_splash(&splash, &splash_w, &splash_h) && splash_w <= fb.width &&
        splash_h <= fb.height) {
        custom_logo.ptr = splash;
        custom_logo.width = splash_w;
        custom_logo.height = splash_h;
        logo = &custom_logo;
    } else if (payload_logo(&custom_128, &custom_256)) {
        custom_logo = *logo;
        if (custom_logo.width == 256) {
            custom_logo.ptr = custom_256;
            logo = &custom_logo;
        } else if (custom_logo.width == 128) {
            custom_logo.ptr = custom_128;
            logo = &custom_logo;
        } else {
            printf("fb: unexpected logo dimensions %ux%u\n", custom_logo.width, custom_logo.height);
        }
    }

#ifdef QUIET_BOOT
    UNUSED(clear);
#else
    if (clear) {
        memset32(fb.ptr, 0, fb.size);
    } else {
        // Workaround for m1n1 stage 1 framebuffer UAF bug
        memset32(fb.ptr, 0, min(256, fb.size));
    }

#endif
    fb_clear_console();

    printf("fb console: max rows %d, max cols %d\n", console.cursor.max_row,
           console.cursor.max_col);
}

void fb_set_active(bool active)
{
#ifdef QUIET_BOOT
    /* Keep UART/USB/log sinks, but never enable the framebuffer text sink. */
    UNUSED(active);
    console.active = false;
    return;
#endif
    console.active = active;
    if (active)
        iodev_console_kick();
}

/* For an error that ends the start: text on a black screen, in a quiet build, too. */
void fb_show_text(void)
{
    if (!console.initialized)
        return;

    memset32(fb.ptr, 0, fb.size);
    console.cursor.col = 0;
    console.cursor.row = 0;
    console.active = true;
    fb_update();
    iodev_console_kick();
}

void fb_shutdown(bool restore_logo)
{
    if (!console.initialized)
        return;

    console.active = false;
    fb_clear_console();
    if (restore_logo) {
        fb_restore_logo();
        free(orig_logo.ptr);
        orig_logo.ptr = NULL;
    }
    free(fb.ptr);
    console.initialized = false;
}

void fb_reinit(void)
{
    if (!console.initialized)
        return;

    fb_shutdown(false);
    fb_init(true);
    fb_display_logo();
}
