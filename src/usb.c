/* SPDX-License-Identifier: MIT */

#include "usb.h"
#include "adt.h"
#include "dart.h"
#include "i2c.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "tps6598x.h"
#include "types.h"
#include "usb_complex.h"
#include "usb_dwc2.h"
#include "usb_dwc3.h"
#include "usb_dwc3_regs.h"
#include "usb_types.h"
#include "utils.h"
#include "vsprintf.h"

struct usb_drd_regs {
    uintptr_t drd_regs;
    uintptr_t drd_regs_unk3;
    uintptr_t atc;
    bool ausb;
};

#if USB_IODEV_COUNT > 100
#error "USB_IODEV_COUNT is limited to 100 to prevent overflow in ADT path names"
#endif

#ifdef USE_DEBUG_USB
#define FIRST_USB_IODEV 1
#else
#define FIRST_USB_IODEV 0
#endif

// length of the format string is is used as buffer size
// limits the USB instance numbers to reasonable 2 digits
#define FMT_DART_PATH            "/arm-io/dart-usb%u"
#define FMT_DART_MAPPER_PATH     "/arm-io/dart-usb%u/mapper-usb%u"
#define FMT_DART_DRD_MAPPER_PATH "/arm-io/dart-usb%u/mapper-usb-drd%u"
#define FMT_ATC_PATH             "/arm-io/atc-phy%u"
#define FMT_DRD_PATH             "/arm-io/usb-drd%u"
// HPM_PATH string is at most
// "/arm-io/i2cX" (12) + "/" + hpmBusManagerX (14) + "/" + "hpmX" (4) + '\0'
#define MAX_HPM_PATH_LEN 40

static tps6598x_irq_state_t tps6598x_irq_state[USB_IODEV_COUNT];
static bool usb_is_initialized = false;
usb_type_t usb_type = USB_TYPE_DWC3;

#define PIPEHANDLER_MUX_CTRL             0x0c
#define PIPEHANDLER_MUX_CTRL_USB3        0x08
#define PIPEHANDLER_MUX_CTRL_USB4_TUNNEL 0x11
#define PIPEHANDLER_MUX_CTRL_DUMMY       0x22

#define PIPEHANDLER_LOCK_REQ 0x10
#define PIPEHANDLER_LOCK_ACK 0x14
#define PIPEHANDLER_LOCK_EN  BIT(0)

#define PIPEHANDLER_AON_GEN                     0x1C
#define PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN BIT(4)
#define PIPEHANDLER_AON_GEN_DWC3_RESET_N        BIT(0)

#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20
#define PIPEHANDLER_NATIVE_RESET         BIT(12)
#define PIPEHANDLER_DUMMY_PHY_EN         BIT(15)
#define PIPEHANDLER_NATIVE_POWER_DOWN    GENMASK(3, 0)

/*
 * A12X/Z iPads and A13 iPhones: USB2 AUSB PHY at atc-phy reg 1 (atc-phy,t8027
 * and atc-phy,t8030) with no pipehandler (reg 3) on usb-drd. A13 ADT nodes are
 * unnumbered (usb-drd, atc-phy, dart-usb/mapper-usb-drd). Cascadia downstream.
 */
#define AUSB_CTL                  0x00
#define AUSB_CTL_RESET            BIT(0)
#define AUSB_CTL_PWRDOWN          BIT(2)
#define AUSB_CTL_SIDDQ            BIT(3)
#define AUSB_SIG                  0x04
#define AUSB_SIG_VBUSDET_FORCE_EN BIT(1)

static const char *usb_bare_path(char *path, size_t size, const char *bare, u32 idx)
{
    /* the numbered path is in path already; only port 0 can be unnumbered */
    if (adt_path_offset(adt, path) >= 0 || idx || !bare || adt_path_offset(adt, bare) < 0)
        return path;
    snprintf(path, size, "%s", bare);
    return path;
}

static void usb_ausb_bringup(uintptr_t phy, const char *phy_path)
{
    int node = adt_path_offset(adt, phy_path);
    u32 len;
    const u32 *tun = adt_getprop(adt, node, "tunable-device", &len);

    /* entries {width, offset, mask, value}; Linux writes the same values */
    for (u32 i = 0; tun && i + 4 <= len / 4; i += 4)
        mask32(phy + tun[i + 1], tun[i + 2], tun[i + 3]);

    set32(phy + AUSB_CTL, AUSB_CTL_RESET);
    udelay(20);
    clear32(phy + AUSB_CTL, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
    udelay(20);
    clear32(phy + AUSB_CTL, AUSB_CTL_RESET);
    udelay(1500);
    set32(phy + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);
    printf("usb: AUSB phy @0x%lx up (%u tunables)\n", phy, tun ? len / 16 : 0);
}

static dart_dev_t *usb_dart_init(u32 idx)
{
    int mapper_offset;
    char path[48];

    snprintf(path, sizeof(path), FMT_DART_MAPPER_PATH, idx, idx);
    mapper_offset = adt_path_offset(adt, path);
    if (mapper_offset < 0) {
        snprintf(path, sizeof(path), FMT_DART_DRD_MAPPER_PATH, idx, idx);
        mapper_offset = adt_path_offset(adt, path);
    }
    if (mapper_offset < 0) {
        usb_bare_path(path, sizeof(path), "/arm-io/dart-usb/mapper-usb-drd", idx);
        mapper_offset = adt_path_offset(adt, path);
    }
    if (mapper_offset < 0) {
        // Device not present
        return NULL;
    }

    u32 dart_idx;
    if (ADT_GETPROP(adt, mapper_offset, "reg", &dart_idx) < 0) {
        printf("usb: Error getting DART %s device index/\n", path);
        return NULL;
    }

    snprintf(path, sizeof(path), FMT_DART_PATH, idx);
    usb_bare_path(path, sizeof(path), "/arm-io/dart-usb", idx);
    return dart_init_adt(path, 1, dart_idx, false);
}

static int usb_drd_get_regs(u32 idx, struct usb_drd_regs *regs)
{
    int adt_drd_path[8];
    int adt_drd_offset;
    int adt_phy_path[8];
    int adt_phy_offset;
    char phy_path[32];
    char drd_path[32];

    snprintf(drd_path, sizeof(drd_path), FMT_DRD_PATH, idx);
    usb_bare_path(drd_path, sizeof(drd_path), "/arm-io/usb-drd", idx);
    adt_drd_offset = adt_path_offset_trace(adt, drd_path, adt_drd_path);
    if (adt_drd_offset < 0) {
        // Nonexistent device
        return -1;
    }

    snprintf(phy_path, sizeof(phy_path), FMT_ATC_PATH, idx);
    usb_bare_path(phy_path, sizeof(phy_path), "/arm-io/atc-phy", idx);
    adt_phy_offset = adt_path_offset_trace(adt, phy_path, adt_phy_path);
    if (adt_phy_offset < 0) {
        printf("usb: Error getting phy node %s\n", phy_path);
        return -1;
    }

    regs->ausb = adt_is_compatible(adt, adt_phy_offset, "atc-phy,t8027") ||
                 adt_is_compatible(adt, adt_phy_offset, "atc-phy,t8030");
    if (adt_get_reg(adt, adt_phy_path, "reg", regs->ausb ? 1 : 0, &regs->atc, NULL) < 0) {
        printf("usb: Error getting reg with index %d for %s.\n", regs->ausb ? 1 : 0, phy_path);
        return -1;
    }
    if (adt_get_reg(adt, adt_drd_path, "reg", 0, &regs->drd_regs, NULL) < 0) {
        printf("usb: Error getting reg with index 0 for %s.\n", drd_path);
        return -1;
    }
    regs->drd_regs_unk3 = 0;
    /* the pipehandler (reg 3) is the Type-C port's; the AUSB port has none */
    if (!regs->ausb && adt_get_reg(adt, adt_drd_path, "reg", 3, &regs->drd_regs_unk3, NULL) < 0) {
        printf("usb: Error getting reg with index 3 for %s.\n", drd_path);
        return -1;
    }

    return 0;
}

/*
 * The A12X/A12Z's dwc2 device controller at 0x25d100000, the one iBoot's DFU
 * uses and Linux runs its USB gadget on, has no ADT node, so no path above
 * powers it. Its PMGR devices: USB 112, C0_USBCTL 113, C0_USB2DEV 115, 119 and
 * C0-USB-DART 177.
 */
static void usb_t8027_dwc2_power(void)
{
    static const u32 t8027_usb_ps[] = {112, 113, 115, 119, 177};

    for (size_t i = 0; i < ARRAY_SIZE(t8027_usb_ps); i++) {
        if (pmgr_power_enable(t8027_usb_ps[i]) < 0)
            printf("usb: T8027 pmgr %u enable failed\n", t8027_usb_ps[i]);
    }
}

int usb_phy_bringup(u32 idx)
{
    char path[24];

    if (idx >= USB_IODEV_COUNT)
        return -1;

    struct usb_drd_regs usb_regs;
    if (usb_drd_get_regs(idx, &usb_regs) < 0)
        return -1;

    snprintf(path, sizeof(path), FMT_ATC_PATH, idx);
    usb_bare_path(path, sizeof(path), "/arm-io/atc-phy", idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    if (usb_regs.ausb) {
        char dart[24], drd[24];
        snprintf(dart, sizeof(dart), FMT_DART_PATH, idx);
        usb_bare_path(dart, sizeof(dart), "/arm-io/dart-usb", idx);
        snprintf(drd, sizeof(drd), FMT_DRD_PATH, idx);
        usb_bare_path(drd, sizeof(drd), "/arm-io/usb-drd", idx);
        if (pmgr_adt_power_enable(dart) < 0 || pmgr_adt_power_enable(drd) < 0)
            return -1;
        if (chip_id == T8027)
            usb_t8027_dwc2_power();
        usb_ausb_bringup(usb_regs.atc, path);
        return 0;
    }

    snprintf(path, sizeof(path), FMT_DART_PATH, idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    snprintf(path, sizeof(path), FMT_DRD_PATH, idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    write32(usb_regs.atc + 0x08, 0x01c1000f);
    write32(usb_regs.atc + 0x04, 0x00000003);
    write32(usb_regs.atc + 0x04, 0x00000000);
    write32(usb_regs.atc + 0x1c, 0x008c0813);
    write32(usb_regs.atc + 0x00, 0x00000002);

    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DUMMY);
    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_NONSELECTED_OVERRIDE, 0x9332);

    return 0;
}

dwc3_dev_t *usb_iodev_bringup(u32 idx)
{
    dart_dev_t *usb_dart = usb_dart_init(idx);
    if (!usb_dart)
        return NULL;

    struct usb_drd_regs usb_reg;
    if (usb_drd_get_regs(idx, &usb_reg) < 0)
        return NULL;

    /* the AUSB port's dwc3 sits behind both instances of dart-usb */
    if (usb_reg.ausb) {
        char path[24];
        u64 base;
        snprintf(path, sizeof(path), FMT_DART_PATH, idx);
        usb_bare_path(path, sizeof(path), "/arm-io/dart-usb", idx);
        int node[8];
        if (adt_path_offset_trace(adt, path, node) >= 0 &&
            adt_get_reg(adt, node, "reg", 0, &base, NULL) >= 0) {
            dart_mirror(usb_dart, base);
            printf("usb: %s instance 0 @0x%lx mirrors instance 1\n", path, (uintptr_t)base);
        }
    }

    return usb_dwc3_init(usb_reg.drd_regs, usb_dart);
}

#define USB_IODEV_WRAPPER(driver, name, pipe)                                                      \
    static ssize_t usb_##driver##_##name##_can_read(void *dev)                                     \
    {                                                                                              \
        return usb_##driver##_can_read(dev, pipe);                                                 \
    }                                                                                              \
                                                                                                   \
    static bool usb_##driver##_##name##_can_write(void *dev)                                       \
    {                                                                                              \
        return usb_##driver##_can_write(dev, pipe);                                                \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##driver##_##name##_read(void *dev, void *buf, size_t count)                \
    {                                                                                              \
        return usb_##driver##_read(dev, pipe, buf, count);                                         \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##driver##_##name##_write(void *dev, const void *buf, size_t count)         \
    {                                                                                              \
        return usb_##driver##_write(dev, pipe, buf, count);                                        \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##driver##_##name##_queue(void *dev, const void *buf, size_t count)         \
    {                                                                                              \
        return usb_##driver##_queue(dev, pipe, buf, count);                                        \
    }                                                                                              \
                                                                                                   \
    static void usb_##driver##_##name##_handle_events(void *dev)                                   \
    {                                                                                              \
        usb_##driver##_handle_events(dev);                                                         \
    }                                                                                              \
                                                                                                   \
    static void usb_##driver##_##name##_flush(void *dev)                                           \
    {                                                                                              \
        usb_##driver##_flush(dev, pipe);                                                           \
    }

USB_IODEV_WRAPPER(dwc2, 0, CDC_ACM_PIPE_0)
USB_IODEV_WRAPPER(dwc2, 1, CDC_ACM_PIPE_1)

USB_IODEV_WRAPPER(dwc3, 0, CDC_ACM_PIPE_0)
USB_IODEV_WRAPPER(dwc3, 1, CDC_ACM_PIPE_1)

#define USB_IODEV_OPS(driver, name, pipe)                                                          \
    {                                                                                              \
        .can_read = usb_##driver##_##name##_can_read,                                              \
        .can_write = usb_##driver##_##name##_can_write,                                            \
        .read = usb_##driver##_##name##_read,                                                      \
        .write = usb_##driver##_##name##_write,                                                    \
        .queue = usb_##driver##_##name##_queue,                                                    \
        .flush = usb_##driver##_##name##_flush,                                                    \
        .handle_events = usb_##driver##_##name##_handle_events,                                    \
    }

static struct iodev_ops iodev_usb_dwc2_ops = USB_IODEV_OPS(dwc2, 0, CDC_ACM_PIPE_0);
static struct iodev_ops iodev_usb_dwc2_sec_ops = USB_IODEV_OPS(dwc2, 1, CDC_ACM_PIPE_1);

static struct iodev_ops iodev_usb_dwc3_ops = USB_IODEV_OPS(dwc3, 0, CDC_ACM_PIPE_0);
static struct iodev_ops iodev_usb_dwc3_sec_ops = USB_IODEV_OPS(dwc3, 1, CDC_ACM_PIPE_1);

struct iodev iodev_usb_vuart = {
    .usage = 0,
    .lock = SPINLOCK_INIT,
};

static tps6598x_dev_t *hpm_init(i2c_dev_t *i2c, const char *hpm_path)
{
    tps6598x_dev_t *tps = tps6598x_init(hpm_path, i2c);
    if (!tps) {
        printf("usb: tps6598x_init failed for %s.\n", hpm_path);
        return NULL;
    }

    if (tps6598x_powerup(tps) < 0) {
        printf("usb: tps6598x_powerup failed for %s.\n", hpm_path);
        tps6598x_shutdown(tps);
        return NULL;
    }

    return tps;
}

void usb_spmi_init(void)
{
    for (int idx = 0; idx < USB_IODEV_COUNT; ++idx)
        usb_phy_bringup(idx); /* Fails on missing devices, just continue */

    usb_is_initialized = true;
}

static int usb_i2c_for_each_hpm(const char *i2c_path,
                                void (*cb)(i2c_dev_t *i2c, const char *hpm_path, const char *name,
                                           u32 idx, bool force),
                                bool force)
{
    char hpm_path[MAX_HPM_PATH_LEN];

    int i2c_node = adt_path_offset(adt, i2c_path);
    if (i2c_node < 0)
        return 0;

    int mngr_node = -1;
    bool has_direct_cd3217 = false;
    int child = i2c_node;
    ADT_FOREACH_CHILD(adt, child)
    {
        if (adt_is_compatible(adt, child, "usbc,manager")) {
            mngr_node = child;
            break;
        }
        if (adt_is_compatible(adt, child, "usbc,cd3217"))
            has_direct_cd3217 = true;
    }

    if (mngr_node < 0 && !has_direct_cd3217)
        return 0;

    const char *hpm_mngr_name = NULL;
    if (mngr_node >= 0) {
        hpm_mngr_name = adt_get_name(adt, mngr_node);
        if (!hpm_mngr_name || strnlen(hpm_mngr_name, 16) >= 16)
            return 0;
    }

    i2c_dev_t *i2c = i2c_init(i2c_path);
    if (!i2c) {
        printf("usb: i2c init failed for %s\n", i2c_path);
        return -1;
    }

    if (mngr_node >= 0) {
        int node = mngr_node;
        ADT_FOREACH_CHILD(adt, node)
        {
            const char *name = adt_get_name(adt, node);
            if (!name || memcmp(name, "hpm", 3) || !name[3] || name[4] != '\0')
                continue; // unexpected hpm node name
            u32 idx = name[3] - '0';
            if (idx >= USB_IODEV_COUNT)
                continue; // unexpected hpm index

            snprintf(hpm_path, sizeof(hpm_path), "%s/%s/%s", i2c_path, hpm_mngr_name, name);
            cb(i2c, hpm_path, name, idx, force);
        }
    } else {
        u32 idx = 0;
        int node = i2c_node;
        ADT_FOREACH_CHILD(adt, node)
        {
            if (!adt_is_compatible(adt, node, "usbc,cd3217"))
                continue;
            if (idx >= USB_IODEV_COUNT)
                break;

            const char *name = adt_get_name(adt, node);
            if (!name)
                continue;

            int ret = snprintf(hpm_path, sizeof(hpm_path), "%s/%s", i2c_path, name);
            if (ret < 0 || (size_t)ret >= sizeof(hpm_path))
                continue;

            cb(i2c, hpm_path, name, idx++, force);
        }
    }

    i2c_shutdown(i2c);

    return 0;
}

static void usb_init_hpm(i2c_dev_t *i2c, const char *hpm_path, const char *name, u32 idx,
                         bool force)
{
    UNUSED(force);

    tps6598x_dev_t *tps = hpm_init(i2c, hpm_path);
    if (!tps) {
        printf("usb: failed to init %s\n", name);
        return;
    }

    if (tps6598x_disable_irqs(tps, &tps6598x_irq_state[idx]))
        printf("usb: unable to disable IRQ masks for %s\n", name);

    tps6598x_shutdown(tps);
}

static int usb_init_i2c(const char *i2c_path)
{
    return usb_i2c_for_each_hpm(i2c_path, usb_init_hpm, false);
}

static void usb_t8020_dart_setup(void)
{
    if (pmgr_adt_power_enable("/arm-io/dart-usb") < 0)
        printf("usb: could not power dart-usb, trying it anyway\n");

    dart_dev_t *dart = dart_init_adt("/arm-io/dart-usb", 0, 0, false);
    if (!dart) {
        printf("usb: no dart-usb; DMA translation unavailable\n");
        return;
    }

    if (dart_map(dart, ram_base & 0xffffffff, (void *)ram_base, mem_size_actual) < 0)
        printf("usb: dart-usb flat map at 0x%lx failed\n", ram_base & 0xffffffff);
    else
        printf("usb: dart-usb stream 0 mapped for 32-bit DWC2 DMA\n");

    /* The T8020 EHCI and OHCI also issue 32-bit DMA. Only prepare a host
     * stream if the ADT assigns it to the corresponding controller. */
    static const char *const mappers[] = {
        [1] = "/arm-io/dart-usb/mapper-usbehci",
        [2] = "/arm-io/dart-usb/mapper-usbohci",
    };

    for (u32 sid = 1; sid < ARRAY_SIZE(mappers); sid++) {
        int node = adt_path_offset(adt, mappers[sid]);
        u32 stream;

        if (node < 0 || ADT_GETPROP(adt, node, "reg", &stream) < 0 || stream != sid)
            continue;

        dart_dev_t *host = dart_init_adt("/arm-io/dart-usb", 0, sid, false);
        if (!host) {
            printf("usb: dart-usb stream %u init failed\n", sid);
            continue;
        }

        if (dart_map(host, ram_base & 0xffffffff, (void *)ram_base, mem_size_actual) < 0)
            printf("usb: dart-usb stream %u flat map failed\n", sid);
        else
            printf("usb: dart-usb stream %u mapped for 32-bit host DMA\n", sid);
    }
}

int usb_complex_init(struct usb_complex_config *config)
{
    usb_type = USB_TYPE_DWC2;

    // based on ADT's /arm-io/usb-complex usb_widget, we actually want to remap most stuff
    // here since Linux can't do 64-bit EHCI
    switch (config->type) {
        case USBCOMPLEX_S5L8960X:
            write32(config->USBComplexBase + USBX_EHCI0_REMAP_CTL_S5L8960X,
                    USBX_REMAP_TO_DRAM_BITS_S5L8960X);
            write32(config->USBComplexBase + USBX_EHCI1_REMAP_CTL_S5L8960X,
                    USBX_REMAP_TO_DRAM_BITS_S5L8960X);
            write32(config->USBComplexBase + USBX_USBDEV_REMAP_CTL_S5L8960X,
                    USBX_REMAP_TO_DRAM_BITS_S5L8960X);
            write32(config->USBComplexBase + USBX_OHCI0_REMAP_CTL_S5L8960X,
                    USBX_REMAP_TO_DRAM_BITS_S5L8960X);
            break;
        case USBCOMPLEX_T8011:
            write32(config->USBComplexBase + USBX_CTL_T8011, USBX_CTL_EN_T8011);
            write32(config->USBComplexBase + USBX_USB2DEV_REMAP_CTL_T8011,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            write32(config->USBComplexBase + USBX_EHCI_REMAP_CTL_T8011,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            break;
        case USBCOMPLEX_T8020:
            /* T8020 uses the T8015 device-widget offset.  Keep address bits
             * zero for the DART IOVA and retain both DMA enable bits. */
            write32(config->USBComplexBase + USBX_CTL_T8011, USBX_CTL_EN_T8011);
            write32(config->USBComplexBase + USBX_USBDEV_REMAP_CTL_T8015,
                    USBX_REMAP_DMA_EN_ONLY_T8020);
            usb_t8020_dart_setup();
            break;
        case USBCOMPLEX_T8015:
            write32(config->USBComplexBase + USBX_CTL_T8011, USBX_CTL_EN_T8011);
            write32(config->USBComplexBase + USBX_EHCI0_REMAP_CTL_T8015,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            write32(config->USBComplexBase + USBX_OHCI0_REMAP_CTL_T8015,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            write32(config->USBComplexBase + USBX_EHCI1_REMAP_CTL_T8015,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            write32(config->USBComplexBase + USBX_USBDEV_REMAP_CTL_T8015,
                    USBX_REMAP_TO_DRAM_BITS_T8011);
            break;
        default:
            printf("usb: Unsupported complex type!\n");
            return -1;
    }

    write32(config->USB2Phy_Base + USBX_OTG_CFG0, config->cfg0_device);
    write32(config->USB2Phy_Base + USBX_OTG_CFG1, config->cfg1_device);

    set32(config->USB2Phy_Base + USBX_OTG_CTL, USBX_OTG_CTL_RESET);

    udelay(20);
    clear32(config->USB2Phy_Base + USBX_OTG_CTL, USBX_OTG_CTL_PWRDOWN | USBX_OTG_CTL_SIDDQ);
    udelay(20);
    clear32(config->USB2Phy_Base + USBX_OTG_CTL, USBX_OTG_CTL_RESET);
    udelay(20);
    clear32(config->USB2Phy_Base + USBX_OTG_SIG, USBX_OTG_SIG_VBUSDET_FORCE_EN);
    udelay(1500);

    dwc2_dev_t *opaque;
    struct iodev *usb_iodev;

    opaque = usb_dwc2_init(config->DWC2Base);
    if (!opaque)
        return -1;

    usb_iodev = memalign(SPINLOCK_ALIGN, sizeof(*usb_iodev));
    if (!usb_iodev)
        return -1;

    usb_iodev->ops = &iodev_usb_dwc2_ops;
    usb_iodev->opaque = opaque;
    usb_iodev->usage = USAGE_CONSOLE | USAGE_UARTPROXY;
    spin_init(&usb_iodev->lock);

    iodev_register_device(IODEV_USB0, usb_iodev);
    printf("USB0: initialized at %p\n", opaque);

    /* The proxy also listens on the second pipe, the host's raw way in. */
    usb_type = USB_TYPE_DWC2;
    usb_iodev_vuart_setup(IODEV_USB0);
    iodev_usb_vuart.usage = USAGE_UARTPROXY;

    usb_is_initialized = true;
    set32(config->USB2Phy_Base + USBX_OTG_SIG, USBX_OTG_SIG_VBUSDET_FORCE_EN);

    return 0;
}

int usb_complex_init_adt(void)
{
    int otgphyctrl_path[8], usbComplex_path[8];
    int usbComplex_offset, otgctl_offset;
    enum usb_complex_type type;
    u64 USBComplexBase, USB2Phy_Base = 0, DWC2Base;

    usbComplex_offset = adt_path_offset_trace(adt, "/arm-io/usb-complex", usbComplex_path);

    if (usbComplex_offset < 0)
        return -1;

    otgctl_offset = adt_path_offset_trace(adt, "/arm-io/otgphyctrl", otgphyctrl_path);
    if (otgctl_offset < 0) {
        printf("usb: No /arm-io/otgphyctrl node \n");
        return -1;
    }

    for (uint32_t i = 0, max = 2; i < max; ++i) {
        u64 ctlsize, ctlbase;
        if (adt_get_reg(adt, otgphyctrl_path, "reg", i, &ctlbase, &ctlsize) < 0) {
            printf("usb: failed to get /arm-io/otgphyctrl reg\n");
            return -1;
        }
        if (ctlsize == 0x20) {
            USB2Phy_Base = ctlbase;
            break;
        }
    }

    if (!USB2Phy_Base) {
        printf("usb: failed to parse /arm-io/otgphyctrl reg\n");
        return -1;
    }

    if (adt_get_reg(adt, usbComplex_path, "reg", 0, &USBComplexBase, NULL) < 0) {
        printf("usb: Error getting USBComplexBase Reg\n");
        return -1;
    }

    u32 cfg0, cfg1;
    if (ADT_GETPROP(adt, otgctl_offset, "cfg0-device", &cfg0) < 0) {
        printf("usb: Error getting CFG0 from otgctl \n");
        return -1;
    }
    if (ADT_GETPROP(adt, otgctl_offset, "cfg1-device", &cfg1) < 0) {
        printf("usb: Error getting CFG1 from otgctl \n");
        return -1;
    }

    // the usb-device on iPad Pro 2 is some USB3 device so derive dwc2 base from phy base instead
    DWC2Base = (USB2Phy_Base & ~0xfffULL) + 0x100000;

    if (adt_is_compatible(adt, usbComplex_offset, "usb-complex,t8020")) {
        type = USBCOMPLEX_T8020;
    } else if (adt_is_compatible(adt, usbComplex_offset, "usb-complex,s5l8960x")) {
        type = USBCOMPLEX_S5L8960X;
    } else if (adt_is_compatible(adt, usbComplex_offset, "usb-complex,t8015")) {
        type = USBCOMPLEX_T8015;
    }
    // This must be last because of the fallback compatible to usb-complex,t8011 on t8015
    else if (adt_is_compatible(adt, usbComplex_offset, "usb-complex,t8011")) {
        type = USBCOMPLEX_T8011;
    } else {
        printf("usb: unsupported USB complex type!\n");
        return -1;
    }

    /*
     * T8020 advertises four clock-gates (0x66, 0x67, 0x68, 0xf5).  The old
     * T8011 path only enabled indices 0 and 1, leaving the usb-device/DWC2
     * register block powered off.  The resulting first read at DWC2+0x40
     * raises a synchronous external abort on the XR.  Enable every gate on
     * T8020; retain the narrow historical sequence for older SoCs.
     */
    if (type == USBCOMPLEX_T8020) {
        printf("usb: T8020 enabling every usb-complex clock gate\n");
        if (pmgr_adt_power_enable("/arm-io/usb-complex") < 0) {
            printf("usb: could not enable all T8020 usb-complex power domains\n");
            return -1;
        }
    } else {
        if (pmgr_adt_power_enable_index("/arm-io/usb-complex", 0) < 0) {
            printf("usb: could not enable /arm-io/usb-complex power domain 0\n");
            return -1;
        }

        if (pmgr_adt_power_enable_index("/arm-io/usb-complex", 1) < 0) {
            printf("usb: could not enable /arm-io/usb-complex power domain 1\n");
            return -1;
        }
    }

    printf("usb: complex=%p phy=%p dwc2=%p cfg0=%08x cfg1=%08x type=%d\n", (void *)USBComplexBase,
           (void *)USB2Phy_Base, (void *)DWC2Base, cfg0, cfg1, type);

    struct usb_complex_config config = {
        .USBComplexBase = USBComplexBase,
        .USB2Phy_Base = USB2Phy_Base,
        .DWC2Base = DWC2Base,
        .cfg0_device = cfg0,
        .cfg1_device = cfg1,
        .type = type,
    };

    return usb_complex_init(&config);
}

void usb_init(void)
{
    if (usb_is_initialized)
        return;

    /*
     * M3/M4 models do not use i2c, but instead SPMI with a new controller.
     * We can get USB going for now by just bringing up the phys.
     */
    if (adt_path_offset(adt, "/arm-io/nub-spmi-a0/hpm0") > 0) {
        usb_spmi_init();
        return;
    }

    /*
     * A7-A11 uses a custom internal otg phy with the peripheral part
     * being dwc2, role switch seems custom.
     */
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0) {
        usb_complex_init_adt();
        return;
    }

    if (adt_is_compatible(adt, 0, "J180dAP") && usb_init_i2c("/arm-io/i2c3") < 0)
        return;
    if (usb_init_i2c("/arm-io/i2c0") < 0)
        return;

    for (int idx = 0; idx < USB_IODEV_COUNT; ++idx)
        usb_phy_bringup(idx); /* Fails on missing devices, just continue */

    usb_is_initialized = true;
}

static void usb_restore_hpm(i2c_dev_t *i2c, const char *hpm_path, const char *name, u32 idx,
                            bool force)
{
    if (iodev_get_usage(IODEV_USB0 + idx) && !force)
        return;

    if (!tps6598x_irq_state[idx].valid)
        return;

    tps6598x_dev_t *tps = hpm_init(i2c, hpm_path);
    if (!tps)
        return;

    if (tps6598x_restore_irqs(tps, &tps6598x_irq_state[idx]))
        printf("usb: unable to restore IRQ masks for %s\n", name);

    tps6598x_shutdown(tps);
}

void usb_i2c_restore_irqs(const char *i2c_path, bool force)
{
    usb_i2c_for_each_hpm(i2c_path, usb_restore_hpm, force);
}

void usb_hpm_restore_irqs(bool force)
{
    /*
     * Do not try to restore irqs on M3/M4 which don't use i2c
     */
    if (adt_path_offset(adt, "/arm-io/nub-spmi-a0/hpm0") > 0)
        return;

    /*
     * Do not try to restore irqs on A7-A11 which don't use i2c
     */
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0)
        return;

    if (adt_is_compatible(adt, 0, "J180dAP"))
        usb_i2c_restore_irqs("/arm-io/i2c3", force);
    usb_i2c_restore_irqs("/arm-io/i2c0", force);
}

void usb_iodev_init(void)
{
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0) {
        return; // already init in usb_init() since we do have only 1 usb port
    }
    for (int i = FIRST_USB_IODEV; i < USB_IODEV_COUNT; i++) {
        dwc3_dev_t *opaque;
        struct iodev *usb_iodev;

        opaque = usb_iodev_bringup(i);
        if (!opaque)
            continue;

        usb_iodev = memalign(SPINLOCK_ALIGN, sizeof(*usb_iodev));
        if (!usb_iodev)
            continue;

        usb_iodev->ops = &iodev_usb_dwc3_ops;
        usb_iodev->opaque = opaque;
        usb_iodev->usage = USAGE_CONSOLE | USAGE_UARTPROXY;
        spin_init(&usb_iodev->lock);

        iodev_register_device(IODEV_USB0 + i, usb_iodev);
        printf("USB%d: initialized at %p\n", i, opaque);
    }
}

void usb_iodev_shutdown(void)
{
    for (int i = FIRST_USB_IODEV; i < USB_IODEV_COUNT; i++) {
        struct iodev *usb_iodev = iodev_unregister_device(IODEV_USB0 + i);
        if (!usb_iodev)
            continue;

        printf("USB%d: shutdown\n", i);
        if (usb_type == USB_TYPE_DWC2) {
            usb_dwc2_shutdown(usb_iodev->opaque);
            return;
        } else {
            usb_dwc3_shutdown(usb_iodev->opaque);
        }
        free(usb_iodev);
    }
}

void usb_iodev_vuart_setup(iodev_id_t iodev)
{
    if (iodev < IODEV_USB0 || iodev >= IODEV_USB0 + USB_IODEV_COUNT)
        return;

    iodev_usb_vuart.ops =
        usb_type == USB_TYPE_DWC2 ? &iodev_usb_dwc2_sec_ops : &iodev_usb_dwc3_sec_ops;
    iodev_usb_vuart.opaque = iodev_get_opaque(iodev);
}
