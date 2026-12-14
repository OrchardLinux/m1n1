/* SPDX-License-Identifier: MIT */

#include "devicetree.h"
#include "adt.h"
#include "utils.h"

#include "libfdt/libfdt.h"

void dt_parse_ranges(void *dt, int node, struct dt_ranges_tbl *ranges)
{
    int len;
    const struct fdt_property *ranges_prop = fdt_get_property(dt, node, "ranges", &len);
    if (ranges_prop && len > 0) {
        int idx = 0;
        int num_entries = len / sizeof(fdt64_t);
        if (num_entries > DT_MAX_RANGES)
            num_entries = DT_MAX_RANGES;

        const fdt64_t *entry = (const fdt64_t *)ranges_prop->data;
        for (int i = 0; i < num_entries; ++i) {
            u64 start = fdt64_ld(entry++);
            u64 parent = fdt64_ld(entry++);
            u64 size = fdt64_ld(entry++);
            if (size) {
                ranges[idx].start = start;
                ranges[idx].parent = parent;
                ranges[idx].size = size;
                idx++;
            }
        }
    }
}

u64 dt_translate(struct dt_ranges_tbl *ranges, const fdt64_t *reg)
{
    u64 addr = fdt64_ld(reg);
    for (int idx = 0; idx < DT_MAX_RANGES; ++idx) {
        if (ranges[idx].size == 0)
            break;
        if (addr >= ranges[idx].start && addr < ranges[idx].start + ranges[idx].size)
            return ranges[idx].parent - ranges[idx].start + addr;
    }

    return addr;
}

u64 dt_get_address(void *dt, int node)
{
    int parent = fdt_parent_offset(dt, node);

    // find parent with "ranges" property
    while (parent >= 0) {
        if (fdt_getprop(dt, parent, "ranges", NULL))
            break;

        parent = fdt_parent_offset(dt, parent);
    }

    if (parent < 0)
        return 0;

    // parse ranges for address translation
    struct dt_ranges_tbl ranges[DT_MAX_RANGES] = {0};
    dt_parse_ranges(dt, parent, ranges);

    const fdt64_t *reg = fdt_getprop(dt, node, "reg", NULL);
    if (!reg)
        return 0;

    return dt_translate(ranges, reg);
}

/*
 * Find an arm-io function node such as "wlan" or "bluetooth". Newer SoCs
 * put it directly below /arm-io, while A9-A11 put it below the UART that
 * talks to the module (e.g. /arm-io/uart2/wlan).
 */
int adt_find_arm_io_function(const char *name)
{
    char path[64];
    snprintf(path, sizeof(path), "/arm-io/%s", name);
    int anode = adt_path_offset(adt, path);
    if (anode >= 0)
        return anode;

    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return arm_io;

    int child = arm_io;
    ADT_FOREACH_CHILD(adt, child)
    {
        anode = adt_subnode_offset(adt, child, name);
        if (anode >= 0)
            return anode;
    }
    return -1;
}

int dt_set_touchscreen(void *dt)
{
    static const struct {
        const char *adt;
        const char *fdt;
    } calibrations[] = {
        {"multi-touch-calibration", "apple,z2-cal-blob"},
        {"orb-gap-cal", "apple,z2-orb-gap-cal-blob"},
        {"orb-force-cal", "apple,z2-orb-force-cal-blob"},
        {"shape-dynamic-accel-cal", "apple,z2-shape-accel-cal-blob"},
        {"multitouch-to-display-offset", "apple,z2-display-offset-cal-blob"},
        {"firefly-calibration", "apple,z2-firefly-cal-blob"},
        {"firefly-p100-calibration", "apple,z2-firefly-p100-cal-blob"},
        {"ext-multi-touch-calibration", "apple,z2-ext-cal-blob"},
        {"pressure-effect-correction", "apple,z2-pressure-cal-blob"},
        {"prox-calibration", "apple,z2-prox-cal-blob"},
        /* iPad 8 (K1F19,9): its full-scale and Kona calibrations. */
        {"pbr-calibration", "apple,z2-pbr-cal-blob"},
        {"kona-2h-calibration", "apple,z2-kona-2h-cal-blob"},
        /* iPad Pro (K1F18,4): tap-to-wake touch (TTWC) and Firefly (PTWC) calibrations. */
        {"ttw-touch-calibration", "apple,z2-ttw-touch-cal-blob"},
        {"ttw-firefly-calibration", "apple,z2-ttw-firefly-cal-blob"},
        /* iPhone X (hid-transport,k1): the 3D Touch calibrations its firmware loads. */
        {"luna-force-calibration", "apple,luna-force-calibration"},
        {"luna-pixel-map", "apple,luna-pixel-map"},
        {"luna-shape-graffix-calibration", "apple,luna-shape-graffix-calibration"},
        {"luna-shape-speaker-calibration", "apple,luna-shape-speaker-calibration"},
        {"luna-shape-soc-calibration", "apple,luna-shape-soc-calibration"},
        {"luna-shape-receiver-calibration", "apple,luna-shape-receiver-calibration"},
        {"luna-shape-pmic-calibration", "apple,luna-shape-pmic-calibration"},
        {"luna-shape-flex-noise", "apple,luna-shape-flex-noise"},
        {"luna-racer-tmon-comp", "apple,luna-racer-tmon-comp"},
        {"luna-afe-calibration", "apple,luna-afe-calibration"},
        /* Which firmware variant this unit needs; the driver loads that one. */
        {"hid-merge-personality", "apple,hid-merge-personality"},
    };
    const char *path = fdt_get_alias(dt, "touchscreen0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0) {
        printf("FDT: touchscreen0 alias points at nonexistent node\n");
        return node;
    }

    int anode = adt_find_arm_io_function("multi-touch");
    if (anode < 0) {
        printf("ADT: multi-touch node not found\n");
        return 0;
    }

    for (size_t i = 0; i < ARRAY_SIZE(calibrations); i++) {
        u32 len;
        const u8 *blob = adt_getprop(adt, anode, calibrations[i].adt, &len);
        /* Unprovisioned units carry a "syscfg/..." reference instead of data. */
        if (!blob || !len || (len >= 7 && !memcmp(blob, "syscfg/", 7)))
            continue;
        int ret = fdt_setprop(dt, node, calibrations[i].fdt, blob, len);
        if (ret < 0) {
            printf("FDT: failed to set %s\n", calibrations[i].fdt);
            return ret;
        }
    }
    return 0;
}
