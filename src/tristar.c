/* SPDX-License-Identifier: MIT */

#include "tristar.h"
#include "adt.h"
#include "i2c.h"
#include "smc.h"
#include "types.h"
#include "utils.h"

/*
 * The Lightning port controller (NXP CBTL1610, "Tristar") switches the port's
 * data lines between USB, UART and a measuring input for charger detection.
 * iBoot can hand over in the middle of such a measurement. No USB host then
 * sees the device, whatever runs on it, until the plug is inserted again.
 */
#define TRISTAR_ADDR 0x1a

#define TRISTAR_DX_CTRL           0x01 // 0: the default, USB on the pair the plug's side selects
#define TRISTAR_CHG_DET           0x03 // 0: no source for charger detection
#define TRISTAR_REV               0x0f
#define TRISTAR_REV_CBTL1610(rev) (((rev) & 0xf0) == 0x80)

static const char *const tristar_buses[] = {
    "/arm-io/i2c0",     "/arm-io/i2c1", "/arm-io/i2c2", "/arm-io/i2c3",
    "/arm-io/smc-i2c1", // T8015 (CBTL1612, same registers)
};

static int tristar_reset_switch(i2c_dev_t *i2c)
{
    u8 rev, dx, det;

    if (i2c_read_reg8(i2c, TRISTAR_ADDR, TRISTAR_REV, &rev))
        return -1;
    if (!TRISTAR_REV_CBTL1610(rev)) {
        printf("tristar: Unknown revision 0x%02x, left alone\n", rev);
        return 0;
    }
    if (i2c_read_reg8(i2c, TRISTAR_ADDR, TRISTAR_DX_CTRL, &dx) ||
        i2c_read_reg8(i2c, TRISTAR_ADDR, TRISTAR_CHG_DET, &det))
        return -1;
    if (!dx && !det)
        return 0;

    printf("tristar: Port left on charger detection (0x%02x, 0x%02x), back to USB\n", dx, det);
    if (i2c_write_reg8(i2c, TRISTAR_ADDR, TRISTAR_CHG_DET, 0) ||
        i2c_write_reg8(i2c, TRISTAR_ADDR, TRISTAR_DX_CTRL, 0))
        return -1;
    return 0;
}

void tristar_init(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(tristar_buses); i++) {
        const char *bus = tristar_buses[i];
        char node[32];

        snprintf(node, sizeof(node), "%s/tristar", bus);
        if (adt_path_offset(adt, node) < 0)
            continue;

        smc_power_on(); // T8015's bus is behind the SMC's power gates; does nothing on other chips
        i2c_dev_t *i2c = i2c_init(bus);
        if (!i2c)
            return;
        if (tristar_reset_switch(i2c))
            printf("tristar: No answer on %s\n", bus);
        i2c_shutdown(i2c);
        return;
    }
}
