/* SPDX-License-Identifier: MIT */

#include "buttons.h"
#include "adt.h"
#include "smc.h"
#include "string.h"
#include "utils.h"

/*
 * The volume and power keys, wired as the ADT's /buttons says. A property
 * function-button_NAME is either
 *
 *   phandle, 'GPIO', pin, flags    a pin of that GPIO controller, low when pressed
 *   phandle, 'btnR', key           an SMC key, 1 when pressed (A11 and later)
 *
 * and one device can have both: the A12 iPads' volume-down is a pin, their
 * other keys are the SMC's.
 */
#define FUNC_GPIO 0x4750494f /* 'GPIO' */
#define FUNC_SMC  0x62746e52 /* 'btnR' */

#define GPIO_PATH "/arm-io/gpio"

/* pinctrl-apple-gpio's direction_input: a GPIO, no interrupt, input enabled */
#define GPIO_DATA       BIT(0)
#define GPIO_INPUT_MASK 0x26f
#define GPIO_INPUT      0x20e

static struct button {
    const char *prop;
    u32 bit;
    u64 reg;
    u32 key;
} buttons[] = {
    {.prop = "function-button_volup", .bit = BUTTON_VOLUP},
    {.prop = "function-button_voldown", .bit = BUTTON_VOLDOWN},
    {.prop = "function-button_hold", .bit = BUTTON_POWER},
};

#ifndef __arm__
static smc_dev_t *smc;
#endif

static bool button_find(struct button *button, int node)
{
    u32 len, phandle;
    const u32 *func = adt_getprop(adt, node, button->prop, &len);

    button->reg = 0;
    button->key = 0;
    if (!func || len < 12)
        return false;

    if (func[1] == FUNC_GPIO && len >= 16) {
        int path[8];
        u64 base;
        int gpio = adt_path_offset_trace(adt, GPIO_PATH, path);

        if (gpio < 0 || ADT_GETPROP(adt, gpio, "AAPL,phandle", &phandle) < 0 ||
            phandle != func[0] || adt_get_reg(adt, path, "reg", 0, &base, NULL) < 0)
            return false;
#ifdef __arm__
        /* 32-bit Apple ADTs (S5L8930X..S5L8955X) encode GPIO pins as (port << 8) | bit (8/port). */
        u32 pin = ((func[2] >> 8) << 3) | (func[2] & 7);
        button->reg = base + 4 * pin;
#else
        button->reg = base + 4 * func[2];
        mask32(button->reg, GPIO_INPUT_MASK, GPIO_INPUT);
#endif
        return true;
    }

#ifndef __arm__
    if (func[1] == FUNC_SMC) {
        u32 value;

        if (!smc)
            smc = smc_init();
        if (!smc || smc_read_u32(smc, func[2], &value))
            return false;
        button->key = func[2];
        return true;
    }
#endif
    return false;
}

bool buttons_init(void)
{
    u32 found = 0;
    int node = adt_path_offset(adt, "/buttons");

    if (node < 0) {
        printf("buttons: none in the ADT\n");
        return false;
    }

    for (size_t i = 0; i < ARRAY_SIZE(buttons); i++) {
        if (button_find(&buttons[i], node))
            found |= buttons[i].bit;
        else
            printf("buttons: no %s\n", buttons[i].prop);
    }
    return (found & BUTTON_POWER) && (found & (BUTTON_VOLUP | BUTTON_VOLDOWN));
}

u32 buttons_read(void)
{
    u32 pressed = 0;

    for (size_t i = 0; i < ARRAY_SIZE(buttons); i++) {
        struct button *button = &buttons[i];

        if (button->reg && !(read32(button->reg) & GPIO_DATA))
            pressed |= button->bit;
#ifndef __arm__
        u32 value;
        if (button->key && smc) {
            if (smc_read_u32(smc, button->key, &value)) {
                printf("buttons: the SMC does not answer\n");
                buttons_shutdown();
                return 0;
            }
            if (value & 1)
                pressed |= button->bit;
        }
#endif
    }
    return pressed;
}

void buttons_shutdown(void)
{
#ifndef __arm__
    if (smc)
        smc_shutdown(smc);
    smc = NULL;
#endif
    for (size_t i = 0; i < ARRAY_SIZE(buttons); i++) {
        buttons[i].reg = 0;
        buttons[i].key = 0;
    }
}
