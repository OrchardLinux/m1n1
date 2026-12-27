/* SPDX-License-Identifier: MIT */

#include <stdarg.h>

#include "adt.h"
#include "exception.h"
#include "iodev.h"
#include "memory.h"
#include "types.h"
#include "uart.h"
#include "uart_regs.h"
#include "utils.h"
#include "vsprintf.h"

#define UART_CLOCK 24000000

static u64 uart_base = 0;
static u32 ucon_from_iboot;

int uart_init(void)
{
    int path[8];
    const char *uart_path;

    if (adt_path_offset_trace(adt, "/arm-io/uart6/debug-console", NULL) > 0) {
        uart_path = "/arm-io/uart6";
        /* T2 ADT does not have /arm-io/uart0/debug-console, but it is the correct UART */
    } else if (adt_path_offset_trace(adt, "/arm-io/uart0", NULL) > 0) {
        uart_path = "/arm-io/uart0";
    } else {
        printf("!!!Debug UART node not found!\n");
        return -1;
    }

    adt_path_offset_trace(adt, uart_path, path);

    if (adt_get_reg(adt, path, "reg", 0, &uart_base, NULL)) {
        printf("!!! Failed to get UART reg property!\n");
        return -1;
    }

#ifdef __arm__
    /*
     * On 32-bit production iBoot, the debug UART is clock-gated off unless
     * /chosen/debug-enabled is non-zero. On S5L8950X (A6), reading MMIO of a
     * clock-gated peripheral stalls the AXI bus permanently without raising a
     * Data Abort, so never touch uart_base when debug-enabled is 0.
     */
    int chosen = adt_path_offset(adt, "/chosen");
    u32 debug_enabled = 0;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "debug-enabled", &debug_enabled) < 0 ||
        !debug_enabled) {
        uart_base = 0;
        return -1;
    }

    exc_count = 0;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    ucon_from_iboot = read32(uart_base + UCON);
    u32 utrstat = read32(uart_base + UTRSTAT);
    exc_guard = GUARD_OFF;

    if (exc_count || !(ucon_from_iboot & 0x0c) || !(utrstat & UTRSTAT_TXBE)) {
        uart_base = 0;
        return -1;
    }
#else
    ucon_from_iboot = read32(uart_base + UCON);
#endif

    /* A production iPhone's iBoot leaves the receiver off: turn it on (polled),
       or the proxy never hears the host. */
    if (FIELD_GET(UCON_RXMODE, ucon_from_iboot) == UCON_MODE_OFF)
        write32(uart_base + UCON,
                (ucon_from_iboot & ~UCON_RXMODE) | FIELD_PREP(UCON_RXMODE, UCON_MODE_IRQ));

    return 0;
}

void uart_show_rx(void)
{
    if (uart_base)
        printf("UART: @0x%lx UCON 0x%x -> 0x%x, UFCON 0x%x\n", uart_base, ucon_from_iboot,
               read32(uart_base + UCON), read32(uart_base + UFCON));
}

void uart_putbyte(u8 c)
{
    if (!uart_base)
        return;

    while (!(read32(uart_base + UTRSTAT) & UTRSTAT_TXBE))
        ;

    write32(uart_base + UTXH, c);
}

u8 uart_getbyte(void)
{
    if (!uart_base)
        return 0;

    while (!(read32(uart_base + UTRSTAT) & UTRSTAT_RXD))
        ;

    return read32(uart_base + URXH);
}

void uart_putchar(u8 c)
{
    if (c == '\n')
        uart_putbyte('\r');

    uart_putbyte(c);
}

u8 uart_getchar(void)
{
    return uart_getbyte();
}

void uart_puts(const char *s)
{
    extern volatile bool m1n1_os_running;

    if (m1n1_os_running && !mmu_active())
        return;
    while (*s)
        uart_putchar(*(s++));

    uart_putchar('\n');
}

void uart_write(const void *buf, size_t count)
{
    const u8 *p = buf;

    while (count--)
        uart_putbyte(*p++);
}

size_t uart_read(void *buf, size_t count)
{
    u8 *p = buf;
    size_t recvd = 0;

    while (count--) {
        *p++ = uart_getbyte();
        recvd++;
    }

    return recvd;
}

void uart_setbaud(int baudrate)
{
    if (!uart_base)
        return;

    u8 oversample = min(16, UART_CLOCK / baudrate);

    uart_flush();
    write32(uart_base + UBRDIV,
            FIELD_PREP(UBRDIV_DIV, ((UART_CLOCK / baudrate + 7) / oversample) - 1) |
                FIELD_PREP(UBRDIV_OVERSAMPLE, 0x10 - oversample));
}

void uart_flush(void)
{
    if (!uart_base)
        return;

    while (!(read32(uart_base + UTRSTAT) & UTRSTAT_TXE))
        ;
}

void uart_clear_irqs(void)
{
    if (!uart_base)
        return;

    write32(uart_base + UTRSTAT, UTRSTAT_TXTHRESH | UTRSTAT_RXTHRESH | UTRSTAT_RXTO);
}

int uart_printf(const char *fmt, ...)
{
    va_list args;
    char buffer[512];
    int i;

    va_start(args, fmt);
    i = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    uart_write(buffer, min(i, (int)(sizeof(buffer) - 1)));

    return i;
}

static bool uart_iodev_can_write(void *opaque)
{
    UNUSED(opaque);
    return true;
}

static ssize_t uart_iodev_can_read(void *opaque)
{
    UNUSED(opaque);

    if (!uart_base)
        return 0;

    return (read32(uart_base + UTRSTAT) & UTRSTAT_RXD) ? 1 : 0;
}

static ssize_t uart_iodev_read(void *opaque, void *buf, size_t len)
{
    UNUSED(opaque);
    return uart_read(buf, len);
}

static ssize_t uart_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);
    uart_write(buf, len);
    return len;
}

static ssize_t uart_iodev_write_nowait(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);
    const u8 *p = buf;
    size_t sent = 0;

    if (!uart_base)
        return len;

    while (sent < len && (read32(uart_base + UTRSTAT) & UTRSTAT_TXBE))
        write32(uart_base + UTXH, p[sent++]);

    return sent;
}

static struct iodev_ops iodev_uart_ops = {
    .can_read = uart_iodev_can_read,
    .can_write = uart_iodev_can_write,
    .read = uart_iodev_read,
    .write = uart_iodev_write,
    .write_nowait = uart_iodev_write_nowait,
};

struct iodev iodev_uart = {
    .ops = &iodev_uart_ops,
    .usage = USAGE_CONSOLE | USAGE_UARTPROXY,
    .lock = SPINLOCK_INIT,
};
