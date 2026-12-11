/* SPDX-License-Identifier: GPL-2.0-or-later */

#include <stdarg.h>

#include "adt.h"
#include "iodev.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "vsprintf.h"

#define DATA_TX8      0x4004
#define DATA_TX_FREE  0x4014
#define DATA_RX8      0x401c
#define DATA_RX_COUNT 0x402c

static u64 uart_base = 0;
static u32 tx_free_mask = ~0U;

static inline u32 dockchannel_uart_tx_free(void)
{
    return read32(uart_base + DATA_TX_FREE) & tx_free_mask;
}

int dockchannel_uart_init(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/dockchannel-uart", path);

    if (node < 0)
        return -1;

    if (adt_get_reg(adt, path, "reg", 0, &uart_base, NULL)) {
        printf("!!! Failed to get dockchannel UART reg property!\n");
        return -1;
    }

    u32 mask = 0;
    if (adt_getprop_exact(adt, node, "dock-wstat-mask", &mask, sizeof(mask)) && mask)
        tx_free_mask = mask;

    printf("Initialized dockchannel UART at 0x%lx\n", uart_base);

    return 0;
}

/*
 * Non-blocking TX write: samples DATA_TX_FREE once to avoid tight MMIO status
 * polling (which hangs base M4) and writes up to min(count, avail) bytes.
 * Returns the number of bytes actually written (0 if uninitialized or full).
 */
size_t dockchannel_uart_write(const void *buf, size_t count)
{
    const u8 *p = buf;

    if (!uart_base || !count)
        return 0;

    size_t chunk = min(count, (size_t)dockchannel_uart_tx_free());
    for (size_t i = 0; i < chunk; i++)
        write32(uart_base + DATA_TX8, p[i]);

    return chunk;
}

void dockchannel_uart_putbyte(u8 c)
{
    dockchannel_uart_write(&c, 1);
}

u8 dockchannel_uart_getbyte(void)
{
    if (!uart_base)
        return 0;

    while (read32(uart_base + DATA_RX_COUNT) == 0)
        udelay(1);

    return read32(uart_base + DATA_RX8) >> 8;
}

void dockchannel_uart_putchar(u8 c)
{
    if (c == '\n') {
        const u8 crlf[2] = {'\r', '\n'};
        dockchannel_uart_write(crlf, sizeof(crlf));
        return;
    }

    dockchannel_uart_write(&c, 1);
}

u8 dockchannel_uart_getchar(void)
{
    return dockchannel_uart_getbyte();
}

void dockchannel_uart_puts(const char *s)
{
    size_t len = strlen(s);

    if (len)
        dockchannel_uart_write(s, len);

    dockchannel_uart_putchar('\n');
}

size_t dockchannel_uart_read(void *buf, size_t count)
{
    u8 *p = buf;
    size_t recvd = 0;

    while (count--) {
        *p++ = dockchannel_uart_getbyte();
        recvd++;
    }

    return recvd;
}

int dockchannel_uart_printf(const char *fmt, ...)
{
    va_list args;
    char buffer[512];
    int i;

    va_start(args, fmt);
    i = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (i > 0)
        dockchannel_uart_write(buffer, min((size_t)i, sizeof(buffer) - 1));

    return i;
}

static bool dockchannel_uart_iodev_can_write(void *opaque)
{
    UNUSED(opaque);

    if (!uart_base)
        return false;

    return dockchannel_uart_tx_free() > 0;
}

static ssize_t dockchannel_uart_iodev_can_read(void *opaque)
{
    UNUSED(opaque);

    if (!uart_base)
        return 0;

    return read32(uart_base + DATA_RX_COUNT);
}

static ssize_t dockchannel_uart_iodev_read(void *opaque, void *buf, size_t len)
{
    UNUSED(opaque);
    return dockchannel_uart_read(buf, len);
}

static ssize_t dockchannel_uart_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);

    if (!uart_base)
        return -1;

    return dockchannel_uart_write(buf, len);
}

static struct iodev_ops iodev_dockchannel_uart_ops = {
    .can_read = dockchannel_uart_iodev_can_read,
    .can_write = dockchannel_uart_iodev_can_write,
    .read = dockchannel_uart_iodev_read,
    .write = dockchannel_uart_iodev_write,
};

struct iodev iodev_dockchannel_uart = {
    .ops = &iodev_dockchannel_uart_ops,
    .usage = USAGE_CONSOLE | USAGE_UARTPROXY,
    .lock = SPINLOCK_INIT,
};
