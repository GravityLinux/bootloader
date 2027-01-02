/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "spmi.h"
#include "adt.h"
#include "cpu_regs.h"
#include "malloc.h"
#include "string.h"

#define SPMI_OPC_RESET    0x10
#define SPMI_OPC_SLEEP    0x11
#define SPMI_OPC_SHUTDOWN 0x12
#define SPMI_OPC_WAKEUP   0x13

#define SPMI_OPC_SLAVE_DESC 0x1c

#define SPMI_OPC_EXT_WRITE  0x00
#define SPMI_OPC_EXT_READ   0x20
#define SPMI_OPC_EXT_WRITEL 0x30
#define SPMI_OPC_EXT_READL  0x38
#define SPMI_OPC_WRITE      0x40
#define SPMI_OPC_READ       0x60
#define SPMI_OPC_ZERO_WRITE 0x80

#define SPMI_CTL_IRQ_EN   BIT(0)
#define SPMI_CTL_WAKE_ARM (BIT(25) | SPMI_CTL_IRQ_EN)

struct spmi_regs {
    size_t status_offset;
    size_t cmd_offset;
    size_t reply_offset;
    size_t ctl_offset;
    size_t irq_en_offset;
    size_t irq_sts_offset;
    size_t cmd_irq_sts_offset;
    u32 irq_en_words;
    u32 irq_sts_words;

    u32 cmd_extra_mask;
    u32 cmd_active_mask;
    u32 cmd_addr_mask;
    u32 cmd_opcode_mask;

    u32 reply_frame_parity_mask;
    u32 reply_ack_mask;
    u32 reply_addr_mask;
    u32 reply_opcode_mask;

    u32 status_rx_empty_mask;
    u32 status_rx_count_mask;
    u32 status_tx_empty_mask;
    u32 status_tx_count_mask;
};

static const struct spmi_regs regs_gen1 = {
    .status_offset = 0x00,
    .cmd_offset = 0x04,
    .reply_offset = 0x08,
    .ctl_offset = 0x40,
    .irq_en_offset = 0x20,
    .irq_sts_offset = 0x60,
    .cmd_irq_sts_offset = 0,
    .irq_en_words = 1,
    .irq_sts_words = 9,

    .cmd_extra_mask = GENMASK(31, 16),
    .cmd_active_mask = BIT(15),
    .cmd_addr_mask = GENMASK(14, 8),
    .cmd_opcode_mask = GENMASK(7, 0),

    .reply_frame_parity_mask = GENMASK(31, 16),
    .reply_ack_mask = BIT(15),
    .reply_addr_mask = GENMASK(14, 8),
    .reply_opcode_mask = GENMASK(7, 0),

    .status_rx_empty_mask = BIT(24),
    .status_rx_count_mask = GENMASK(23, 16),
    .status_tx_empty_mask = BIT(8),
    .status_tx_count_mask = GENMASK(7, 0),
};

static const struct spmi_regs regs_gen4 = {
    .status_offset = 0x200,
    .cmd_offset = 0x210,
    .reply_offset = 0x220,
    .ctl_offset = 0x420,
    .irq_en_offset = 0x400,
    .irq_sts_offset = 0x600,
    .cmd_irq_sts_offset = 0x620,
    .irq_en_words = 2,
    .irq_sts_words = 8,

    .cmd_extra_mask = GENMASK(31, 16),
    .cmd_active_mask = BIT(15),
    .cmd_addr_mask = GENMASK(14, 8),
    .cmd_opcode_mask = GENMASK(7, 0),

    .reply_frame_parity_mask = GENMASK(31, 16),
    .reply_ack_mask = BIT(15),
    .reply_addr_mask = GENMASK(14, 8),
    .reply_opcode_mask = GENMASK(7, 0),

    .status_rx_empty_mask = BIT(30),
    .status_rx_count_mask = GENMASK(23, 16),
    .status_tx_empty_mask = BIT(14),
    .status_tx_count_mask = GENMASK(7, 0),
};

struct spmi_dev {
    uintptr_t base;
    const struct spmi_regs *regs;
    bool gen4;
    u32 irq_en[2];
};

spmi_dev_t *spmi_init(const char *adt_node)
{
    int adt_path[8];
    int adt_offset = adt_path_offset_trace(adt, adt_node, adt_path);
    if (adt_offset < 0) {
        printf("spmi: Error getting %s node\n", adt_node);
        return NULL;
    }

    u64 base;
    if (adt_get_reg(adt, adt_path, "reg", 0, &base, NULL) < 0) {
        printf("spmi: Error getting %s regs\n", adt_node);
        return NULL;
    }

    s32 gen;
    int ret = ADT_GETPROP(adt, adt_offset, "gen", &gen);
    if (ret == -1) // NotFound
        gen = -1;
    else if (ret < 0) {
        printf("spmi: Error getting %s gen\n", adt_node);
        return NULL;
    }

    spmi_dev_t *dev = calloc(1, sizeof(*dev));
    if (!dev)
        return NULL;

    dev->base = base;
    dev->gen4 = (gen >= 4);
    dev->regs = dev->gen4 ? &regs_gen4 : &regs_gen1;

    int child = adt_offset;
    ADT_FOREACH_CHILD(adt, child)
    {
        u32 len = 0;
        const u8 *p = adt_getprop(adt, child, "interrupts", &len);
        if (!p)
            continue;
        for (u32 off = 0; off + sizeof(u32) <= len; off += sizeof(u32)) {
            u32 irq = 0;
            memcpy(&irq, p + off, sizeof(irq));
            if (irq < 32U)
                dev->irq_en[0] |= BIT(irq);
            else if (irq < 64U)
                dev->irq_en[1] |= BIT(irq - 32U);
        }
    }
    return dev;
}

bool spmi_is_gen4(spmi_dev_t *dev)
{
    return dev && dev->gen4;
}

void spmi_shutdown(spmi_dev_t *dev)
{
    free(dev);
}

static int read_rx_word(spmi_dev_t *dev, u32 *val)
{
    for (size_t i = 0; i < 1000; i++) {
        if (!(read32(dev->base + dev->regs->status_offset) & dev->regs->status_rx_empty_mask)) {
            *val = read32(dev->base + dev->regs->reply_offset);
            return 0;
        }
        udelay(10);
    }
    printf("spmi: Timeout waiting for RX data\n");
    return -1;
}

static int raw_command(spmi_dev_t *dev, u8 addr, u8 opc, u16 extra, const u8 *data_in,
                       size_t len_in, u8 *data_out, size_t len_out)
{
    if (addr != (addr & MASK(4))) {
        printf("spmi: Invalid slave address %u\n", addr);
        return -SPMI_ERR_INVALID_PARAM;
    }
    if (len_out > 16) {
        printf("spmi: Invalid out size %lu\n", len_out);
        return -SPMI_ERR_INVALID_PARAM;
    }

    int ret = 0;
    u32 saved_ctl = read32(dev->base + dev->regs->ctl_offset);
    write32(dev->base + dev->regs->ctl_offset, saved_ctl & ~SPMI_CTL_IRQ_EN);
    sysop("dsb sy");

    // ensure FIFOs are in the correct state
    if (!(read32(dev->base + dev->regs->status_offset) & dev->regs->status_tx_empty_mask)) {
        printf("spmi: TX FIFO has unsent commands\n");
        ret = -SPMI_ERR_UNKNOWN;
        goto out;
    }

    while (!(read32(dev->base + dev->regs->status_offset) & dev->regs->status_rx_empty_mask))
        printf("spmi: Leftover RX data: 0x%x\n", read32(dev->base + dev->regs->reply_offset));

    // write command
    write32(dev->base + dev->regs->cmd_offset, FIELD_PREP(dev->regs->cmd_extra_mask, extra) |
                                                   dev->regs->cmd_active_mask |
                                                   FIELD_PREP(dev->regs->cmd_addr_mask, addr) |
                                                   FIELD_PREP(dev->regs->cmd_opcode_mask, opc));

    for (size_t i = 0; i < len_in;) {
        u32 data = 0;
        for (size_t j = 0; (j < 4) && (i < len_in);)
            data |= (u32)data_in[i++] << (j++ * 8);
        write32(dev->base + dev->regs->cmd_offset, data);
    }

    // read response
    u32 reply;
    if (read_rx_word(dev, &reply) < 0) {
        ret = -SPMI_ERR_UNKNOWN;
        goto out;
    }

    if (FIELD_GET(dev->regs->reply_opcode_mask, reply) != opc ||
        FIELD_GET(dev->regs->reply_addr_mask, reply) != addr) {
        printf("spmi: Unexpected SPMI response 0x%x, leftover RX data?\n", reply);
        ret = -SPMI_ERR_UNKNOWN;
        goto out;
    }

    for (size_t i = 0; i < len_out;) {
        u32 data;
        if (read_rx_word(dev, &data) < 0) {
            printf("spmi: Reply was shorter than expected\n");
            ret = -SPMI_ERR_UNKNOWN;
            goto out;
        }
        for (size_t j = 0; (j < 4) && (i < len_out);)
            data_out[i++] = data >> (j++ * 8);
    }

    if (FIELD_GET(dev->regs->reply_frame_parity_mask, reply) != MASK(len_out)) {
        ret = -SPMI_ERR_BUS_IO;
        goto out;
    }
    if (!len_out && !(reply & dev->regs->reply_ack_mask))
        ret = -SPMI_ERR_BUS_IO;

out:
    if (dev->regs->cmd_irq_sts_offset)
        write32(dev->base + dev->regs->cmd_irq_sts_offset, BIT(0));
    write32(dev->base + dev->regs->ctl_offset, saved_ctl);
    sysop("dsb sy");
    return ret;
}

int spmi_send_reset(spmi_dev_t *dev, u8 addr)
{
    return raw_command(dev, addr, SPMI_OPC_RESET, 0, NULL, 0, NULL, 0);
}

int spmi_send_sleep(spmi_dev_t *dev, u8 addr)
{
    return raw_command(dev, addr, SPMI_OPC_SLEEP, 0, NULL, 0, NULL, 0);
}

int spmi_send_shutdown(spmi_dev_t *dev, u8 addr)
{
    return raw_command(dev, addr, SPMI_OPC_SHUTDOWN, 0, NULL, 0, NULL, 0);
}

int spmi_send_wakeup(spmi_dev_t *dev, u8 addr)
{
    return raw_command(dev, addr, SPMI_OPC_WAKEUP, 0, NULL, 0, NULL, 0);
}

int spmi_reg0_write(spmi_dev_t *dev, u8 addr, u8 value)
{
    if (value != (value & MASK(7))) {
        printf("spmi: Invalid reg 0 value %u\n", value);
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_ZERO_WRITE | value, value << 8, NULL, 0, NULL, 0);
}

int spmi_read(spmi_dev_t *dev, u8 addr, u8 reg, u8 *value)
{
    if (reg != (reg & MASK(5))) {
        printf("spmi: Invalid reg %u for short read\n", reg);
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_READ | reg, reg, NULL, 0, value, 1);
}

int spmi_ext_read(spmi_dev_t *dev, u8 addr, u8 reg, u8 *bfr, size_t len)
{
    if (len < 1 || len > 16) {
        printf("spmi: Invalid size for extended read\n");
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_EXT_READ | (len - 1), reg, NULL, 0, bfr, len);
}

int spmi_ext_write(spmi_dev_t *dev, u8 addr, u8 reg, const u8 *bfr, size_t len)
{
    if (len < 1 || len > 16) {
        printf("spmi: Invalid size for extended write\n");
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_EXT_WRITE | (len - 1), reg, bfr, len, NULL, 0);
}

int spmi_ext_read_long(spmi_dev_t *dev, u8 addr, u16 reg, u8 *bfr, size_t len)
{
    if (len < 1 || len > 8) {
        printf("spmi: Invalid size for extended read long\n");
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_EXT_READL | (len - 1), reg, NULL, 0, bfr, len);
}

int spmi_ext_write_long(spmi_dev_t *dev, u8 addr, u16 reg, const u8 *bfr, size_t len)
{
    if (len < 1 || len > 8) {
        printf("spmi: Invalid size for extended write long\n");
        return -SPMI_ERR_INVALID_PARAM;
    }
    return raw_command(dev, addr, SPMI_OPC_EXT_WRITEL | (len - 1), reg, bfr, len, NULL, 0);
}

static void spmi_rearm_bus_wake(spmi_dev_t *dev)
{
    const struct spmi_regs *r = dev->regs;

    for (u32 i = 0; i < r->irq_sts_words; i++) {
        u64 off = r->irq_sts_offset + (u64)i * 4ULL;
        u32 sv = read32(dev->base + off);
        if (sv)
            write32(dev->base + off, sv);
    }
    if (r->cmd_irq_sts_offset)
        write32(dev->base + r->cmd_irq_sts_offset, 0xffffffffU);
    for (u32 i = 0; i < r->irq_en_words; i++) {
        if (r->irq_en_words > 1 || dev->irq_en[i])
            write32(dev->base + r->irq_en_offset + (u64)i * 4ULL, dev->irq_en[i]);
    }
    write32(dev->base + r->ctl_offset, SPMI_CTL_WAKE_ARM);
    sysop("dsb sy");
}

void spmi_rearm_wake(void)
{
    static const char *const paths[] = {
        "/arm-io/nub-spmi0",
        "/arm-io/nub-spmi1",
        "/arm-io/nub-spmi-a0",
    };

    if (!adt)
        return;

    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        if (adt_path_offset(adt, paths[i]) < 0)
            continue;
        spmi_dev_t *dev = spmi_init(paths[i]);
        if (!dev)
            continue;
        spmi_rearm_bus_wake(dev);
        spmi_shutdown(dev);
    }
}
