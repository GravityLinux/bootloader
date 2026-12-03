/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "gpio.h"
#include "adt.h"
#include "pmgr.h"
#include "utils.h"

#define APPLE_GPIO_DATA         BIT(0)
#define APPLE_GPIO_MODE_MASK    (7U << 1)
#define APPLE_GPIO_MODE_IN_OFF  (7U << 1)
#define APPLE_GPIO_PERIPH_MASK  (3U << 5)
#define APPLE_GPIO_INPUT_ENABLE BIT(9)
#define APPLE_GPIO_LOCK         BIT(21)

int gpio_sample_pin(u64 base, u64 size, u32 pin, u32 flags)
{
    if ((u64)pin >= size / 4)
        return -1;

    u64 reg = base + (u64)pin * 4;
    u32 orig = read32(reg);
    u32 cfg = (orig & ~(APPLE_GPIO_MODE_MASK | APPLE_GPIO_PERIPH_MASK)) | APPLE_GPIO_MODE_IN_OFF |
              APPLE_GPIO_INPUT_ENABLE;
    bool modified = false;

    if (cfg != orig && !(orig & APPLE_GPIO_LOCK)) {
        write32(reg, cfg);
        (void)read32(reg); /* MMIO write barrier before settle delay */
        udelay(10);
        modified = true;
    }

    int val = !!(read32(reg) & APPLE_GPIO_DATA);
    if (flags & 1)
        val ^= 1;

    if (modified) {
        write32(reg, orig);
        (void)read32(reg);
    }

    return val;
}

int gpio_adt_sample_fn(const struct adt_gpio_fn *fn)
{
    int adt_path[8] = {0};
    char pmgr_path[128];

    int node = adt_find_phandle_path(adt, "/arm-io", fn->phandle, adt_path, ARRAY_SIZE(adt_path),
                                     pmgr_path, sizeof(pmgr_path));
    if (node < 0)
        return -1;

    u32 npins = 0;
    if (adt_getprop_exact(adt, node, "#gpio-pins", &npins, sizeof(npins)) && fn->pin >= npins)
        return -1;

    u64 base = 0, size = 0;
    if (adt_get_reg(adt, adt_path, "reg", 0, &base, &size) < 0)
        return -1;

    if (adt_getprop(adt, node, "clock-gates", NULL) && pmgr_adt_power_enable(pmgr_path) < 0)
        return -1;

    return gpio_sample_pin(base, size, fn->pin, fn->flags);
}
