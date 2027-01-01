/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "gpio.h"
#include "adt.h"
#include "memory.h"
#include "pmgr.h"
#include "string.h"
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

#define GPIO_SAVE_MAX_PINS       256
#define GPIO_SAVE_MAX_SKIP_PINS  16
#define GPIO_SAVE_MAX_PERST_PINS 4
#define GPIO_CLAMP_OFF           0xc48ULL

static struct {
    uintptr_t base;
    uintptr_t ps_addr;
    u32 perst_pins[GPIO_SAVE_MAX_PERST_PINS];
    u32 perst_count;
    u32 num_pins;
    u32 skip_pins[GPIO_SAVE_MAX_SKIP_PINS];
    u32 skip_count;
    u32 pins[GPIO_SAVE_MAX_PINS];
    bool valid;
} gpio_saved __attribute__((aligned(64)));

static bool gpio_pin_skipped(u32 pin)
{
    for (u32 i = 0; i < gpio_saved.skip_count; i++) {
        if (gpio_saved.skip_pins[i] == pin)
            return true;
    }
    return false;
}

static bool gpio_pin_is_perst(u32 pin)
{
    for (u32 i = 0; i < gpio_saved.perst_count; i++) {
        if (gpio_saved.perst_pins[i] == pin)
            return true;
    }
    return false;
}

static void gpio_discover_pcie_perst(void)
{
    static const char *const apcie_paths[] = {
        "/arm-io/apcie",
        "/arm-io/apcie0",
    };

    gpio_saved.perst_count = 0;
    for (size_t i = 0; i < ARRAY_SIZE(apcie_paths); i++) {
        for (u32 port = 0; port < GPIO_SAVE_MAX_PERST_PINS; port++) {
            char bpath[64];
            snprintf(bpath, sizeof(bpath), "%s/pci-bridge%u", apcie_paths[i], port);
            int bnode = adt_path_offset(adt, bpath);
            if (bnode < 0)
                continue;
            struct adt_gpio_fn fn;
            if (adt_getprop_exact(adt, bnode, "function-perst", &fn, sizeof(fn)) &&
                gpio_saved.perst_count < GPIO_SAVE_MAX_PERST_PINS)
                gpio_saved.perst_pins[gpio_saved.perst_count++] = fn.pin;
        }
    }
}

void gpio_save(void)
{
    if (gpio_saved.valid || !adt)
        return;

    uintptr_t ps_addr = pmgr_get_device_addr(0, "GPIO");
    if (!ps_addr || !pmgr_ps_is_active(ps_addr))
        return;

    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/gpio0", path);
    if (node < 0)
        return;

    u64 base = 0;
    u32 npins = 0;
    if (adt_get_reg(adt, path, "reg", 0, &base, NULL) < 0 ||
        !adt_getprop_exact(adt, node, "#gpio-pins", &npins, sizeof(npins)))
        return;

    gpio_saved.base = base;
    gpio_saved.ps_addr = ps_addr;
    gpio_discover_pcie_perst();
    gpio_saved.num_pins = min(npins, (u32)GPIO_SAVE_MAX_PINS);
    gpio_saved.skip_count = 0;

    u32 skip_len = 0;
    const u32 *skip_prop = adt_getprop(adt, node, "no-restore-gpio-pins", &skip_len);
    if (skip_prop && skip_len >= sizeof(u32)) {
        u32 nskip = min(skip_len / (u32)sizeof(u32), (u32)GPIO_SAVE_MAX_SKIP_PINS);
        memcpy(gpio_saved.skip_pins, skip_prop, nskip * sizeof(u32));
        gpio_saved.skip_count = nskip;
    }

    for (u32 pin = 0; pin < gpio_saved.num_pins; pin++) {
        if (gpio_pin_skipped(pin))
            continue;
        gpio_saved.pins[pin] = read32(base + (u64)pin * 4ULL);
    }
    gpio_saved.valid = true;

    dc_civac_range(&gpio_saved, sizeof(gpio_saved));
    sysop("dsb sy");
}

void gpio_restore(void)
{
    if (!gpio_saved.valid)
        return;

    pmgr_ps_raise(gpio_saved.ps_addr);
    sysop("dsb sy");
    write32(gpio_saved.base + GPIO_CLAMP_OFF, 1U);
    sysop("dsb sy");

    for (u32 pin = 0; pin < gpio_saved.num_pins; pin++) {
        if (gpio_pin_skipped(pin))
            continue;
        u64 pa = gpio_saved.base + (u64)pin * 4ULL;
        u32 want = gpio_saved.pins[pin] & ~APPLE_GPIO_LOCK;
        if (gpio_pin_is_perst(pin))
            want &= ~APPLE_GPIO_DATA;
        if ((read32(pa) & ~APPLE_GPIO_LOCK) != want)
            write32(pa, want);
    }
    sysop("dsb sy");
}
