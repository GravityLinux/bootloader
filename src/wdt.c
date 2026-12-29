/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "wdt.h"
#include "adt.h"
#include "cpu_regs.h"
#include "types.h"
#include "utils.h"

/* Primary WDT block (reg[0]) contains three channels: WD0, WD1, WD2. */
#define WD0_CTL   0x0c
#define WD1_COUNT 0x10
#define WD1_ALARM 0x14
#define WD1_CTL   0x1c
#define WD2_CTL   0x2c

static u64 wdt_base = 0;
/* M4+ (wdt-version >= 2) secondary block (+0x8000): main ctl (reg[2]) and S2R reconfig ctl (reg[3]). */
static u64 wdt_2nd_ctl = 0;
static u64 wdt_2nd_reconfig_ctl = 0;

void wdt_disable(void)
{
    bool first = !wdt_base;

    if (first) {
        int path[8];
        int node = adt_path_offset_trace(adt, "/arm-io/wdt", path);

        if (node < 0) {
            printf("WDT node not found!\n");
            return;
        }

        if (adt_get_reg(adt, path, "reg", 0, &wdt_base, NULL)) {
            printf("Failed to get WDT reg property!\n");
            return;
        }

        printf("Primary WDT register @ 0x%lx\n", wdt_base);

        // disable secondary watchdog if wdt-version is 2 or 3
        u32 wdt_version;
        if (ADT_GETPROP(adt, node, "wdt-version", &wdt_version) >= 0 &&
            (wdt_version == 2 || wdt_version == 3)) {
            if (adt_get_reg(adt, path, "reg", 2, &wdt_2nd_ctl, NULL))
                printf("Failed to get WDT reg[2] property!\n");
            else
                printf("Secondary WDT register @ 0x%lx\n", wdt_2nd_ctl);
            (void)adt_get_reg(adt, path, "reg", 3, &wdt_2nd_reconfig_ctl, NULL);
        }
    }

    write32(wdt_base + WD0_CTL, 0);
    write32(wdt_base + WD1_CTL, 0);
    write32(wdt_base + WD2_CTL, 0);
    if (wdt_2nd_ctl)
        write32(wdt_2nd_ctl, 0);
    if (wdt_2nd_reconfig_ctl)
        write32(wdt_2nd_reconfig_ctl, 0);
    sysop("dsb sy");

    if (first)
        printf("WDT disabled\n");
}

void wdt_reboot(void)
{
    if (!wdt_base)
        return;

    write32(wdt_base + WD1_ALARM, 0x100000);
    write32(wdt_base + WD1_COUNT, 0);
    write32(wdt_base + WD1_CTL, 4);
}
