// SPDX-License-Identifier: GPL-2.0-or-later

#include "pmu.h"
#include "adt.h"
#include "spmi.h"
#include "string.h"
#include "utils.h"

#define PMU_BOOT_STAGE_OFFSET    1
#define PMU_PANIC_COUNTER_OFFSET 2

struct pmu_dev {
    spmi_dev_t *spmi;
    u8 usid;
    u16 leg_scrpad;
    u16 rtc_ctrl;
    u16 rtc_cnt;
    u16 rtc_alarm;
    u16 rtc_event;
    u16 rtc_sub;
};

static bool adt_get_u32(int node, const char *name, u32 *value)
{
    u32 len;
    const void *prop = adt_getprop(adt, node, name, &len);

    if (!prop || len < sizeof(*value))
        return false;

    memcpy(value, prop, sizeof(*value));
    return true;
}

static bool pmu_open_primary(struct pmu_dev *pmu, char *bus_path_out, size_t bus_path_len)
{
    memset(pmu, 0, sizeof(*pmu));
    if (!adt)
        return false;

    int bus = adt_path_offset(adt, "/arm-io");
    if (bus < 0)
        return false;

    ADT_FOREACH_CHILD(adt, bus)
    {
        if (!adt_is_compatible(adt, bus, "aapl,spmi") &&
            !adt_is_compatible(adt, bus, "spmi,gen3"))
            continue;

        int node = bus;
        ADT_FOREACH_CHILD(adt, node)
        {
            u32 primary, slave;
            if (!adt_get_u32(node, "is-primary", &primary) || primary != 1 ||
                !adt_get_u32(node, "reg", &slave))
                continue;

            char path[64];
            int len = snprintf(path, sizeof(path), "/arm-io/%s", adt_get_name(adt, bus));
            if (len < 0 || (size_t)len >= sizeof(path))
                return false;

            pmu->spmi = spmi_init(path);
            if (!pmu->spmi)
                return false;

            pmu->usid = slave & 0x0fU;
            u32 reg;
            if (adt_get_u32(node, "info-leg_scrpad", &reg))
                pmu->leg_scrpad = reg;
            if (adt_get_u32(node, "info-rtc_alarm_ctrl", &reg))
                pmu->rtc_ctrl = reg;
            if (adt_get_u32(node, "info-rtc", &reg))
                pmu->rtc_cnt = reg;
            if (adt_get_u32(node, "info-rtc_alarm_offset", &reg))
                pmu->rtc_alarm = reg;
            if (adt_get_u32(node, "info-rtc_alarm_event", &reg))
                pmu->rtc_event = reg;
            if (adt_get_u32(node, "info-rtc_irq_mask_offset", &reg))
                pmu->rtc_sub = reg;

            if (bus_path_out && bus_path_len)
                snprintf(bus_path_out, bus_path_len, "%s", path);
            return true;
        }
    }

    return false;
}

static void pmu_close(struct pmu_dev *pmu)
{
    if (pmu->spmi) {
        spmi_shutdown(pmu->spmi);
        pmu->spmi = NULL;
    }
}

int pmu_reset_panic_counter(void)
{
    struct pmu_dev pmu;
    char path[64];

    if (!pmu_open_primary(&pmu, path, sizeof(path)))
        return -1;

    int ret = -1;
    if (pmu.leg_scrpad) {
        u8 zero = 0;
        u16 counter = pmu.leg_scrpad + PMU_PANIC_COUNTER_OFFSET;
        ret = spmi_ext_write_long(pmu.spmi, pmu.usid, counter, &zero, sizeof(zero));
        if (!ret)
            printf("pmu: cleared panic counter at %s:%02x reg %04x\n", path, pmu.usid, counter);
    }

    pmu_close(&pmu);
    return ret;
}

static void pmu_write8(struct pmu_dev *pmu, u16 reg, u8 val)
{
    (void)spmi_ext_write_long(pmu->spmi, pmu->usid, reg, &val, sizeof(val));
}

static u8 pmu_read8(struct pmu_dev *pmu, u16 reg)
{
    u8 val = 0;
    (void)spmi_ext_read_long(pmu->spmi, pmu->usid, reg, &val, sizeof(val));
    return val;
}

static u32 pmu_read_rtc_secs(struct pmu_dev *pmu)
{
    /* 6-byte latched counter (2 sub-second bytes + 4-byte LE seconds). */
    u8 buf[6] = {0};
    u32 secs = 0;
    (void)spmi_ext_read_long(pmu->spmi, pmu->usid, pmu->rtc_cnt, buf, sizeof(buf));
    memcpy(&secs, buf + 2, sizeof(secs));
    return secs;
}

void pmu_set_boot_stage(u8 stage)
{
    struct pmu_dev pmu;
    if (!pmu_open_primary(&pmu, NULL, 0))
        return;

    if (pmu.leg_scrpad)
        pmu_write8(&pmu, pmu.leg_scrpad + PMU_BOOT_STAGE_OFFSET, stage);

    pmu_close(&pmu);
}

static void pmu_clear_rtc_alarm(struct pmu_dev *pmu)
{
    if (pmu->rtc_event == pmu->rtc_ctrl)
        pmu_write8(pmu, pmu->rtc_ctrl, 0x03U);
    else
        pmu_write8(pmu, pmu->rtc_event, 0xffU);
    pmu_write8(pmu, pmu->rtc_ctrl, 0x01U);
}

static void pmu_arm_rtc_delta(struct pmu_dev *pmu, u32 secs)
{
    u32 target = pmu_read_rtc_secs(pmu) + secs;

    if (pmu->rtc_event == pmu->rtc_ctrl)
        pmu_write8(pmu, pmu->rtc_ctrl, 0x02U);
    else
        pmu_write8(pmu, pmu->rtc_event, 0xffU);
    (void)spmi_ext_write_long(pmu->spmi, pmu->usid, pmu->rtc_alarm, (const u8 *)&target,
                              sizeof(target));
    if (pmu->rtc_sub)
        pmu_write8(pmu, pmu->rtc_sub, 0x00U);
    pmu_write8(pmu, pmu->rtc_ctrl, 0x41U);
}

void pmu_ensure_rtc_margin(u32 min_secs)
{
    struct pmu_dev pmu;
    if (!pmu_open_primary(&pmu, NULL, 0))
        return;

    if (pmu.rtc_ctrl && pmu.rtc_cnt && pmu.rtc_alarm && pmu.rtc_event) {
        u8 ctrl = pmu_read8(&pmu, pmu.rtc_ctrl);
        if (ctrl & 0x40U) {
            u32 now = pmu_read_rtc_secs(&pmu);
            u32 alarm = 0;
            (void)spmi_ext_read_long(pmu.spmi, pmu.usid, pmu.rtc_alarm, (u8 *)&alarm,
                                     sizeof(alarm));
            s32 rem = (s32)(alarm - now);
            if (rem < -5)
                pmu_clear_rtc_alarm(&pmu);
            else if (rem < (s32)min_secs)
                pmu_arm_rtc_delta(&pmu, min_secs);
        } else if (pmu.rtc_event == pmu.rtc_ctrl && (ctrl & 0x02U)) {
            pmu_clear_rtc_alarm(&pmu);
        }
    }

    pmu_close(&pmu);
}
