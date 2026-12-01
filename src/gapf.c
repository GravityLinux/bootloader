/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "gapf.h"
#include "adt.h"
#include "string.h"
#include "utils.h"

#define GAPF_PROTECTION_BASE   0x140
#define GAPF_PROTECTION_STRIDE 0x40
#define GAPF_CLOCK_PROTECTION  BIT(4)
#define GAPF_UNAVAILABLE       0xdeadbeefU

#define GAPF_MAX_BANKS 8

/*
 * Clear any leftover DART clock-protection slices before handing control to
 * Linux. On SoCs with GAPF/FPAG clock-protection blocks, firmware may leave
 * BIT(4) set on active DART slices, blocking OS PMGR power-state writes.
 */
int gapf_disable_all(void)
{
    int path[8];
    int arm_io = adt_path_offset_trace(adt, "/arm-io", path);
    if (arm_io < 0)
        return -1;

    size_t depth = 0;
    while (path[depth])
        depth++;
    if (depth + 1 >= ARRAY_SIZE(path))
        return -1;

    int cleared = 0;
    int node = arm_io;

    ADT_FOREACH_CHILD(adt, node)
    {
        const char *type = adt_getprop(adt, node, "device_type", NULL);
        if (!type || strcmp(type, "dart"))
            continue;

        u32 slices_len = 0;
        const u32 *slices = adt_getprop(adt, node, "clock-protection-slice-index", &slices_len);
        if (!slices || !slices_len || (slices_len % sizeof(*slices)))
            continue;

        u32 inst_len = 0;
        const char *instances = adt_getprop(adt, node, "instance", &inst_len);
        if (!instances || !inst_len || (inst_len % 16))
            continue;

        path[depth] = node;
        path[depth + 1] = 0;

        u64 fpag_base[GAPF_MAX_BANKS];
        u64 fpag_size[GAPF_MAX_BANKS];
        u32 fpag_count = 0;
        u32 trad_count = 0;

        for (u32 i = 0; i < inst_len / 16; i++) {
            const char *tag = instances + i * 16;
            if (!memcmp(tag, "TRAD", 4)) {
                trad_count++;
            } else if (!memcmp(tag, "FPAG", 4) && fpag_count < GAPF_MAX_BANKS) {
                if (adt_get_reg(adt, path, "reg", i, &fpag_base[fpag_count],
                                &fpag_size[fpag_count]) == 0)
                    fpag_count++;
            }
        }

        if (!trad_count || !fpag_count)
            continue;

        u32 count = min(slices_len / (u32)sizeof(*slices), fpag_count * trad_count);
        for (u32 i = 0; i < count; i++) {
            u32 slice = slices[i];
            if (!slice)
                continue;

            u32 fpag_idx = i / trad_count;
            u64 offset = GAPF_PROTECTION_BASE + (u64)(slice - 1) * GAPF_PROTECTION_STRIDE;
            if (offset + sizeof(u32) > fpag_size[fpag_idx])
                continue;

            u64 addr = fpag_base[fpag_idx] + offset;
            u32 val = read32(addr);
            if (val == GAPF_UNAVAILABLE || val == UINT32_MAX)
                continue;

            if (val & GAPF_CLOCK_PROTECTION) {
                write32(addr, val & ~GAPF_CLOCK_PROTECTION);
                printf("gapf: Cleared clock protection on /arm-io/%s slice %u\n",
                       adt_get_name(adt, node), slice);
                cleared++;
            }
        }
    }

    return cleared;
}
