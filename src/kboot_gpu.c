/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "kboot.h"
#include "adt.h"
#include "assert.h"
#include "firmware.h"
#include "malloc.h"
#include "math.h"
#include "pmgr.h"
#include "soc.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define bail(...)                                                                                  \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        return -1;                                                                                 \
    } while (0)

#define MAX_PSTATES  16
#define MAX_CLUSTERS 8
#define MAX_DIES     2

struct perf_state {
    u32 freq;
    u32 volt;
};

struct aux_perf_state {
    u64 volt;
    u64 freq;
};

struct aux_perf_states {
    u64 dies;
    u64 count;
    struct aux_perf_state states[];
};

int32_t rust_gpu_initdata_size(uint32_t compat_maj, uint32_t compat_min, size_t *data_a,
                               size_t *data_b, size_t *globals);

struct initdata_inputs {
    size_t perf_state_table_count;
    size_t perf_state_count;
    const struct perf_state *c_perf_states;
    uint32_t *max_pwr;
    float *core_leak;
    float *sram_leak;
    float *cs_leak;
    float *afr_leak;
    size_t n_perf_states_cs;
    const struct aux_perf_state *pstates_cs;
    size_t n_perf_states_afr;
    const struct aux_perf_state *pstates_afr;
    uint32_t compat_maj;
    uint32_t compat_min;
};

int32_t rust_fill_gpu_initdata(struct initdata_inputs *ins, void *data_a, void *data_b,
                               void *globals);

static int get_core_counts(u32 *count, u32 nclusters, u32 ncores)
{
    u64 base;
    pmgr_adt_power_enable("/arm-io/sgx");

    int adt_sgx_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/sgx", adt_sgx_path) < 0)
        bail("ADT: GPU: Failed to get sgx\n");

    if (adt_get_reg(adt, adt_sgx_path, "reg", 0, &base, NULL) < 0)
        bail("ADT: GPU: Failed to get sgx reg 0\n");

    u32 cores[3] = {0, 0, 0};

    switch (chip_id) {
        case T6002:
            cores[1] = read32(base + 0xd01514);
            /* fallthrough */
        case T8103:
        case T8112:
        case T6000:
        case T6001:
            cores[0] = read32(base + 0xd01500);
            break;
        case T6020:
        case T6021:
        case T6022:
            cores[0] = read32(base + 0xe01500);
            cores[1] = read32(base + 0xe01504);
            cores[2] = read32(base + 0xe01508);
            break;
    }

    for (u32 i = 0; i < nclusters; i++) {
        count[i] = __builtin_popcount(cores[0] & MASK(ncores));

        for (u32 j = 0; j < ARRAY_SIZE(cores); j++) {
            cores[j] >>= ncores;
            if (j < (ARRAY_SIZE(cores) - 1))
                cores[j] |= cores[j + 1] << (32 - ncores);
        }
    }

    return 0;
}

static void adjust_leakage(float *val, u32 clusters, u32 *cores, u32 max, float uncore_fraction)
{
    for (u32 i = 0; i < clusters; i++) {
        float uncore = val[i] * uncore_fraction;
        float core = val[i] - uncore;

        val[i] = uncore + (cores[i] / (float)max) * core;
    }
}

static void load_fuses(float *out, u32 count, u64 base, u32 start, u32 width, float scale,
                       float offset, bool flip)
{
    for (u32 i = 0; i < count; i++) {
        base += (start / 32) * 4;
        start &= 31;

        u32 low = read32(base);
        u32 high = read32(base + 4);
        u32 val = (((((u64)high) << 32) | low) >> start) & MASK(width);

        float fval = (float)val * scale + offset;

        if (flip)
            out[count - i - 1] = fval;
        else
            out[i] = fval;

        start += width;
    }
}

static u32 t8103_pwr_scale[] = {0, 63, 80, 108, 150, 198, 210};

static int calc_power_t8103(u32 count, u32 table_count, const struct perf_state *core,
                            const struct perf_state *sram, const struct aux_perf_states *cs,
                            u32 *max_pwr, float *core_leak, float *sram_leak, float *cs_leak,
                            float *afr_leak)
{
    UNUSED(sram);
    UNUSED(cs);
    UNUSED(core_leak);
    UNUSED(sram_leak);
    UNUSED(cs_leak);
    UNUSED(afr_leak);
    u32 *pwr_scale;
    u32 pwr_scale_count;
    u32 core_count;
    u32 max_cores;

    switch (chip_id) {
        case T8103:
            pwr_scale = t8103_pwr_scale;
            pwr_scale_count = ARRAY_SIZE(t8103_pwr_scale);
            max_cores = 8;
            break;
        default:
            bail("ADT: GPU: Unsupported chip\n");
    }

    if (get_core_counts(&core_count, 1, max_cores))
        return -1;

    if (table_count != 1)
        bail("ADT: GPU: expected 1 perf state table but got %d\n", table_count);

    if (count != pwr_scale_count)
        bail("ADT: GPU: expected %d perf states but got %d\n", pwr_scale_count, count);

    for (u32 i = 0; i < pwr_scale_count; i++)
        max_pwr[i] = (u32)core[i].volt * (u32)pwr_scale[i] * 100;

    core_leak[0] = 1000.0;
    sram_leak[0] = 45.0;

    adjust_leakage(core_leak, 1, &core_count, max_cores, 0.12);
    adjust_leakage(sram_leak, 1, &core_count, max_cores, 0.2);

    return 0;
}

static int calc_power_t600x(u32 count, u32 table_count, const struct perf_state *core,
                            const struct perf_state *sram, const struct aux_perf_states *cs,
                            u32 *max_pwr, float *core_leak, float *sram_leak, float *cs_leak,
                            float *afr_leak)
{
    float s_sram, k_sram, s_core, k_core, s_cs, k_cs;
    float dk_core, dk_sram = 0, dk_cs = 0;
    float imax = 1000;

    u32 ndies = 1;
    u32 nclusters = 0;
    u32 ncores = 0;
    u32 core_count[MAX_CLUSTERS];

    bool simple_exps = false;
    bool adjust_leakages = true;
    bool has_cs = false;

    switch (chip_id) {
        case T6002:
            ndies = 2;
            nclusters += 4;
            load_fuses(core_leak + 4, 4, 0x22922bc1b8, 25, 13, 2, 2, true);
            load_fuses(sram_leak + 4, 4, 0x22922bc1cc, 4, 9, 1, 1, true);
            // fallthrough
        case T6001:
            nclusters += 2;
        case T6000:
            nclusters += 2;
            load_fuses(core_leak + 0, min(4, nclusters), 0x2922bc1b8, 25, 13, 2, 2, false);
            load_fuses(sram_leak + 0, min(4, nclusters), 0x2922bc1cc, 4, 9, 1, 1, false);

            s_sram = 4.3547606;
            k_sram = 0.024927923;
            // macOS difference: macOS uses a misbehaved piecewise function here
            // Since it's obviously wrong, let's just use only the first component
            s_core = 1.48461742;
            k_core = 0.39013552;
            dk_core = 1.06975;
            dk_sram = 0.00625;

            ncores = 8;
            adjust_leakages = true;
            imax = 26.0;
            break;
        case T8112:
            nclusters = 1;
            load_fuses(core_leak, 1, 0x23d2c84dc, 30, 13, 2, 2, false);
            load_fuses(sram_leak, 1, 0x23d2c84b0, 15, 9, 1, 1, false);

            s_sram = 3.61619841;
            k_sram = 0.0529281;
            // macOS difference: macOS uses a misbehaved piecewise function here
            // Since it's obviously wrong, let's just use only the first component
            s_core = 1.21356187;
            k_core = 0.43328839;
            dk_core = 0.983196;
            dk_sram = 0.007828;

            simple_exps = true;
            ncores = 10;
            adjust_leakages = false; // pre-adjusted?
            imax = 24.0;
            break;
        case T6022:
            ndies = 2;
            nclusters += 4;
            load_fuses(core_leak + 4, min(4, nclusters), 0x229e2cc1f8, 4, 13, 2, 2, true);
            load_fuses(sram_leak + 4, min(4, nclusters), 0x229e2cc208, 19, 9, 1, 1, true);
            load_fuses(cs_leak + 1, 1, 0x229e2cc204, 8, 12, 1, 1, false);
            load_fuses(afr_leak + 1, 1, 0x229e2cc210, 0, 12, 1, 1, false);

            // For some reason, this one is different on T6022...
            dk_cs = 6.7;
            // fallthrough
        case T6021:
            if (!dk_cs)
                dk_cs = 4.492;

            nclusters += 4;
            s_sram = 5.808;
            k_sram = 0.00707;
            // macOS difference: macOS uses a misbehaved piecewise function here
            // Since it's obviously wrong, let's just use only the first component
            s_core = 1.24554153;
            k_core = 0.56203084;

            s_cs = 1.87;
            k_cs = 0.162;

            goto t602x;

        case T6020:
            nclusters = 2;
            s_sram = 5.02191218;
            k_sram = 0.0145621013;
            // macOS difference: macOS uses a misbehaved piecewise function here
            // Since it's obviously wrong, let's just use only the first component
            s_core = 1.21006932;
            k_core = 0.52776378;

            s_cs = 1.8;
            k_cs = 0.162;
            dk_cs = 1.889;

        t602x:
            dk_core = 1.00075;
            dk_sram = 0.00785;
            load_fuses(core_leak + 0, min(4, nclusters), 0x29e2cc1f8, 4, 13, 2, 2, false);
            load_fuses(sram_leak + 0, min(4, nclusters), 0x29e2cc208, 19, 9, 1, 1, false);
            load_fuses(cs_leak + 0, 1, 0x29e2cc204, 8, 12, 1, 1, false);
            load_fuses(afr_leak + 0, 1, 0x29e2cc210, 0, 12, 1, 1, false);

            simple_exps = true;
            ncores = 10;
            adjust_leakages = false; // pre-adjusted?
            imax = 33.0;
            has_cs = true;
            break;

        default:
            bail("ADT: GPU: Unsupported chip\n");
    }

    if (get_core_counts(core_count, nclusters, ncores))
        return -1;

    printf("FDT: GPU: Core counts: ");
    for (u32 i = 0; i < nclusters; i++) {
        printf("%d ", core_count[i]);
    }
    printf("\n");

    if (adjust_leakages) {
        adjust_leakage(core_leak, nclusters, core_count, ncores, 0.0825);
        adjust_leakage(sram_leak, nclusters, core_count, ncores, 0.2247);
    }

    if (table_count != nclusters)
        bail("ADT: GPU: expected %d perf state tables but got %d\n", nclusters, table_count);

    if (has_cs && (!cs || !cs_leak)) {
        bail("ADT: GPU: expected CS perf table, but not found\n");
    }

    max_pwr[0] = 0;

    for (u32 i = 1; i < count; i++) {
        u32 total_mw = 0;

        for (u32 j = 0; j < nclusters; j++) {
            // macOS difference: macOS truncates Hz to integer MHz before doing this math.
            // That's probably wrong, so let's not do that.

            float mw = 0;
            size_t idx = j * count + i;

            mw += sram[idx].volt / 1000.f * sram_leak[j] * k_sram *
                  expf(sram[idx].volt / 1000.f * s_sram);
            mw += core[idx].volt / 1000.f * core_leak[j] * k_core *
                  expf(core[idx].volt / 1000.f * s_core);

            float sbase = sram[idx].volt / 750.f;
            float sram_v_p;
            if (simple_exps)
                sram_v_p = sbase * sbase; // v ^ 2
            else
                sram_v_p = sbase * sbase * sbase; // v ^ 3
            mw += dk_sram * core_count[j] * (sram[idx].freq / 1000000.f) * sram_v_p;

            float cbase = core[idx].volt / 750.f;
            float core_v_p;
            if (simple_exps || core[idx].volt < 750)
                core_v_p = cbase * cbase; // v ^ 2
            else
                core_v_p = cbase * cbase * cbase; // v ^ 3
            mw += dk_core * core_count[j] * (core[idx].freq / 1000000.f) * core_v_p;

            if (mw > imax * core[idx].volt)
                mw = imax * core[idx].volt;

            total_mw += mw;
        }

        // CS gets added after the imax limit

        if (has_cs) {
            for (u32 j = 0; j < ndies; j++) {
                float mw = 0;

                int csi = j * cs->count + min(i, cs->count - 1);
                u32 cs_mv = cs->states[csi].volt / 1000;
                u32 cs_hz = cs->states[csi].freq;

                mw += cs_mv / 1000.f * cs_leak[j] * k_cs * expf(cs_mv / 1000.f * s_cs);
                float csbase = cs_mv / 750.f;
                float cs_v_p = powf(csbase, 1.8);
                mw += dk_cs * (cs_hz / 1000000.f) * cs_v_p;

                total_mw += mw;
            }
        }

        max_pwr[i] = total_mw * 1000;
    }

    return 0;
}

static int dt_set_resvmem(void *dt, const char *path, u64 base, u64 size)
{
    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: GPU: failed to find %s node\n", path);

    fdt64_t reg[2];

    fdt64_st(&reg[0], base);
    fdt64_st(&reg[1], size);

    if (fdt_setprop_string(dt, node, "status", "okay"))
        bail("FDT: GPU: failed to un-disable memory region");

    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)))
        bail("FDT: GPU: failed to set reg prop for %s\n", path);

    return 0;
}

static int dt_set_region(void *dt, int sgx, const char *name, const char *path)
{
    u64 base, size;
    char prop[64];

    snprintf(prop, sizeof(prop), "%s-base", name);
    if (ADT_GETPROP(adt, sgx, prop, &base) < 0 || !base)
        bail("ADT: GPU: failed to find %s property\n", prop);

    snprintf(prop, sizeof(prop), "%s-size", name);
    if (ADT_GETPROP(adt, sgx, prop, &size) < 0 || !base)
        bail("ADT: GPU: failed to find %s property\n", prop);

    return dt_set_resvmem(dt, path, base, size);
}

int fdt_set_float_array(void *dt, int node, const char *name, float *val, int count)
{
    fdt32_t data[MAX_CLUSTERS];

    if (count > MAX_CLUSTERS)
        bail("FDT: GPU: fdt_set_float_array() with too many values\n");

    memcpy(data, val, sizeof(float) * count);
    for (int i = 0; i < count; i++) {
        data[i] = cpu_to_fdt32(data[i]);
    }

    if (fdt_setprop_inplace(dt, node, name, data, sizeof(u32) * count))
        bail("FDT: GPU: Failed to set %s\n", name);

    return 0;
}

static int fdt_set_aux_opp(void *dt, int gpu, const char *prop, const struct aux_perf_states *ps,
                           u32 dies)
{
    int len;
    const fdt32_t *opps_ph = fdt_getprop(dt, gpu, prop, &len);
    if (!opps_ph || len != 4)
        bail("FDT: GPU: %s not found\n", prop);

    int opps = fdt_node_offset_by_phandle(dt, fdt32_ld(opps_ph));
    if (opps < 0)
        bail("FDT: GPU: node for phandle %u not found\n", fdt32_ld(opps_ph));

    u32 count = ps->count;

    u32 i = 0;
    int opp;
    fdt_for_each_subnode(opp, dt, opps)
    {
        fdt32_t volts[MAX_DIES];

        for (u32 j = 0; j < dies; j++) {
            volts[j] = cpu_to_fdt32(ps->states[i + j * ps->count].volt);
        }

        if (i >= count)
            bail("FDT: GPU: Expected %d operating points, but found more\n", count);

        if (fdt_setprop_inplace(dt, opp, "opp-microvolt", &volts, sizeof(u32) * dies))
            bail("FDT: GPU: Failed to set opp-microvolt for aux PS %d\n", i);

        if (fdt_setprop_inplace_u64(dt, opp, "opp-hz", ps->states[i].freq))
            bail("FDT: GPU: Failed to set opp-hz for PS %d\n", i);

        i++;
    }

    return 0;
}

static const struct fw_version_info *gpu_fw_compat(const struct fw_version_info *fw)
{
    switch (fw->version) {
        case V12_3_1:
            return &fw_versions[V12_3];
        case V13_5B4:
        case V13_6_1:
            return &fw_versions[V13_5];
        default:
            return fw;
    }
}

static int opp_table_check(const void *dt, int gpu, const char *prop, u32 count, u32 *phandle_out,
                           bool *existing_out)
{
    int len;
    const fdt32_t *ph = fdt_getprop(dt, gpu, prop, &len);
    if (!ph || len != sizeof(*ph))
        return -FDT_ERR_BADVALUE;

    u32 phandle = fdt32_to_cpu(*ph);
    int table = fdt_node_offset_by_phandle(dt, phandle);
    if (table < 0)
        return table;

    u32 found = 0;
    int child;
    fdt_for_each_subnode(child, dt, table)
        found++;
    if (found != 0 && found != count)
        return -FDT_ERR_BADVALUE;

    *phandle_out = phandle;
    *existing_out = (found == count);
    return 0;
}

static int nth_subnode(const void *dt, int parent, u32 index)
{
    u32 i = 0;
    int child;
    fdt_for_each_subnode(child, dt, parent)
    {
        if (i == index)
            return child;
        i++;
    }
    return -FDT_ERR_NOTFOUND;
}

/*
 * Starting with macOS 27.x, GPU firmware splits a trailing __DATA_SHARED_RO
 * segment (used for the RTKit crashlog) off __DATA, while /arm-io/sgx's
 * gfx*-data-size still only covers __DATA. Extend the reserved region across
 * any contiguous trailing segments listed in the ASC's segment-ranges.
 */
static void extend_gfx_data_region(const char *dt_name, const char *asc_path, const char *nub_path,
                                   u64 base, u64 *size)
{
    const char *paths[2] = {asc_path, nub_path};

    for (size_t k = 0; k < ARRAY_SIZE(paths) && paths[k]; k++) {
        int asc = adt_path_offset(adt, paths[k]);
        if (asc < 0)
            continue;

        u32 slen = 0;
        const struct adt_segment_ranges *segs = adt_getprop(adt, asc, "segment-ranges", &slen);
        if (!segs || slen < sizeof(*segs) || (slen % sizeof(*segs)))
            continue;

        u32 nsegs = slen / sizeof(*segs);
        bool extended = true;
        while (extended) {
            extended = false;
            u64 end = base + *size;
            for (u32 s = 0; s < nsegs; s++) {
                u64 sz = ALIGN_UP(segs[s].size, SZ_16K);
                if (segs[s].size && segs[s].phys >= base && segs[s].phys <= end &&
                    segs[s].phys + sz > end) {
                    u64 new_size = (segs[s].phys + sz) - base;
                    printf("FDT: GPU: extending %s %#lx -> %#lx from %s seg %u\n", dt_name, *size,
                           new_size, paths[k], s);
                    *size = new_size;
                    extended = true;
                }
            }
        }
        break;
    }
}

static int populate_gpu_memory(void *dt, int gpu, int sgx)
{
    static const struct {
        const char *adt_name;
        const char *dt_name;
        const char *asc_path;
        const char *nub_path;
    } region_specs[] = {
        {"gpu-region", "ttbs", NULL, NULL},
        {"gfx-shared-region", "pagetables", NULL, NULL},
        {"gfx-shared-l2-region", "l2", NULL, NULL},
        {"gfx-handoff", "handoff", NULL, NULL},
        {"gfx-data", "firmware", "/arm-io/gfx-asc", "/arm-io/gfx-asc/iop-gfx-nub"},
        {"gfx1-data", "firmware-secondary", "/arm-io/gfx1-asc", "/arm-io/gfx1-asc/iop-gfx1-nub"},
    };

    size_t region_count = 5;
    if (fdt_stringlist_search(dt, gpu, "memory-region-names", "firmware-secondary") >= 0)
        region_count = 6;

    int name_count = fdt_stringlist_count(dt, gpu, "memory-region-names");
    if (name_count < 0 || (size_t)name_count != region_count)
        bail("FDT: GPU: unexpected memory-region-names count %d (expected %zu)\n", name_count,
             region_count);

    int len;
    const fdt32_t *handles = fdt_getprop(dt, gpu, "memory-region", &len);
    if (!handles || (size_t)len != region_count * sizeof(*handles))
        bail("FDT: GPU: invalid memory-region phandle list\n");

    int reserved = fdt_path_offset(dt, "/reserved-memory");
    if (reserved < 0 || fdt_address_cells(dt, reserved) != 2 || fdt_size_cells(dt, reserved) != 2)
        bail("FDT: GPU: invalid /reserved-memory node\n");

    u64 bases[ARRAY_SIZE(region_specs)];
    u64 sizes[ARRAY_SIZE(region_specs)];
    u32 phandles[ARRAY_SIZE(region_specs)];

    for (size_t i = 0; i < region_count; i++) {
        char prop[64];
        snprintf(prop, sizeof(prop), "%s-base", region_specs[i].adt_name);
        if (ADT_GETPROP(adt, sgx, prop, &bases[i]) < 0)
            bail("ADT: GPU: missing %s\n", prop);
        snprintf(prop, sizeof(prop), "%s-size", region_specs[i].adt_name);
        if (ADT_GETPROP(adt, sgx, prop, &sizes[i]) < 0)
            bail("ADT: GPU: missing %s\n", prop);

        if (region_specs[i].asc_path)
            extend_gfx_data_region(region_specs[i].dt_name, region_specs[i].asc_path,
                                   region_specs[i].nub_path, bases[i], &sizes[i]);

        u64 base = bases[i], size = sizes[i];
        if (!base || !size || ((base | size) & 0x3fff) || base >= (1ULL << 42) ||
            size > (1ULL << 42) - base)
            bail("ADT: GPU: invalid region %s (%#lx+%#lx)\n", region_specs[i].adt_name, base, size);

        int idx = fdt_stringlist_search(dt, gpu, "memory-region-names", region_specs[i].dt_name);
        if (idx < 0 || (size_t)idx >= region_count)
            bail("FDT: GPU: missing memory-region-names entry '%s'\n", region_specs[i].dt_name);

        phandles[i] = fdt32_to_cpu(handles[idx]);
        for (size_t j = 0; j < i; j++) {
            if (phandles[i] == phandles[j] ||
                (base < bases[j] + sizes[j] && bases[j] < base + size))
                bail("FDT: GPU: duplicate or overlapping reserved region '%s'\n",
                     region_specs[i].dt_name);
        }

        int node = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (node < 0 || fdt_parent_offset(dt, node) != reserved)
            bail("FDT: GPU: invalid reserved-memory target for '%s'\n", region_specs[i].dt_name);

        const void *nomap = fdt_getprop(dt, node, "no-map", &len);
        if (nomap && len != 0)
            bail("FDT: GPU: malformed no-map on '%s'\n", region_specs[i].dt_name);
    }

    for (size_t i = 0; i < region_count; i++) {
        int node = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (node < 0)
            return -1;

        fdt64_t reg[2] = {cpu_to_fdt64(bases[i]), cpu_to_fdt64(sizes[i])};
        if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)))
            bail("FDT: GPU: failed to set reg for '%s'\n", region_specs[i].dt_name);
        if (!fdt_getprop(dt, node, "no-map", NULL) && fdt_setprop_empty(dt, node, "no-map"))
            bail("FDT: GPU: failed to set no-map for '%s'\n", region_specs[i].dt_name);
        if (fdt_setprop_string(dt, node, "status", "okay"))
            bail("FDT: GPU: failed to enable '%s'\n", region_specs[i].dt_name);
    }

    return 0;
}

static int populate_gpu_opps(void *dt, int gpu, int sgx, u32 *clusters_out, u32 *states_out)
{
    u32 raw_states = 0, clusters = 0;
    if (ADT_GETPROP(adt, sgx, "perf-state-count", &raw_states) < 0 || raw_states < 2 ||
        raw_states > MAX_PSTATES ||
        ADT_GETPROP(adt, sgx, "perf-state-table-count", &clusters) < 0 || clusters < 1 ||
        clusters > MAX_CLUSTERS)
        bail("ADT: GPU: invalid perf state geometry\n");

    u32 core_len = 0, sram_len = 0;
    const struct perf_state *core = adt_getprop(adt, sgx, "perf-states", &core_len);
    const struct perf_state *sram = adt_getprop(adt, sgx, "perf-states-sram", &sram_len);
    size_t expected_len = (size_t)raw_states * clusters * sizeof(*core);
    if (!core || !sram || core_len != expected_len || sram_len != expected_len)
        bail("ADT: GPU: incomplete perf-states tables\n");

    u32 firsts[MAX_PSTATES], high[MAX_PSTATES], low[MAX_PSTATES];
    u32 groups = 0;
    for (u32 first = 0; first < raw_states;) {
        u32 end = first + 1, hi = first, lo = first;
        while (end < raw_states && core[end].volt == core[first].volt)
            end++;
        for (u32 i = first; i < end; i++) {
            if (core[i].freq != sram[i].freq || sram[i].volt != sram[first].volt)
                bail("ADT: GPU: inconsistent core/SRAM perf row %u\n", i);
            if (core[i].freq > core[hi].freq)
                hi = i;
            if (core[i].freq < core[lo].freq)
                lo = i;
        }
        if ((!groups && (core[hi].freq || core[lo].freq)) ||
            (groups && (core[hi].freq / 1000000 <= core[high[groups - 1]].freq / 1000000 ||
                        core[lo].freq / 1000000 < core[low[groups - 1]].freq / 1000000)))
            bail("ADT: GPU: non-monotonic perf ladder at group %u\n", groups);
        firsts[groups] = first;
        high[groups] = hi;
        low[groups] = lo;
        groups++;
        first = end;
    }
    if (groups < 2)
        bail("ADT: GPU: too few voltage groups (%u)\n", groups);

    for (u32 i = 0; i < groups; i++) {
        for (u32 c = 0; c < clusters; c++) {
            u32 row = firsts[i] + c * raw_states;
            if (core[row].volt > UINT32_MAX / 1000 || sram[row].volt > UINT32_MAX / 1000)
                bail("ADT: GPU: voltage overflow at group %u cluster %u\n", i, c);
        }
    }

    u32 core_opp_ph = 0;
    bool core_opp_existing = false;
    if (opp_table_check(dt, gpu, "operating-points-v2", groups, &core_opp_ph, &core_opp_existing))
        bail("FDT: GPU: invalid operating-points-v2 table (expected 0 or %u entries)\n", groups);

    u32 cs_len = 0;
    const struct aux_perf_states *cs = adt_getprop(adt, sgx, "cs-perf-states", &cs_len);
    bool populate_cs = cs && fdt_getprop(dt, gpu, "apple,cs-opp", NULL);
    u32 cs_opp_ph = 0, cs_min_uv = 0;
    bool cs_opp_existing = false;
    if (populate_cs) {
        if (cs_len < 24 || cs->dies != 1 || !cs->count || cs->count > MAX_PSTATES ||
            cs_len != 24 + cs->count * sizeof(struct aux_perf_state))
            bail("ADT: GPU: invalid cs-perf-states table\n");
        u64 minimum;
        memcpy(&minimum, &cs->states[cs->count], sizeof(minimum));
        if (minimum > UINT32_MAX)
            bail("ADT: GPU: invalid cs-perf-states min SRAM voltage\n");
        cs_min_uv = (u32)minimum;
        for (u32 i = 0; i < cs->count; i++) {
            if (cs->states[i].volt > UINT32_MAX)
                bail("ADT: GPU: CS OPP voltage overflow at %u\n", i);
        }
        if (opp_table_check(dt, gpu, "apple,cs-opp", cs->count, &cs_opp_ph, &cs_opp_existing))
            bail("FDT: GPU: invalid apple,cs-opp table (expected 0 or %lu entries)\n", cs->count);
    }

    /* Write per-SKU scalars on gpu before inserting OPP subnodes. */
    u32 mcc_mask = 0;
    if (ADT_GETPROP(adt, sgx, "active-mcc-bit-vector", &mcc_mask) >= 0 && mcc_mask &&
        fdt_setprop_u32(dt, gpu, "apple,active-mcc-mask", mcc_mask))
        bail("FDT: GPU: failed to set apple,active-mcc-mask\n");
    if (populate_cs && fdt_setprop_u32(dt, gpu, "apple,csafr-min-sram-microvolt", cs_min_uv))
        bail("FDT: GPU: failed to set apple,csafr-min-sram-microvolt\n");

    for (u32 step = 0; step < groups; step++) {
        u32 i = core_opp_existing ? step : (groups - 1 - step);
        int table = fdt_node_offset_by_phandle(dt, core_opp_ph);
        if (table < 0)
            return -1;

        int child;
        if (core_opp_existing) {
            child = nth_subnode(dt, table, i);
        } else {
            char name[8];
            snprintf(name, sizeof(name), "opp%02u", i);
            child = fdt_add_subnode(dt, table, name);
        }
        if (child < 0)
            bail("FDT: GPU: failed to locate/create core OPP %u\n", i);

        fdt32_t core_uv[MAX_CLUSTERS], sram_uv[MAX_CLUSTERS];
        for (u32 c = 0; c < clusters; c++) {
            u32 row = firsts[i] + c * raw_states;
            core_uv[c] = cpu_to_fdt32(core[row].volt * 1000);
            sram_uv[c] = cpu_to_fdt32(sram[row].volt * 1000);
        }
        fdt32_t idx[2] = {cpu_to_fdt32(high[i]), cpu_to_fdt32(low[i])};

        if (fdt_setprop_u64(dt, child, "opp-hz", core[high[i]].freq) ||
            fdt_setprop_u64(dt, child, "apple,alternate-opp-hz", core[low[i]].freq) ||
            fdt_setprop(dt, child, "opp-microvolt", core_uv, clusters * sizeof(*core_uv)) ||
            fdt_setprop(dt, child, "apple,sram-microvolt", sram_uv, clusters * sizeof(*sram_uv)) ||
            fdt_setprop(dt, child, "apple,perf-index", idx, sizeof(idx)))
            bail("FDT: GPU: failed to populate core OPP %u\n", i);
    }

    if (populate_cs) {
        for (u32 step = 0; step < cs->count; step++) {
            u32 i = cs_opp_existing ? step : (cs->count - 1 - step);
            int table = fdt_node_offset_by_phandle(dt, cs_opp_ph);
            if (table < 0)
                return -1;

            int child;
            if (cs_opp_existing) {
                child = nth_subnode(dt, table, i);
            } else {
                char name[8];
                snprintf(name, sizeof(name), "opp%02u", i);
                child = fdt_add_subnode(dt, table, name);
            }
            if (child < 0)
                bail("FDT: GPU: failed to locate/create CS OPP %u\n", i);

            if (fdt_setprop_u64(dt, child, "opp-hz", cs->states[i].freq) ||
                fdt_setprop_u32(dt, child, "opp-microvolt", (u32)cs->states[i].volt))
                bail("FDT: GPU: failed to populate CS OPP %u\n", i);
        }
    }

    *clusters_out = clusters;
    *states_out = groups;
    return 0;
}

/* Generic GPU DT handoff for modern Apple Silicon GPUs (G16+ / resident
 * firmware carveout model). Forwards only boot-time and per-unit fused ADT
 * state: firmware carveout reservations, fused core/CS OPP tables, optional
 * per-SKU MCC mask, and runtime firmware version metadata. Static SoC
 * constants live in Linux. */
static int dt_set_gpu_generic(void *dt)
{
    int gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0)
        return 0;

    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    if (sgx < 0)
        bail("ADT: GPU: missing /arm-io/sgx node\n");

    if (!adt_getprop(adt, sgx, "gfx-data-base", NULL)) {
        printf("ADT: GPU: unsupported chip T%x\n", chip_id);
        return 0;
    }

    if (populate_gpu_memory(dt, gpu, sgx))
        return -1;

    gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0)
        bail("FDT: GPU: lost gpu node after memory reservations\n");

    u32 clusters = 0, groups = 0;
    if (populate_gpu_opps(dt, gpu, sgx, &clusters, &groups))
        return -1;

    gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0)
        bail("FDT: GPU: lost gpu node after OPP population\n");

    const struct fw_version_info *compat = gpu_fw_compat(&os_firmware);
    if (firmware_set_fdt(dt, gpu, "apple,firmware-version", &os_firmware) ||
        firmware_set_fdt(dt, gpu, "apple,firmware-compat", compat))
        return -1;
    if (os_firmware.iboot && fdt_setprop_string(dt, gpu, "apple,firmware-build", os_firmware.iboot))
        return -1;
    if (fdt_setprop_string(dt, gpu, "status", "okay"))
        bail("FDT: GPU: failed to enable gpu node\n");

    printf("FDT: GPU: T%x DT ready (%u clusters, %u OPP groups)\n", chip_id, clusters, groups);
    return 0;
}

int dt_set_gpu(void *dt)
{
    bool has_cs_afr = false;
    int (*calc_power)(u32 count, u32 table_count, const struct perf_state *core,
                      const struct perf_state *sram, const struct aux_perf_states *cs, u32 *max_pwr,
                      float *core_leak, float *sram_leak, float *cs_leak, float *afr_leak);

    u32 dies = 1;

    switch (chip_id) {
        case T8103:
            calc_power = calc_power_t8103;
            break;
        case T6022:
            dies = 2;
            // fallthrough
        case T6021:
        case T6020:
            has_cs_afr = true;
            calc_power = calc_power_t600x;
            break;
        case T6002:
            dies = 2;
            // fallthrough
        case T6001:
        case T6000:
        case T8112:
            calc_power = calc_power_t600x;
            break;
        default:
            return dt_set_gpu_generic(dt);
    }

    printf("FDT: GPU: Initializing GPU info\n");

    int gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0) {
        printf("FDT: GPU: gpu alias not found in device tree\n");
        return 0;
    }

    /* check for old-style downstream compatibles */
    bool downstream_dtb = false;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t8103") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t8112") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6000") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6001") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6002") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6020") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6021") == 0;
    downstream_dtb |= fdt_node_check_compatible(dt, gpu, "apple,agx-t6022") == 0;

    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    if (sgx < 0)
        bail("ADT: GPU: /arm-io/sgx node not found\n");

    u32 perf_state_count;
    if (ADT_GETPROP(adt, sgx, "perf-state-count", &perf_state_count) < 0 || !perf_state_count)
        bail("ADT: GPU: missing perf-state-count\n");

    u32 perf_state_table_count;
    if (ADT_GETPROP(adt, sgx, "perf-state-table-count", &perf_state_table_count) < 0 ||
        !perf_state_table_count)
        bail("ADT: GPU: missing perf-state-table-count\n");

    if (perf_state_count > MAX_PSTATES)
        bail("ADT: GPU: perf-state-count too large\n");

    if (perf_state_table_count > MAX_CLUSTERS)
        bail("ADT: GPU: perf-state-table-count too large\n");

    u32 perf_states_len;
    const struct perf_state *perf_states, *perf_states_sram;
    const struct aux_perf_states *perf_states_afr, *perf_states_cs;

    perf_states = adt_getprop(adt, sgx, "perf-states", &perf_states_len);
    if (!perf_states ||
        perf_states_len != sizeof(*perf_states) * perf_state_count * perf_state_table_count)
        bail("ADT: GPU: invalid perf-states length\n");

    perf_states_sram = adt_getprop(adt, sgx, "perf-states-sram", &perf_states_len);
    if (perf_states_sram &&
        perf_states_len != sizeof(*perf_states) * perf_state_count * perf_state_table_count)
        bail("ADT: GPU: invalid perf-states-sram length\n");

    perf_states_afr = adt_getprop(adt, sgx, "afr-perf-states", NULL);
    perf_states_cs = adt_getprop(adt, sgx, "cs-perf-states", NULL);

    if (has_cs_afr && !perf_states_cs)
        bail("ADT: GPU: cs-perf-states not found\n");

    if (has_cs_afr && !perf_states_afr)
        bail("ADT: GPU: afr-perf-states not found\n");

    u32 max_pwr[MAX_PSTATES];
    float core_leak[MAX_CLUSTERS];
    float sram_leak[MAX_CLUSTERS];
    float cs_leak[MAX_DIES];
    float afr_leak[MAX_DIES];

    if (calc_power(perf_state_count, perf_state_table_count, perf_states, perf_states_sram,
                   perf_states_cs, max_pwr, core_leak, sram_leak, cs_leak, afr_leak))
        return -1;

    printf("FDT: GPU: Max power table: ");
    for (u32 i = 0; i < perf_state_count; i++) {
        printf("%d ", max_pwr[i]);
    }
    printf("\nFDT: GPU: Core leakage table: ");
    for (u32 i = 0; i < perf_state_table_count; i++) {
        printf("%d.%03d ", (int)core_leak[i], ((int)(core_leak[i] * 1000) % 1000));
    }
    printf("\nFDT: GPU: SRAM leakage table: ");
    for (u32 i = 0; i < perf_state_table_count; i++) {
        printf("%d.%03d ", (int)sram_leak[i], ((int)(sram_leak[i] * 1000) % 1000));
    }
    printf("\n");

    if (has_cs_afr) {
        printf("FDT: GPU: CS leakage table: ");
        for (u32 i = 0; i < dies; i++) {
            printf("%d.%03d ", (int)cs_leak[i], ((int)(cs_leak[i] * 1000) % 1000));
        }
        printf("\n");

        printf("FDT: GPU: AFR leakage table: ");
        for (u32 i = 0; i < dies; i++) {
            printf("%d.%03d ", (int)afr_leak[i], ((int)(afr_leak[i] * 1000) % 1000));
        }
        printf("\n");
    }

    if (downstream_dtb) {
        if (fdt_set_float_array(dt, gpu, "apple,core-leak-coef", core_leak, perf_state_table_count))
            return -1;

        if (fdt_set_float_array(dt, gpu, "apple,sram-leak-coef", sram_leak, perf_state_table_count))
            return -1;

        int len;
        const fdt32_t *opps_ph = fdt_getprop(dt, gpu, "operating-points-v2", &len);
        if (!opps_ph || len != 4)
            bail("FDT: GPU: operating-points-v2 not found\n");

        int opps = fdt_node_offset_by_phandle(dt, fdt32_ld(opps_ph));
        if (opps < 0)
            bail("FDT: GPU: node for phandle %u not found\n", fdt32_ld(opps_ph));

        u32 i = 0;
        int opp;
        fdt_for_each_subnode(opp, dt, opps)
        {
            fdt32_t volts[MAX_CLUSTERS];

            for (u32 j = 0; j < perf_state_table_count; j++) {
                volts[j] = cpu_to_fdt32(perf_states[i + j * perf_state_count].volt * 1000);
            }

            if (i >= perf_state_count)
                bail("FDT: GPU: Expected %d operating points, but found more\n", perf_state_count);

            if (fdt_setprop_inplace(dt, opp, "opp-microvolt", &volts,
                                    sizeof(u32) * perf_state_table_count))
                bail("FDT: GPU: Failed to set opp-microvolt for PS %d\n", i);

            if (fdt_setprop_inplace_u64(dt, opp, "opp-hz", perf_states[i].freq))
                bail("FDT: GPU: Failed to set opp-hz for PS %d\n", i);

            if (fdt_setprop_inplace_u32(dt, opp, "opp-microwatt", max_pwr[i]))
                bail("FDT: GPU: Failed to set opp-microwatt for PS %d\n", i);

            i++;
        }

        if (i != perf_state_count)
            bail("FDT: GPU: Expected %d operating points, but found %d\n", perf_state_count, i);

        if (has_cs_afr) {
            int ret = fdt_set_aux_opp(dt, gpu, "apple,cs-opp", perf_states_cs, dies);
            if (ret)
                return ret;

            if (fdt_set_float_array(dt, gpu, "apple,cs-leak-coef", cs_leak, dies))
                return -1;
        }

        if (has_cs_afr) {
            int ret = fdt_set_aux_opp(dt, gpu, "apple,afr-opp", perf_states_afr, dies);
            if (ret)
                return ret;
            if (fdt_set_float_array(dt, gpu, "apple,afr-leak-coef", afr_leak, dies))
                return -1;
        }
    }

    if (dt_set_region(dt, sgx, "gfx-handoff", "/reserved-memory/uat-handoff"))
        return -1;
    if (dt_set_region(dt, sgx, "gfx-shared-region", "/reserved-memory/uat-pagetables"))
        return -1;
    if (dt_set_region(dt, sgx, "gpu-region", "/reserved-memory/uat-ttbs"))
        return -1;

    // refresh gpu dt node offset after modifying the dt in dt_set_region()
    gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0) {
        printf("FDT: GPU: gpu alias not found in device tree\n");
        return 0;
    }

    const struct fw_version_info *compat = gpu_fw_compat(&os_firmware);

    if (downstream_dtb) {
        if (firmware_set_fdt(dt, gpu, "apple,firmware-version", &os_firmware))
            return -1;
        if (firmware_set_fdt(dt, gpu, "apple,firmware-compat", compat))
            return -1;
    }
    // Ignoring errors for old dts compat
    firmware_set_fdt(dt, gpu, "apple,firmware-abi", compat);

    size_t data_a_size, data_b_size, globals_size;
    if (rust_gpu_initdata_size(compat->num[0], compat->num[1], &data_a_size, &data_b_size,
                               &globals_size) == -1)
        return -1;

    void *data_a = (void *)top_of_memory_alloc(ALIGN_UP(data_a_size, SZ_16K));
    void *data_b = (void *)top_of_memory_alloc(ALIGN_UP(data_b_size, SZ_16K));
    void *globals = (void *)top_of_memory_alloc(ALIGN_UP(globals_size, SZ_16K));
    memset(data_a, 0, data_a_size);
    memset(data_b, 0, data_b_size);
    memset(globals, 0, globals_size);

    size_t n_perf_states_cs = 0, n_perf_states_afr = 0;
    const struct aux_perf_state *pstate_cs_raw = NULL, *pstate_afr_raw = NULL;

    if (has_cs_afr) {
        n_perf_states_cs = perf_states_cs->count;
        n_perf_states_afr = perf_states_afr->count;
        pstate_cs_raw = perf_states_cs->states;
        pstate_afr_raw = perf_states_afr->states;
    }
    struct initdata_inputs ins = {
        .perf_state_table_count = perf_state_table_count,
        .perf_state_count = perf_state_count,
        .c_perf_states = perf_states,
        .max_pwr = max_pwr,
        .core_leak = core_leak,
        .sram_leak = sram_leak,
        .cs_leak = cs_leak,
        .afr_leak = afr_leak,
        .n_perf_states_cs = n_perf_states_cs,
        .pstates_cs = pstate_cs_raw,
        .n_perf_states_afr = n_perf_states_afr,
        .pstates_afr = pstate_afr_raw,
        .compat_maj = compat->num[0],
        .compat_min = compat->num[1],
    };
    if (rust_fill_gpu_initdata(&ins, data_a, data_b, globals) == -1)
        return -1;

    if (dt_set_resvmem(dt, "/reserved-memory/hw-cal-a", (u64)data_a, ALIGN_UP(data_a_size, SZ_16K)))
        return 0; // Old dts.
    if (dt_set_resvmem(dt, "/reserved-memory/hw-cal-b", (u64)data_b, ALIGN_UP(data_b_size, SZ_16K)))
        return -1;
    if (dt_set_resvmem(dt, "/reserved-memory/globals", (u64)globals,
                       ALIGN_UP(globals_size, SZ_16K)))
        return -1;

    /* Save init data sizes for debugging */
    // refresh gpu dt node offset after modifying the dt in dt_set_region()
    gpu = fdt_path_offset(dt, "gpu");
    if (gpu < 0) {
        printf("FDT: GPU: gpu alias not found in device tree\n");
        return 0;
    }
    fdt_setprop_u32(dt, gpu, "debug,hw-cal-a-size", data_a_size);
    fdt_setprop_u32(dt, gpu, "debug,hw-cal-b-size", data_b_size);
    fdt_setprop_u32(dt, gpu, "debug,globals-size", globals_size);

    return 0;
}
