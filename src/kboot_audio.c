/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "kboot_audio.h"
#include "adt.h"
#include "gpio.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define bail(...)                                                                                  \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        return -1;                                                                                 \
    } while (0)

static bool spts_blob_valid(const u8 *spts, u32 len)
{
    if (!spts || len < 6 + 22 || len > 512 || ((len - 6) % 22 != 0))
        return false;

    bool nonzero = false;
    u16 sum = 0;
    for (u32 i = 0; i < len - 2; i++) {
        if (spts[i] != 0)
            nonzero = true;
        sum = (u16)(sum + spts[i]);
    }
    if (!nonzero)
        return false;

    u16 unk1 = (u16)spts[2] | ((u16)spts[3] << 8);
    u32 n_recs = (len - 6) / 22;
    if ((unk1 & 0xff) != 22 || (u32)(unk1 >> 8) != n_recs)
        return false;

    u16 ck = (u16)spts[len - 2] | ((u16)spts[len - 1] << 8);
    return (u16)(sum + ck) == 0;
}

static int dt_set_product_audio(void *dt, int chosen)
{
    int pa = adt_path_offset(adt, "/product/audio");
    if (pa < 0)
        return 0;

    u32 acoustic_id = 0;
    if (adt_getprop_exact(adt, pa, "acoustic-id", &acoustic_id, sizeof(acoustic_id)) &&
        acoustic_id != 0) {
        if (fdt_setprop_u32(dt, chosen, "apple,acoustic-id", acoustic_id))
            bail("FDT: couldn't set apple,acoustic-id\n");
        printf("FDT: apple,acoustic-id = %u\n", acoustic_id);
    }

    u32 spts_len = 0;
    const u8 *spts = adt_getprop(adt, pa, "speaker-thiele-small", &spts_len);
    if (spts && spts_len > 0) {
        if (spts_blob_valid(spts, spts_len)) {
            if (fdt_setprop(dt, chosen, "apple,speaker-thiele-small", spts, spts_len))
                bail("FDT: couldn't set apple,speaker-thiele-small\n");
            printf("FDT: forwarded apple,speaker-thiele-small (%u bytes)\n", spts_len);
        } else {
            printf("ADT: speaker-thiele-small invalid/uncalibrated (%u bytes); skipping\n",
                   spts_len);
        }
    }

    static const struct {
        const char *adt_name;
        const char *fdt_name;
    } cpms_props[] = {
        {"speaker-cpms-bgd_inst", "apple,speaker-cpms-budget-inst"},
        {"speaker-cpms-bgd_100ms", "apple,speaker-cpms-budget-100ms"},
        {"speaker-cpms-bgd_1s", "apple,speaker-cpms-budget-1s"},
    };
    for (size_t i = 0; i < ARRAY_SIZE(cpms_props); i++) {
        u32 pair[2];
        if (adt_getprop_exact(adt, pa, cpms_props[i].adt_name, pair, sizeof(pair)) &&
            (pair[0] != ~0U || pair[1] != ~0U)) {
            fdt32_t fdt_pair[2] = {cpu_to_fdt32(pair[0]), cpu_to_fdt32(pair[1])};
            if (fdt_setprop(dt, chosen, cpms_props[i].fdt_name, fdt_pair, sizeof(fdt_pair)))
                bail("FDT: couldn't set %s\n", cpms_props[i].fdt_name);
        }
    }

    return 0;
}

static int dt_set_speaker_id(void *dt, int chosen, int spk)
{
    u32 find_sid = 0;
    if (!adt_getprop_exact(adt, spk, "find-speaker-id", &find_sid, sizeof(find_sid)) ||
        find_sid != 1)
        return 0;

    struct adt_gpio_fn fn0, fn1;
    if (!adt_getprop_exact(adt, spk, "function-speaker-id0", &fn0, sizeof(fn0)) ||
        !adt_getprop_exact(adt, spk, "function-speaker-id1", &fn1, sizeof(fn1)))
        return 0;

    int b0 = gpio_adt_sample_fn(&fn0);
    int b1 = gpio_adt_sample_fn(&fn1);
    if (b0 < 0 || b1 < 0)
        return 0;

    u32 sid = (u32)(b0 | (b1 << 1));
    u32 vlen = 0;
    const u32 *valid = adt_getprop(adt, spk, "valid-speaker-ids", &vlen);
    bool ok = !valid || vlen < 4;
    if (valid && vlen >= 4) {
        for (u32 j = 0; j < vlen / 4; j++) {
            if (valid[j] == sid) {
                ok = true;
                break;
            }
        }
    }

    if (ok) {
        if (fdt_setprop_u32(dt, chosen, "apple,speaker-id", sid))
            bail("FDT: couldn't set apple,speaker-id\n");
        printf("FDT: apple,speaker-id = %u\n", sid);
    }

    return 0;
}

static int dt_set_speaker_info(void *dt, int chosen)
{
    for (int bus = 0; bus < 8; bus++) {
        char path[32];
        snprintf(path, sizeof(path), "/arm-io/i2c%d", bus);
        int i2c = adt_path_offset(adt, path);
        if (i2c < 0)
            continue;

        int spk = i2c;
        ADT_FOREACH_CHILD(adt, spk)
        {
            u32 cfg_len = 0;
            const u32 *cfg = adt_getprop(adt, spk, "speaker-config", &cfg_len);
            bool has_sid = adt_getprop(adt, spk, "find-speaker-id", NULL) != NULL;
            if (!cfg && !has_sid)
                continue;

            if (cfg && cfg_len >= 4 && cfg_len <= 64 && (cfg_len % 4 == 0)) {
                fdt32_t fdt_cfg[16];
                u32 n_cells = cfg_len / 4;
                for (u32 j = 0; j < n_cells; j++)
                    fdt_cfg[j] = cpu_to_fdt32(cfg[j]);
                if (fdt_setprop(dt, chosen, "apple,speaker-config", fdt_cfg, cfg_len))
                    bail("FDT: couldn't set apple,speaker-config\n");
            }

            return dt_set_speaker_id(dt, chosen, spk);
        }
    }

    return 0;
}

int kboot_setup_audio(void *dt)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        bail("FDT: /chosen node not found\n");

    if (dt_set_product_audio(dt, chosen))
        return -1;
    if (dt_set_speaker_info(dt, chosen))
        return -1;

    return 0;
}
