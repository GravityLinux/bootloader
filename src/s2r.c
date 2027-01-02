/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Suspend-to-RAM (S2R) hardware support for Apple Silicon SoCs.
 *
 * Per-subsystem save/suspend/resume logic lives in its respective driver
 * (aic, spmi, pmu, tps6598x, pmgr, rtkit, smc, sep, wdt, gpio, sart, pcie,
 * usb).
 */

#include "s2r.h"
#include "adt.h"
#include "aic.h"
#include "asc.h"
#include "cpu_regs.h"
#include "gpio.h"
#include "iodev.h"
#include "memory.h"
#include "pcie.h"
#include "pmgr.h"
#include "pmu.h"
#include "rtkit.h"
#include "sart.h"
#include "sep.h"
#include "smc.h"
#include "smp.h"
#include "soc.h"
#include "spmi.h"
#include "string.h"
#include "tps6598x.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"

/* ==================== Generational & SoC Feature Descriptors ==================== */

enum s2r_pmc_gen {
    S2R_PMC_NONE = 0, /* M1-M3: no central PMC voter block */
    S2R_PMC_V1,       /* M4, M4 Pro/Max, A18 Pro: voters at pmc + 0x800000 */
    S2R_PMC_V2,       /* M5+: voters at pmc + 0x700000 */
};

/* Feature flags for struct s2r_soc_features */
#define S2R_F_PMC_PMP_PULSE       BIT(0) /* T8140: dual-agent PMC v1 voter pulse + 4-rail ch step */
#define S2R_F_EARLY_ENTER         BIT(1) /* T8140: early retention snapshot/writes & pcie_suspend */
#define S2R_F_PMP_QUIESCE         BIT(2) /* M5+: quiesce PMP over RTKit & lower PS_PMP */
#define S2R_F_PMGR_PS_UNLOCK      BIT(3) /* M5: clear PMGR PS write-disable locks before teardown */
#define S2R_F_PMC_DISP_FLOOR_ZERO BIT(4) /* M4/A18 Pro: clear pmc-dcp active display count */
#define S2R_F_PMC_DISP_EXTRA_ZERO BIT(5) /* M4 Pro/Max: clear extra PMC display floor registers */
#define S2R_F_WAKE_REENABLE_PS    BIT(6) /* M4/A18 Pro: explicitly raise wake-critical SoC PS */

#define PMC_V1_VOTER_OFF      0x800000ULL
#define PMC_V2_VOTER_OFF      0x700000ULL
#define PMC_VOTER_STRIDE      0x004000ULL
#define PMC_V1_DISP_FLOOR_OFF 0x8a9c14ULL
#define PMC_V1_CH_BASE_OFF    0x8ac000ULL

struct s2r_disp_pg_desc {
    const char *ps_name;
    u16 pg_ctl_off;
    u16 pg_en_off;
    u32 ps_min_restore;
};

struct s2r_ret_pair {
    u16 ctl_off;
    u16 en_off;
    u32 ctl_val;
};

struct s2r_reg_mask_off {
    u32 off;
    u32 clear_mask;
};

struct s2r_soc_features {
    bool enabled; /* true once verified end-to-end on hardware */
    enum s2r_pmc_gen pmc_gen;
    u32 flags;
    u8 aon_wake_off;
    u8 aon_wake_words; /* 0 -> derive from ADT ap-wake-sources */
    u32 aon_wake_last_mask;
    const struct s2r_disp_pg_desc *extra_disp_pgs;
    u8 extra_disp_pg_count;
    const struct s2r_ret_pair *ret_pairs;
    u8 ret_pair_count;
};

/*
 * T8140 (A18 Pro): 1 internal DISP retention pair (pwrgateretention-workaround)
 * plus 6 per-domain retention pairs inside pwrgate_base, snapshotted live
 * before suspend and restored on wake.
 */
static const struct s2r_ret_pair t8140_ret_pairs[] = {
    {0x0c8cU, 0x0cd0U, 3U}, {0x0d0cU, 0x0d30U, 1U}, {0x0d8cU, 0x0db0U, 1U}, {0x0e0cU, 0x0e30U, 1U},
    {0x0e8cU, 0x0eb0U, 1U}, {0x0f0cU, 0x0f30U, 1U}, {0x118cU, 0x11b0U, 1U},
};

/* T8142 (M5): DISP0_CPU comes from ADT retention_config_{ff,mem}; only DISPEXT0/1 are extra. */
static const struct s2r_disp_pg_desc t8142_extra_disp_pgs[] = {
    {"DISPEXT0_CPU", 0x184cU, 0x1870U, 0x00040000U},
    {"DISPEXT1_CPU", 0x1cccU, 0x1cf0U, 0x00040000U},
};

/* T6040/T6041 (M4 Pro/Max): external display CPU retention sequencers (stride 0x480). */
static const struct s2r_disp_pg_desc t6041_extra_disp_pgs[] = {
    {"DISPEXT0_CPU", 0x1234U, 0x1258U, 0U},
    {"DISPEXT1_CPU", 0x16b4U, 0x16d8U, 0U},
    {"DISPEXT2_CPU", 0x1b34U, 0x1b58U, 0U},
    {"DISPEXT3_CPU", 0x1fb4U, 0x1fd8U, 0U},
};

/* M5 PMGR PS write-disable lock bits at the end of pmgr_soc_ps (0x18000 window). */
static const struct s2r_reg_mask_off pmgr_ps_unlock_t8142[] = {
    {0x17fc0U, 0xffffffffU},       {0x17fdcU, BIT(6)},  {0x17fe0U, BIT(12)},
    {0x17fe8U, BIT(10) | BIT(15)}, {0x17fecU, BIT(31)}, {0x17ff0U, BIT(28)},
    {0x17ff8U, BIT(17)},
};

/* M3 family scaffolding (PMC_NONE; disabled until hardware bring-up) */
static const struct s2r_soc_features s2r_features_t8122 = {
    .enabled = false,
    .pmc_gen = S2R_PMC_NONE,
    .aon_wake_off = 0x08U,
    .aon_wake_last_mask = 0xffffffffU,
};

static const struct s2r_soc_features s2r_features_t6031 = {
    .enabled = false,
    .pmc_gen = S2R_PMC_NONE,
    .aon_wake_off = 0x0cU,
    .aon_wake_last_mask = 0xffffffffU,
};

/* M4 family scaffolding (PMC v1; disabled until hardware bring-up completes) */
static const struct s2r_soc_features s2r_features_t8132 = {
    .enabled = false,
    .pmc_gen = S2R_PMC_V1,
    .flags = S2R_F_PMC_DISP_FLOOR_ZERO | S2R_F_WAKE_REENABLE_PS,
    .aon_wake_off = 0x08U,
    .aon_wake_last_mask = 0xffffffffU,
};

static const struct s2r_soc_features s2r_features_t6040 = {
    .enabled = false,
    .pmc_gen = S2R_PMC_V1,
    .flags = S2R_F_PMC_DISP_FLOOR_ZERO | S2R_F_PMC_DISP_EXTRA_ZERO | S2R_F_WAKE_REENABLE_PS,
    .aon_wake_off = 0x0cU,
    .aon_wake_words = 9U,
    .aon_wake_last_mask = 0x00003fffU,
    .extra_disp_pgs = t6041_extra_disp_pgs,
    .extra_disp_pg_count = ARRAY_SIZE(t6041_extra_disp_pgs),
};

/* A18 Pro (T8140 / MacBook Neo — PMC v1 + mobile quirks) */
static const struct s2r_soc_features s2r_features_t8140 = {
    .enabled = true,
    .pmc_gen = S2R_PMC_V1,
    .flags = S2R_F_PMC_PMP_PULSE | S2R_F_EARLY_ENTER | S2R_F_PMC_DISP_FLOOR_ZERO |
             S2R_F_WAKE_REENABLE_PS,
    .aon_wake_off = 0x08U,
    .aon_wake_words = 8U,
    .aon_wake_last_mask = 0xffffffffU,
    .ret_pairs = t8140_ret_pairs,
    .ret_pair_count = ARRAY_SIZE(t8140_ret_pairs),
};

/* M5 (T8142 / MacBook Air — PMC v2) */
static const struct s2r_soc_features s2r_features_t8142 = {
    .enabled = true,
    .pmc_gen = S2R_PMC_V2,
    .flags = S2R_F_PMP_QUIESCE | S2R_F_PMGR_PS_UNLOCK,
    .aon_wake_off = 0x08U,
    .aon_wake_words = 9U,
    .aon_wake_last_mask = 0x00000fffU,
    .extra_disp_pgs = t8142_extra_disp_pgs,
    .extra_disp_pg_count = ARRAY_SIZE(t8142_extra_disp_pgs),
};

/* M5 Pro/Max scaffolding (PMC v2; disabled until hardware bring-up) */
static const struct s2r_soc_features s2r_features_t6050 = {
    .enabled = false,
    .pmc_gen = S2R_PMC_V2,
    .flags = S2R_F_PMP_QUIESCE,
    .aon_wake_off = 0x0cU,
    .aon_wake_last_mask = 0xffffffffU,
};

static const struct s2r_soc_features *s2r_get_soc(void)
{
    /* M4+ S2R requires unlocked Apple sysregs (nosptm Mach-O boot, not raw boot). */
    if (cpu_features->m4_locked_sysregs && !cpu_features->macho_unlocked)
        return NULL;

    const struct s2r_soc_features *soc = NULL;
    switch (chip_id) {
        case T8122:
        case T6030:
            soc = &s2r_features_t8122;
            break;
        case T6031:
        case T6034:
            soc = &s2r_features_t6031;
            break;
        case T8132:
            soc = &s2r_features_t8132;
            break;
        case T6040:
        case T6041:
            soc = &s2r_features_t6040;
            break;
        case T8140:
            soc = &s2r_features_t8140;
            break;
        case T8142:
            soc = &s2r_features_t8142;
            break;
        case T6050:
            soc = &s2r_features_t6050;
            break;
        default:
            return NULL;
    }
    return soc->enabled ? soc : NULL;
}

bool s2r_supported(void)
{
    return s2r_get_soc() != NULL;
}

size_t s2r_get_extra_mmio(const struct s2r_mmio_range **out)
{
    static struct s2r_mmio_range extra;
    uintptr_t gpx_ps = s2r_supported() ? pmgr_get_device_addr(0, "GPX") : 0;
    if (!gpx_ps) {
        if (out)
            *out = NULL;
        return 0;
    }
    extra.base = ALIGN_DOWN(gpx_ps, 0x10000ULL);
    extra.size = 0x10000ULL;
    if (out)
        *out = &extra;
    return 1;
}

/* ==================== Runtime ADT-Derived State ==================== */

#define S2R_MAX_WAKE_WORDS 12
#define S2R_MAX_DISP_PGS   8
#define S2R_MAX_SLEEP_OFF  16
#define S2R_MAX_SAVE_REGS  32
#define S2R_MAX_AUTO_EN    256
#define S2R_MAX_AON_SAVE   24
#define S2R_MAX_WAKE_PS    24

struct s2r_disp_pg {
    uintptr_t ps_addr;
    uintptr_t pg_ctl_addr;
    uintptr_t pg_en_addr;
    u32 ctl_sleep;
    u32 ctl_wake;
    u32 en_sleep;
    u32 en_wake;
    u32 ps_min_restore;
};

struct s2r_saved_state {
    bool addrs_ok;

    /* PMGR / PMC hardware block bases (via pmgr_get_block) */
    uintptr_t pmgr_soc_ps_base;
    uintptr_t pwrgate_base;
    uintptr_t gpce_base;
    uintptr_t aon_wake_mask_base;
    uintptr_t aon_wake_sts_base;
    uintptr_t aon_pst_commit;
    uintptr_t pmc_base;
    uintptr_t pmc_voter_base;
    u32 pmc_rails;

    /* CPM power-gate offsets & GPCE0 cluster layout */
    u32 ecpm_pg_off;
    u32 pcpm_pg_off;
    u32 pcpm1_pg_off;
    bool gpce_has_ave;
    bool gpce_has_pacc1;

    /* AON wake source routing (from ADT ap-wake-sources) */
    u32 aon_wake_words;
    u32 aon_wake_last_mask;
    u32 aon_wake_unmask[S2R_MAX_WAKE_WORDS];

    /* Special power domains */
    uintptr_t pmp_ps;
    uintptr_t gpx_ps;
    uintptr_t gfx_ps;

    /* ADT-derived PMGR domain lists */
    uintptr_t auto_en_ps[S2R_MAX_AUTO_EN];
    u32 auto_en_count;
    uintptr_t sleep_off_ps[S2R_MAX_SLEEP_OFF];
    u32 sleep_off_count;
    uintptr_t aon_save_ps[S2R_MAX_AON_SAVE];
    u32 aon_save_count;
    uintptr_t wake_ps[S2R_MAX_WAKE_PS];
    u32 wake_ps_count;

    /* Display CPU retention sequencers (ADT retention_config_* + extra_disp_pgs) */
    struct s2r_disp_pg disp_pgs[S2R_MAX_DISP_PGS];
    u32 disp_pg_count;

    /* Saved live register / domain snapshots across S2R */
    u32 regs_ok;
    u32 regs[S2R_MAX_SAVE_REGS];
    u32 aon_ps_ok;
    u32 aon_ps[S2R_MAX_AON_SAVE];
    u32 gfx_ok;
    u32 gpx_ps_val;
    u32 gfx_ps_val;
};

static struct s2r_saved_state s2r_state __attribute__((aligned(64)));

/* ==================== ADT Parsing & Domain Classification ==================== */

static bool str_starts_with(const char *s, const char *pfx)
{
    return strncmp(s, pfx, strlen(pfx)) == 0;
}

static bool str_ends_with(const char *s, const char *sfx)
{
    size_t sl = strlen(s), xl = strlen(sfx);
    return sl >= xl && strcmp(s + sl - xl, sfx) == 0;
}

static bool pmgr_addr_in_disp_pgs(uintptr_t addr)
{
    for (u32 i = 0; i < s2r_state.disp_pg_count; i++) {
        if (s2r_state.disp_pgs[i].ps_addr == addr)
            return true;
    }
    return false;
}

/*
 * OS-managed AON audio domains (tagged PMGR_FLAG_VIRTUAL / no_ps in ADT) that
 * must be lowered before sleep and restored on wake.
 */
static bool pmgr_aon_is_os_audio(const char *n)
{
    if (chip_id == T8140)
        return !strcmp(n, "AUDIO_LEAP_NS_A") || !strcmp(n, "AUDIO_LEAP_MCA");

    return !strcmp(n, "AUDIO_A") || !strcmp(n, "AUDIO_FR") || !strcmp(n, "AUDIO_P") ||
           !strcmp(n, "AUDIO_BASE_NS_A") || !strcmp(n, "AUDIO_MCA0_M") ||
           !strcmp(n, "PDM0_AUDIO_REF");
}

static void s2r_parse_soc_clusters(int pmgr_node)
{
    struct adt_soc_cluster {
        u32 w0, w1, w2;
        char name[16];
    } PACKED;

    u32 len = 0;
    const struct adt_soc_cluster *cl = adt_getprop(adt, pmgr_node, "soc-clusters", &len);
    if (!cl || len < sizeof(*cl))
        return;

    /*
     * GPCE0 has one 32-bit cluster slot per /arm-io/pmgr soc-clusters entry.
     * Base M4/M5 only list EACC/PACC0, while Pro/Max add PACC1 and T8140 puts
     * AVE in slot 2 (+0x08) outside Linux's PMGR/genpd tree (so Linux cannot
     * gate or restore the GPCE0 cluster slot itself).
     */
    u32 n = len / sizeof(*cl);
    if (n > 2U) {
        if (!strncmp(cl[2].name, "AVE", 16))
            s2r_state.gpce_has_ave = true;
        else if (str_starts_with(cl[2].name, "PACC1"))
            s2r_state.gpce_has_pacc1 = true;
    }
}

static void s2r_parse_wake_sources(const struct s2r_soc_features *soc, int pmgr_node)
{
    struct adt_wake_source {
        u32 bit;
        char name[32];
    } PACKED;

    u32 len = 0;
    const struct adt_wake_source *ws = adt_getprop(adt, pmgr_node, "ap-wake-sources", &len);
    u32 max_bit = 0;

    if (ws && len >= sizeof(*ws)) {
        u32 n = len / sizeof(*ws);
        for (u32 i = 0; i < n; i++) {
            u32 bit = ws[i].bit;
            if (bit > max_bit)
                max_bit = bit;
            if (bit >= S2R_MAX_WAKE_WORDS * 32U)
                continue;
            if (!strncmp(ws[i].name, "MTP.DOCK.CHANNELS.AP0.IRQ", 32) ||
                !strncmp(ws[i].name, "SMC.CPUWakeupAP", 32) ||
                !strncmp(ws[i].name, "NUB.SPMI0.SW3", 32) ||
                !strncmp(ws[i].name, "NUB.SPMI0Sw3IRQ", 32)) {
                s2r_state.aon_wake_unmask[bit / 32U] |= BIT(bit % 32U);
            }
        }
    }

    u32 words = soc->aon_wake_words ? soc->aon_wake_words : ((max_bit / 32U) + 1U);
    if (words > S2R_MAX_WAKE_WORDS)
        words = S2R_MAX_WAKE_WORDS;
    s2r_state.aon_wake_words = words;
    s2r_state.aon_wake_last_mask = soc->aon_wake_last_mask ? soc->aon_wake_last_mask : 0xffffffffU;
}

static void s2r_parse_disp_pgs(const struct s2r_soc_features *soc, int pmgr_node)
{
    struct adt_ret_cfg {
        u32 dev_id;
        u32 off;
        u32 wake_val;
        u32 sleep_val;
    } PACKED;

    /* 1. Extra SoC-specific display CPU retention sequencers */
    for (u32 i = 0; i < soc->extra_disp_pg_count && s2r_state.disp_pg_count < S2R_MAX_DISP_PGS;
         i++) {
        const struct s2r_disp_pg_desc *d = &soc->extra_disp_pgs[i];
        uintptr_t ps = pmgr_get_device_addr(0, d->ps_name);
        if (!ps)
            continue;
        struct s2r_disp_pg *pg = &s2r_state.disp_pgs[s2r_state.disp_pg_count++];
        pg->ps_addr = ps;
        pg->pg_ctl_addr = s2r_state.pwrgate_base + d->pg_ctl_off;
        pg->pg_en_addr = s2r_state.pwrgate_base + d->pg_en_off;
        pg->ctl_sleep = 3U;
        pg->ctl_wake = 0U;
        pg->en_sleep = 0U;
        pg->en_wake = 1U;
        pg->ps_min_restore = d->ps_min_restore;
    }

    /* 2. M5+ ADT-declared retention_config_ff + retention_config_mem pairs */
    u32 ff_len = 0, mem_len = 0;
    const struct adt_ret_cfg *ff = adt_getprop(adt, pmgr_node, "retention_config_ff", &ff_len);
    const struct adt_ret_cfg *mem = adt_getprop(adt, pmgr_node, "retention_config_mem", &mem_len);
    if (!ff || !mem || ff_len < sizeof(*ff) || mem_len < sizeof(*mem))
        return;

    u32 n_ff = ff_len / sizeof(*ff);
    u32 n_mem = mem_len / sizeof(*mem);
    for (u32 i = 0; i < n_ff && s2r_state.disp_pg_count < S2R_MAX_DISP_PGS; i++) {
        uintptr_t ps = pmgr_get_device_addr_by_id(0, (u16)ff[i].dev_id);
        if (!ps || pmgr_addr_in_disp_pgs(ps))
            continue;
        for (u32 j = 0; j < n_mem; j++) {
            if (mem[j].dev_id != ff[i].dev_id)
                continue;
            struct s2r_disp_pg *pg = &s2r_state.disp_pgs[s2r_state.disp_pg_count++];
            pg->ps_addr = ps;
            pg->pg_ctl_addr = s2r_state.pwrgate_base + ff[i].off;
            pg->pg_en_addr = s2r_state.pwrgate_base + mem[j].off;
            pg->ctl_sleep = ff[i].sleep_val;
            pg->ctl_wake = ff[i].wake_val;
            pg->en_sleep = mem[j].sleep_val;
            pg->en_wake = mem[j].wake_val;
            pg->ps_min_restore = 0U;
            break;
        }
    }
}

/*
 * Collect the minimal set of PMGR domains Graviton must touch across S2R.
 * Linux drivers own powering down and restoring their own peripherals (ANE,
 * VENC, ISP, AVD, I2C/SPI, USB/ATC, etc.) via genpd/pm_ops before invoking
 * PSCI SYSTEM_SUSPEND. Graviton only handles:
 *  - Core SoC infrastructure that stays on across sleep entry (PMGR_AUTO_ENABLE).
 *  - Display parent domains (DISP*_FE/SYS) left active by Linux for retained display,
 *    plus SIO_CPU on SoCs where it powers up unmanaged across warm wake (M5+).
 *  - OS-managed AON domains outside Linux's genpd tree (AUDIO_*, ATC*_DP/PHYMXWRAP).
 */
static void s2r_init_pmgr_domains(const struct s2r_soc_features *soc)
{
    int soc_idx = pmgr_get_block_reg_index(PMGR_BLK_SOC);
    int aon_idx = pmgr_get_block_reg_index(PMGR_BLK_AON);
    int east_idx = pmgr_get_block_reg_index(PMGR_BLK_SOC_EAST);
    size_t ndevs = pmgr_get_device_count();
    uintptr_t sep_ps = pmgr_get_device_addr(0, "SEP");

    /* Walk in reverse so child domains (e.g. DISP*_FE) precede parents (DISP*_SYS). */
    for (size_t i = ndevs; i-- > 0;) {
        struct pmgr_dev_info info;
        if (!pmgr_get_device_info(i, &info))
            continue;

        if ((int)info.reg_idx == aon_idx) {
            bool is_atc_aon = (info.flags == 0U && str_starts_with(info.name, "ATC") &&
                               !str_ends_with(info.name, "_USB") &&
                               !str_ends_with(info.name, "_USB_AON"));
            if ((pmgr_aon_is_os_audio(info.name) || is_atc_aon) &&
                s2r_state.aon_save_count < S2R_MAX_AON_SAVE)
                s2r_state.aon_save_ps[s2r_state.aon_save_count++] = info.addr;
            continue;
        }

        if ((int)info.reg_idx != soc_idx && (east_idx < 0 || (int)info.reg_idx != east_idx))
            continue;
        if (info.is_cpu || pmgr_addr_in_disp_pgs(info.addr) || info.addr == s2r_state.gfx_ps ||
            info.addr == s2r_state.gpx_ps)
            continue;

        bool is_disp_parent = (!(info.flags & (PMGR_FLAG_CRITICAL | PMGR_FLAG_VIRTUAL)) &&
                               str_starts_with(info.name, "DISP") &&
                               !(soc->pmc_gen >= S2R_PMC_V2 && str_ends_with(info.name, "_ADMA")));
        bool is_unmanaged_sio =
            (!(info.flags & (PMGR_FLAG_CRITICAL | PMGR_FLAG_ON | PMGR_FLAG_VIRTUAL)) &&
             !strcmp(info.name, "SIO_CPU"));
        if ((is_disp_parent || is_unmanaged_sio) && s2r_state.sleep_off_count < S2R_MAX_SLEEP_OFF)
            s2r_state.sleep_off_ps[s2r_state.sleep_off_count++] = info.addr;

        bool arm_auto = false;
        if (soc->pmc_gen >= S2R_PMC_V2) {
            bool is_keep_on = (!info.parents[0] && !info.parents[1]) ||
                              (info.flags & (PMGR_FLAG_CRITICAL | PMGR_FLAG_NOTIFY_PMP |
                                             PMGR_FLAG_IS_ROOT)) ||
                              str_starts_with(info.name, "DISP") ||
                              str_starts_with(info.name, "UART") ||
                              str_starts_with(info.name, "APCIE_") || !strcmp(info.name, "ANS") ||
                              !strcmp(info.name, "SPI_P") || !strcmp(info.name, "ST0_AUS5_AON");
            if (!(info.flags & PMGR_FLAG_VIRTUAL) && info.addr != sep_ps && is_keep_on &&
                !str_starts_with(info.name, "APCIE_SYS_") && !str_ends_with(info.name, "_ADMA") &&
                !str_ends_with(info.name, "_OCLA"))
                arm_auto = true;
        } else {
            if ((info.flags & (PMGR_FLAG_CRITICAL | PMGR_FLAG_ON)) && strcmp(info.name, "ANS") &&
                !str_starts_with(info.name, "APCIE") && !str_starts_with(info.name, "ATC") &&
                !str_starts_with(info.name, "UART"))
                arm_auto = true;
        }
        if (arm_auto && s2r_state.auto_en_count < S2R_MAX_AUTO_EN)
            s2r_state.auto_en_ps[s2r_state.auto_en_count++] = info.addr;
    }

    if (soc->flags & S2R_F_WAKE_REENABLE_PS) {
        for (size_t i = 0; i < ndevs; i++) {
            struct pmgr_dev_info info;
            if (!pmgr_get_device_info(i, &info))
                continue;
            if ((int)info.reg_idx != soc_idx && (east_idx < 0 || (int)info.reg_idx != east_idx))
                continue;
            if (pmgr_addr_in_disp_pgs(info.addr))
                continue;

            bool want = (info.addr == sep_ps) || str_starts_with(info.name, "AFISOC") ||
                        str_starts_with(info.name, "AFGGFX") ||
                        (!(info.flags & PMGR_FLAG_VIRTUAL) && str_starts_with(info.name, "DISP"));
            if (want && (soc->flags & S2R_F_EARLY_ENTER) && !strcmp(info.name, "DISP_CPU"))
                want = false;
            if (want && s2r_state.wake_ps_count < S2R_MAX_WAKE_PS)
                s2r_state.wake_ps[s2r_state.wake_ps_count++] = info.addr;
        }
    }
}

static uintptr_t s2r_cpu_ps_addr(int cid)
{
    int node = smp_get_cpu_node(cid);
    if (node < 0)
        return 0;

    u32 reg = 0, clid = 0;
    if (ADT_GETPROP(adt, node, "reg", &reg) < 0)
        return 0;
    (void)ADT_GETPROP(adt, node, "cluster-id", &clid);

    const char *ctype = adt_getprop(adt, node, "cluster-type", NULL);
    u32 core = reg & 0xffU;
    char pname[16];
    if (ctype && ctype[0] == 'E') {
        snprintf(pname, sizeof(pname), "ECPU_%u", core);
        return pmgr_get_device_addr(0, pname);
    }
    if (ctype && ctype[0] == 'M') {
        snprintf(pname, sizeof(pname), "MCPU%u_%u", clid, core);
        return pmgr_get_device_addr(0, pname);
    }
    snprintf(pname, sizeof(pname), "PCPU_%u", core);
    uintptr_t ps = pmgr_get_device_addr(0, pname);
    if (!ps && clid >= 1U) {
        snprintf(pname, sizeof(pname), "PCPU%u_%u", clid - 1U, core);
        ps = pmgr_get_device_addr(0, pname);
    }
    return ps;
}

static bool s2r_init_addrs(const struct s2r_soc_features *soc)
{
    if (s2r_state.addrs_ok)
        return true;
    if (!soc || !adt)
        return false;

    int pmgr_node = adt_path_offset(adt, "/arm-io/pmgr");
    u32 ncpus = smp_get_cpu_count();
    u32 nclusters = smp_get_cluster_count();
    if (pmgr_node < 0 || !ncpus || !s2r_cpu_ps_addr(0))
        return false;

    uintptr_t pmgr_soc = pmgr_get_block(PMGR_BLK_SOC);
    uintptr_t pmgr_soc_ps = pmgr_get_block(PMGR_BLK_SOC_PS);
    uintptr_t pwrgate = pmgr_get_block(PMGR_BLK_PWRGATE);
    uintptr_t gpce = pmgr_get_block(PMGR_BLK_GPCE);
    uintptr_t aon_wake = pmgr_get_block(PMGR_BLK_AON_WAKE_CTRL);
    uintptr_t aon_pst = pmgr_get_block(PMGR_BLK_MPMGR_AON);
    if (!aon_pst)
        aon_pst = pmgr_get_block(PMGR_BLK_AON_PST);
    if (!pmgr_soc || !pwrgate || !gpce || !aon_wake || !aon_pst)
        return false;

    s2r_state.pmgr_soc_ps_base = pmgr_soc_ps ? pmgr_soc_ps : pmgr_soc;
    s2r_state.pwrgate_base = pwrgate;
    s2r_state.gpce_base = gpce;
    s2r_state.ecpm_pg_off = ncpus * 0x10U;
    s2r_state.pcpm_pg_off = ncpus * 0x10U + 0x08U;
    s2r_state.pcpm1_pg_off = (nclusters >= 3U) ? (ncpus * 0x10U + 0x10U) : 0U;
    s2r_state.aon_pst_commit = aon_pst + 0x4000ULL;

    /* PMC voter block (M4+ / A18 Pro; absent on M1-M3) */
    if (soc->pmc_gen != S2R_PMC_NONE) {
        uintptr_t pmc = pmgr_get_block(PMGR_BLK_PMC);
        if (pmc) {
            s2r_state.pmc_base = pmc;
            s2r_state.pmc_voter_base =
                pmc + (soc->pmc_gen == S2R_PMC_V2 ? PMC_V2_VOTER_OFF : PMC_V1_VOTER_OFF);
            u32 vr_len = 0;
            if (adt_getprop(adt, pmgr_node, "voter-rail-data", &vr_len) && vr_len >= 24U)
                s2r_state.pmc_rails = vr_len / 24U;
        }
    }

    s2r_parse_soc_clusters(pmgr_node);
    s2r_parse_wake_sources(soc, pmgr_node);
    s2r_state.aon_wake_mask_base = aon_wake + soc->aon_wake_off;
    s2r_state.aon_wake_sts_base = s2r_state.aon_wake_mask_base + (u64)s2r_state.aon_wake_words * 4U;

    if (soc->flags & S2R_F_PMP_QUIESCE)
        s2r_state.pmp_ps = pmgr_get_device_addr(0, "PMP");
    s2r_state.gpx_ps = pmgr_get_device_addr(0, "GPX");
    s2r_state.gfx_ps = s2r_state.gpx_ps ? pmgr_get_device_addr(0, "GFX") : 0;

    s2r_parse_disp_pgs(soc, pmgr_node);
    s2r_init_pmgr_domains(soc);

    s2r_state.addrs_ok = true;
    return true;
}

/* ==================== CPU / GPCE0 / Core Deep-WFI ==================== */

#define PWRGATE_WAKE_EN BIT(31)

bool s2r_cpu_is_phys_off(int cid)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc) || cid < 0 || (u32)cid >= smp_get_cpu_count())
        return true;

    uintptr_t addr = s2r_cpu_ps_addr(cid);
    if (!addr)
        return true;
    return pmgr_ps_is_off(addr);
}

void s2r_prep_cpu_on(int cid)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc) || cid < 0 || (u32)cid >= smp_get_cpu_count())
        return;

    /* Clear per-core CPM power-gate wake bit so core stays awake in WFE before launch */
    u64 pg_core = s2r_state.pwrgate_base + (u64)cid * 0x10ULL;
    clear32(pg_core, PWRGATE_WAKE_EN);
    sysop("dsb sy");

    if ((u32)cid < smp_get_ecore_count()) {
        /* Ensure EACC complex is requested ON before launching an E-core */
        if ((read32(s2r_state.gpce_base) & 0x0fU) != 0x0fU) {
            write32(s2r_state.gpce_base, 0x0fU);
            sysop("dsb sy");
            udelay(50);
            poll32(s2r_state.gpce_base, 0x0fU, 0x0fU, 5000);
            udelay(200);
        }
    } else if (s2r_state.gpce_has_pacc1 &&
               (read32(s2r_state.gpce_base + 0x08ULL) & 0x0fU) != 0x0fU) {
        write32(s2r_state.gpce_base + 0x08ULL, 0x2fU);
        sysop("dsb sy");
        udelay(50);
        poll32(s2r_state.gpce_base + 0x08ULL, 0x0fU, 0x0fU, 5000);
        udelay(200);
    }
}

bool s2r_core_pwrgate_armed(int cid)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc) || cid < 0 || (u32)cid >= smp_get_cpu_count())
        return false;

    u64 pg_core = s2r_state.pwrgate_base + (u64)cid * 0x10ULL;
    return (read32(pg_core) & PWRGATE_WAKE_EN) != 0U;
}

static void s2r_arm_cpm_pwrgates(void)
{
    set32(s2r_state.pwrgate_base + s2r_state.ecpm_pg_off, PWRGATE_WAKE_EN);
    set32(s2r_state.pwrgate_base + s2r_state.pcpm_pg_off, PWRGATE_WAKE_EN);
    if (s2r_state.pcpm1_pg_off)
        set32(s2r_state.pwrgate_base + s2r_state.pcpm1_pg_off, PWRGATE_WAKE_EN);
}

void s2r_arm_core_pwrgate(int cid)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc) || cid < 0 || (u32)cid >= smp_get_cpu_count())
        return;

    u64 pg_core = s2r_state.pwrgate_base + (u64)cid * 0x10ULL;
    set32(pg_core, PWRGATE_WAKE_EN);
    s2r_arm_cpm_pwrgates();
    sysop("dsb sy");
}

static void s2r_arm_all_pwrgates(void)
{
    u32 ncpus = smp_get_cpu_count();
    for (u32 i = 0; i < ncpus; i++)
        set32(s2r_state.pwrgate_base + (u64)i * 0x10ULL, PWRGATE_WAKE_EN);
    s2r_arm_cpm_pwrgates();
    sysop("dsb sy");
}

void s2r_core_sleep_prep(void)
{
    __asm__ volatile("msr daifset, #0xf\nisb\n" ::: "memory");
    if (in_el2())
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, 0);
    msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    sysop("isb");

    u64 tmask = 2ULL;
    __asm__ volatile("msr cntp_ctl_el0, %0\n"
                     "msr cntv_ctl_el0, %0\n"
                     "msr cntp_ctl_el02, %0\n"
                     "msr cntv_ctl_el02, %0\n"
                     "msr cnthp_ctl_el2, %0\n"
                     "msr s3_1_c15_c0_0, xzr\n"
                     "isb\n" ::"r"(tmask)
                     : "memory");

    u64 c62 = 0;
    __asm__ volatile("mrs %0, s3_5_c15_c6_2" : "=r"(c62));
    c62 |= (1ULL << 63) | 1ULL;
    u64 one = 1ULL;
    __asm__ volatile("msr s3_5_c15_c1_1, %1\n"
                     "msr s3_5_c15_c6_2, %0\n"
                     "isb\n" ::"r"(c62),
                     "r"(one)
                     : "memory");
}

void __attribute__((noinline, noreturn)) s2r_core_sleep(void)
{
    __asm__ volatile("msr daifset, #0xf" ::: "memory");
    if (in_el2()) {
        msr(HCR_EL2,
            HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO | HCR_FMO);
    }
    s2r_core_sleep_prep();

    u64 one = 1ULL;
    for (;;) {
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
        __asm__ volatile("dsb sy\nisb\nwfi\n" ::: "memory");
        (void)aic_ack();
        __asm__ volatile("msr s3_5_c15_c1_1, %0\n" ::"r"(one) : "memory");
    }
}

/* ==================== Retention Pair Helpers ==================== */

static void s2r_snapshot_ret_pairs(const struct s2r_soc_features *soc)
{
    if (!soc->ret_pairs || !soc->ret_pair_count)
        return;
    u32 idx = 0;
    for (u32 i = 0; i < soc->ret_pair_count && idx + 2U <= S2R_MAX_SAVE_REGS; i++) {
        s2r_state.regs[idx++] = read32(s2r_state.pwrgate_base + soc->ret_pairs[i].ctl_off);
        s2r_state.regs[idx++] = read32(s2r_state.pwrgate_base + soc->ret_pairs[i].en_off);
    }
    s2r_state.regs_ok = 1;
}

static void s2r_apply_ret_pairs(const struct s2r_soc_features *soc)
{
    for (u32 i = 0; i < soc->ret_pair_count; i++) {
        write32(s2r_state.pwrgate_base + soc->ret_pairs[i].ctl_off, soc->ret_pairs[i].ctl_val);
        write32(s2r_state.pwrgate_base + soc->ret_pairs[i].en_off, 0U);
    }
}

static void s2r_restore_ret_pairs(const struct s2r_soc_features *soc)
{
    if (!soc->ret_pairs || !s2r_state.regs_ok)
        return;
    u32 idx = 0;
    for (u32 i = 0; i < soc->ret_pair_count && idx + 2U <= S2R_MAX_SAVE_REGS; i++) {
        uintptr_t ctl = s2r_state.pwrgate_base + soc->ret_pairs[i].ctl_off;
        uintptr_t en = s2r_state.pwrgate_base + soc->ret_pairs[i].en_off;
        u32 v_ctl = s2r_state.regs[idx++];
        u32 v_en = s2r_state.regs[idx++];
        if (read32(ctl) != v_ctl)
            write32(ctl, v_ctl);
        if (read32(en) != v_en)
            write32(en, v_en);
    }
}

static void s2r_zero_pmc_disp_floor(const struct s2r_soc_features *soc)
{
    if (!s2r_state.pmc_base)
        return;
    if (soc->flags & S2R_F_PMC_DISP_EXTRA_ZERO) {
        write32(s2r_state.pmc_base + 0x8a9c18ULL, 0U);
        write32(s2r_state.pmc_base + 0x8a4000ULL, 0U);
    }
    if (soc->flags & S2R_F_PMC_DISP_FLOOR_ZERO)
        write32(s2r_state.pmc_base + PMC_V1_DISP_FLOOR_OFF, 0U);
    if (soc->flags & S2R_F_PMC_DISP_EXTRA_ZERO) {
        write32(s2r_state.pmc_base + 0x8ac020ULL, 0U);
        write32(s2r_state.pmc_base + 0x8ac028ULL, 0U);
    }
}

/* ==================== Cold-Boot State Save ==================== */

void s2r_save_cold(void)
{
    sart_save();
    gpio_save();
}

/* ==================== System Suspend Preparation & Entry ==================== */

void s2r_prepare_system_suspend(void)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc))
        return;

    /* Put any secondary CPUs still idling in Graviton's spin table into deep WFI */
    bool stopped_any = false;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;
        s2r_arm_core_pwrgate(i);
        smp_request_cpu_stop(i);
        smp_call0(i, s2r_core_sleep);
        smp_mark_dead(i);
        stopped_any = true;
    }
    if (stopped_any)
        udelay(50000);

    /* Wait for all secondary CPUs to physically power OFF before entering S2R */
    u32 ncpus = smp_get_cpu_count();
    for (int t = 0; t < 500; t++) {
        bool any_on = false;
        for (u32 i = 0; i < ncpus; i++) {
            if ((int)i != boot_cpu_idx && !s2r_cpu_is_phys_off((int)i)) {
                any_on = true;
                break;
            }
        }
        if (!any_on)
            break;
        udelay(1000);
    }

    pmu_ensure_rtc_margin(4U);
}

void s2r_enter(void)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc))
        s2r_core_sleep();

    __asm__ volatile("msr daifset, #0xf" ::: "memory");
    sysop("isb");

    /* 1. Arm all core + CPM power-gate wake bits & PMGR PS_AUTO_ENABLE */
    s2r_arm_all_pwrgates();
    for (u32 i = 0; i < s2r_state.auto_en_count; i++)
        pmgr_ps_arm_auto_enable(s2r_state.auto_en_ps[i]);
    sysop("dsb sy");

    /* 2. HPM SSPS=3 + SPMI SLEEP */
    tps6598x_spmi_suspend();

    /* 3. Early SMC MBSE='slpw' */
    smc_suspend_early();

    /* 4. Sleep SEP if awake */
    sep_suspend();

    /* 5. Unlock PMGR PS write-disable locks (M5) & early retention writes (T8140) */
    if (soc->flags & S2R_F_PMGR_PS_UNLOCK) {
        for (size_t i = 0; i < ARRAY_SIZE(pmgr_ps_unlock_t8142); i++) {
            uintptr_t a = s2r_state.pmgr_soc_ps_base + pmgr_ps_unlock_t8142[i].off;
            clear32(a, pmgr_ps_unlock_t8142[i].clear_mask);
        }
    }
    if (soc->flags & S2R_F_EARLY_ENTER) {
        /*
         * Refresh retention register snapshot right before writing so OS-owned
         * sequencers (e.g. T8140 DISP_CPU) restore to the exact pre-sleep state.
         */
        s2r_snapshot_ret_pairs(soc);
        s2r_zero_pmc_disp_floor(soc);
        s2r_apply_ret_pairs(soc);
    }
    sysop("dsb sy");

    /* 6. Configure AON_WAKE from ADT ap-wake-sources */
    for (u32 i = 0; i < s2r_state.aon_wake_words; i++) {
        u32 mask =
            (i == s2r_state.aon_wake_words - 1U) ? s2r_state.aon_wake_last_mask : 0xffffffffU;
        write32(s2r_state.aon_wake_mask_base + (u64)i * 4ULL, mask & ~s2r_state.aon_wake_unmask[i]);
    }
    for (u32 i = 0; i < s2r_state.aon_wake_words; i++)
        write32(s2r_state.aon_wake_sts_base + (u64)i * 4ULL, 0xffffffffU);
    sysop("dsb sy");

    /* 7. Save OS-managed AON PMGR states once before lowering */
    if (s2r_state.aon_save_count && !s2r_state.aon_ps_ok) {
        for (u32 i = 0; i < s2r_state.aon_save_count; i++)
            s2r_state.aon_ps[i] = read32(s2r_state.aon_save_ps[i]);
        s2r_state.aon_ps_ok = 1;
    }

    /* 8. Lower display CPU power-gate sequencers (& early PCIe shutdown on T8140) */
    if (soc->flags & S2R_F_EARLY_ENTER)
        pcie_suspend();
    for (u32 i = 0; i < s2r_state.disp_pg_count; i++) {
        struct s2r_disp_pg *pg = &s2r_state.disp_pgs[i];
        clear32(pg->ps_addr, PMGR_AUTO_ENABLE);
        write32(pg->pg_ctl_addr, pg->ctl_sleep);
        write32(pg->pg_en_addr, pg->en_sleep);
        sysop("dsb sy");
        pmgr_ps_lower(pg->ps_addr);
    }

    /* 9. Lower display parents, unmanaged SIO_CPU, and OS-managed AON domains */
    for (int pass = 0; pass < 2; pass++) {
        for (u32 i = 0; i < s2r_state.sleep_off_count; i++)
            pmgr_ps_lower(s2r_state.sleep_off_ps[i]);
        for (u32 i = 0; i < s2r_state.aon_save_count; i++)
            pmgr_ps_lower(s2r_state.aon_save_ps[i]);
    }

    /* 10. Silence console iodevs, shut down unused USB, & lower ATC domains */
    for (int i = 0; i < IODEV_MAX; i++)
        iodev_set_usage(i, 0);
    usb_suspend();

    /* 11. Gen-4 APCIE / ANS domain shutdown (if not already run early) */
    if (!(soc->flags & S2R_F_EARLY_ENTER))
        pcie_suspend();

    /* 12. Save & lower GFX PMGR if present */
    if (s2r_state.gfx_ps) {
        if (!s2r_state.gfx_ok) {
            s2r_state.gpx_ps_val = read32(s2r_state.gpx_ps);
            s2r_state.gfx_ps_val = read32(s2r_state.gfx_ps);
            s2r_state.gfx_ok = 1;
        }
        pmgr_ps_lower(s2r_state.gfx_ps);
    }

    /* 13. Quiesce PMP over RTKit and lower PS_PMP if required (M5+) */
    if (s2r_state.pmp_ps) {
        if (!pmgr_ps_is_off(s2r_state.pmp_ps)) {
            asc_dev_t *pmp_asc = asc_init("/arm-io/pmp");
            if (pmp_asc) {
                if (asc_cpu_running(pmp_asc))
                    rtkit_polled_quiesce(pmp_asc, RTKIT_POWER_SLEEP_QUIESCED);
                asc_free(pmp_asc);
            }
        }
        pmgr_ps_lower(s2r_state.pmp_ps);
        sysop("dsb sy");
        udelay(20000);
    }

    /* 14. PMU boot stage 0x50 + Late SMC MBSE='slpa' + AP_PWR_STATE=0x0201 + SPMI wake re-arm */
    pmu_set_boot_stage(0x50U);
    smc_suspend_late();
    spmi_rearm_wake();

    /*
     * 15. Flush all dirty L1/L2 cache lines to DRAM BEFORE Phase 4 PMC
     * teardown and the 33 ms GPCE0 deadline so dirty writebacks cannot stall
     * the deadline into a 5 s WD2 reset.
     */
    dc_civac_range(&s2r_state, sizeof(s2r_state));
    dcsw_op_all(DCSW_OP_DCCISW);
    sysop("dsb sy");
    sysop("isb");

    /* 16. Phase 4: T8140 PMC v1 dual-agent voter pulse + rail-channel step-down */
    uintptr_t v_ap = s2r_state.pmc_voter_base;
    uintptr_t v_pmp = s2r_state.pmc_voter_base + PMC_VOTER_STRIDE;
    uintptr_t v_2 = s2r_state.pmc_voter_base + 2ULL * PMC_VOTER_STRIDE;
    uintptr_t v_3 = s2r_state.pmc_voter_base + 3ULL * PMC_VOTER_STRIDE;

    if (s2r_state.pmc_voter_base && (soc->flags & S2R_F_PMC_PMP_PULSE)) {
        uintptr_t ch_base = s2r_state.pmc_base + PMC_V1_CH_BASE_OFF;
        u32 nrails = s2r_state.pmc_rails ? s2r_state.pmc_rails : 4U;

        write32(v_3, 0U);
        write32(v_3, 0U);
        write32(v_ap, 0x24U);
        sysop("dsb sy");
        udelay(500);
        write32(v_ap, 0U);
        write32(v_ap, 0U);
        write32(v_pmp, 0U);
        write32(v_2, 0U);
        sysop("dsb sy");
        udelay(500);
        if ((read32(ch_base) & 0xfU) == 0xbU) {
            for (u32 ch = 0; ch < nrails; ch++)
                write32(ch_base + (u64)ch * 4ULL, 0x0aU);
            sysop("dsb sy");
            udelay(500);
            for (u32 ch = 0; ch < nrails; ch++)
                write32(ch_base + (u64)ch * 4ULL, 0x02U);
            sysop("dsb sy");
            udelay(2000);
        } else {
            for (u32 ch = 0; ch < nrails; ch++)
                write32(ch_base + (u64)ch * 4ULL, 0x09U);
        }
        sysop("dsb sy");
    }
    udelay(200);

    /* 17. Late PMC display floor zeroing (M4 Pro/Max) */
    if (!(soc->flags & S2R_F_EARLY_ENTER))
        s2r_zero_pmc_disp_floor(soc);

    /* 18. Core & CPM power gates around PMC voter release */
    s2r_arm_all_pwrgates();
    s2r_arm_all_pwrgates();
    if (s2r_state.pmc_voter_base) {
        if (soc->flags & S2R_F_PMC_PMP_PULSE) {
            for (int i = 0; i < 2; i++)
                write32(v_3, 0U);
            for (int i = 0; i < 2; i++) {
                (void)read32(v_ap);
                write32(v_ap, 0U);
                (void)read32(v_ap + 4ULL);
            }
            sysop("dsb sy");
        } else {
            (void)read32(v_ap);
            write32(v_ap, 0U);
            write32(v_pmp, 0U);
            write32(v_2, 0U);
            (void)read32(v_3);
            write32(v_3, 0U);
            sysop("dsb sy");
            (void)read32(v_3 + 4ULL);
        }
    }
    s2r_arm_all_pwrgates();
    sysop("dsb sy");

    /* Allow PMC voter release and power-gate arming to settle before GPCE0 */
    udelay(200);

    /* ==================== 33 ms HARDWARE DEADLINE STARTS HERE ==================== */
    if (s2r_state.gpce_has_pacc1) {
        write32(s2r_state.gpce_base + 0x00ULL, 0U);
        write32(s2r_state.gpce_base + 0x04ULL, 0U);
        write32(s2r_state.gpce_base + 0x08ULL, 0U);
        write32(s2r_state.gpce_base + 0x0cULL, 0x20U);
        write32(s2r_state.gpce_base + 0x10ULL, 0U);
    } else {
        if (s2r_state.gpce_has_ave) {
            /*
             * T8140 quirk: AVE occupies GPCE0 slot 2 (+0x08, boot state 0x2f)
             * and DCS occupies slot 4 (+0x10). Linux only manages AVE's PMGR
             * PS domains, not GPCE0, so clear the GPCE0 AVE cluster gate here.
             */
            u32 cdcs = read32(s2r_state.gpce_base + 0x10ULL);
            if (cdcs & 0x20U)
                write32(s2r_state.gpce_base + 0x10ULL, cdcs);
            write32(s2r_state.gpce_base + 0x08ULL, 0x20U);
            sysop("dsb sy");
            for (int t = 0; t < 10000 && read32(s2r_state.gpce_base + 0x08ULL) != 0U; t++)
                ;
        }
        write32(s2r_state.gpce_base + 0x00ULL, 0U);
        write32(s2r_state.gpce_base + 0x04ULL, 0U);
    }
    sysop("dsb sy");

    /* Flush saved state and all L1/L2 caches to DRAM before AON_PST_COMMIT */
    dc_civac_range(&s2r_state, sizeof(s2r_state));
    dcsw_op_all(DCSW_OP_DCCISW);
    sysop("dsb sy");
    sysop("isb");

    /* Commit S2R */
    write32(s2r_state.aon_pst_commit, 1U);
    sysop("dsb sy");

    /* Mask all AIC interrupts */
    aic_mask_all();

    /* Mandatory 3 ms pre-WFI settle delay */
    udelay(3000);

    /* Enter boot-core deep WFI loop */
    s2r_core_sleep();
}

/* ==================== Warm-Wake Early & Hardware Restore ==================== */

void s2r_wake_early(void)
{
    if (!s2r_get_soc())
        return;

    /* Silence watchdogs immediately on warm wake & restore PMU awake boot stage */
    wdt_disable();
    pmu_set_boot_stage(0x30U);
    sysop("dsb sy");
}

void s2r_wake_restore(void)
{
    const struct s2r_soc_features *soc = s2r_get_soc();
    if (!s2r_init_addrs(soc))
        return;

    /* 1. Power EACC, PACC (& PACC1/AVE if present) back ON via GPCE0 */
    write32(s2r_state.gpce_base + 0x00ULL, 0x0fU);
    write32(s2r_state.gpce_base + 0x04ULL, 0x0fU);
    if (s2r_state.gpce_has_pacc1) {
        write32(s2r_state.gpce_base + 0x08ULL, 0x2fU);
        write32(s2r_state.gpce_base + 0x10ULL, 0x2fU);
    } else if (s2r_state.gpce_has_ave) {
        /* Re-enable T8140 GPCE0 slot 2 (AVE cluster) that Linux cannot manage */
        write32(s2r_state.gpce_base + 0x08ULL, 0x0fU);
    }
    sysop("dsb sy");
    udelay(50);
    poll32(s2r_state.gpce_base, 0x0fU, 0x0fU, 5000);
    if (s2r_state.gpce_has_pacc1 || s2r_state.gpce_has_ave)
        poll32(s2r_state.gpce_base + 0x08ULL, 0x0fU, 0x0fU, 5000);
    udelay(200);

    /* 2. Clear SEP dev-disable */
    sep_resume();

    /* 3. Wake SMC out of S2R state (AP_PWR_STATE=ON + MBSE='waka') */
    smc_resume();

    /* 4. Wake USB-C HPMs back to S0 */
    tps6598x_spmi_resume();

    /* 5. Restore wake_ps domains & saved retention registers */
    for (u32 i = 0; i < s2r_state.wake_ps_count; i++)
        pmgr_ps_raise(s2r_state.wake_ps[i]);
    s2r_restore_ret_pairs(soc);
    sysop("dsb sy");

    /* 6. Restore non-AON gpio0 (release pad clamp first, keep PCIe PERST# asserted) */
    gpio_restore();

    /* 7. Raise PMP/ANS/APCIE domains & restore APCIE AXI2AF (+ optional APCIE_SYS_GP retry) */
    if (s2r_state.pmp_ps)
        pmgr_ps_raise(s2r_state.pmp_ps);
    pcie_resume_domains();

    /* 8. Restore SART entries */
    sart_restore();

    /* 9. Restore display CPU power-gate sequencers, GFX, & AON domains */
    for (u32 i = 0; i < s2r_state.disp_pg_count; i++) {
        struct s2r_disp_pg *pg = &s2r_state.disp_pgs[i];
        write32(pg->pg_ctl_addr, pg->ctl_wake);
        write32(pg->pg_en_addr, pg->en_wake);
        if (pg->ps_min_restore) {
            mask32(pg->ps_addr, PMGR_MIN_STATE | PMGR_WAS_CLKGATED | PMGR_WAS_PWRGATED,
                   pg->ps_min_restore);
        }
    }
    if (s2r_state.gfx_ps && s2r_state.gfx_ok) {
        if (FIELD_GET(PMGR_PS_ACTUAL, s2r_state.gpx_ps_val) != PMGR_PS_PWRGATE)
            pmgr_ps_raise(s2r_state.gpx_ps);
        if (FIELD_GET(PMGR_PS_ACTUAL, s2r_state.gfx_ps_val) != PMGR_PS_PWRGATE)
            pmgr_ps_raise(s2r_state.gfx_ps);
    }
    if (s2r_state.aon_ps_ok && s2r_state.aon_save_count) {
        for (u32 i = 0; i < s2r_state.aon_save_count; i++)
            pmgr_ps_restore(s2r_state.aon_save_ps[i], s2r_state.aon_ps[i]);
    }
    sysop("dsb sy");

    /* 10. Restore cio3pllcore & pcieclkgen clocks before pcie_init() */
    pcie_resume_clks();
}
