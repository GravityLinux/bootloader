/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Unified data-driven Suspend-to-RAM (S2R) hardware engine for Apple Silicon
 * SoCs (currently T8140 / A18 Pro and T8142 / M5).
 *
 * All per-SoC differences are captured declaratively in struct s2r_soc_info
 * feature flags and register tables, with shared polled SPMI, PMU, HPM, SMC,
 * SEP, PMGR, APCIE, AMCC/DCS/SoC-NI, and deep-WFI paths.
 */

#include "s2r.h"
#include "adt.h"
#include "cpu_regs.h"
#include "iodev.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "usb.h"
#include "utils.h"

/* Feature flags for struct s2r_soc_info */
#define S2R_F_WFI_C1_6            BIT(0)  /* Set bits [28:26] in s3_5_c15_c1_6 before deep WFI */
#define S2R_F_APCIE_ST0_AUS5      BIT(1)  /* Manage ST0_AUS5 / ST0_AUS5_AON during APCIE cycle */
#define S2R_F_APCIE_SYS_GP_RETRY  BIT(2)  /* Retry APCIE_SYS_GP until PORT_STATUS[2] == 1 */
#define S2R_F_SMC_PMVC            BIT(3)  /* Write SMC 'pmVC' = 0x0101 on suspend & wake */
#define S2R_F_GPCE_INIT           BIT(4)  /* Initialize GPCE0 engine (+0x08/0c/10/24) */
#define S2R_F_PMC_PMP_PULSE       BIT(5)  /* Pulse PMC voter 0x24->0 + PMC ch table on suspend */
#define S2R_F_KEEP_ATC0_AON       BIT(6)  /* Keep ATC0_USB_AON powered across S2R */
#define S2R_F_SART_RESTORE        BIT(7)  /* Save/restore SART entries & sart-power-reg */
#define S2R_F_GPIO0_RESTORE       BIT(8)  /* Save/restore non-AON gpio0 & release clamp on wake */
#define S2R_F_CIO3_RESTORE        BIT(9)  /* Save/restore cio3pllcore & pcieclkgen on wake */
#define S2R_F_GFX_PS              BIT(10) /* Save/lower/restore GPX/GFX PMGR domains */
#define S2R_F_PMP_RTKIT_QUIESCE   BIT(11) /* Quiesce PMP over RTKit before lowering PS_PMP */
#define S2R_F_DCPEXT_RTKIT_QUIESCE BIT(12) /* Quiesce DCPEXT over RTKit before lowering DISPEXT */
#define S2R_F_WDT_EXT_CTL         BIT(13) /* Program WDT2 extended control (+0x802c/+0x8008) */

enum s2r_spmi_gen {
    S2R_SPMI_GEN3 = 3,
    S2R_SPMI_GEN4 = 4,
};

enum s2r_pmu_type {
    S2R_PMU_BAKU = 1,
    S2R_PMU_ABBEY = 2,
};

enum s2r_hpm_type {
    S2R_HPM_ACE2 = 2,
    S2R_HPM_ACE3 = 3,
};

struct s2r_reg_val {
    u64 addr;
    u32 val;
};

struct s2r_reg_mask {
    u64 addr;
    u32 clear_mask;
};

struct s2r_disp_pg {
    u64 ps_addr;
    u64 pg_ctl_addr;
    u64 pg_en_addr;
    u32 ps_min_restore; /* non-zero: restore PS_MIN field on wake */
};

struct s2r_atc_desc {
    u64 common_ps;
    u64 usb_ps;
    u64 aon_ps;
    u64 axi2af_base;
};

#define S2R_MAX_WAKE_WORDS 9
#define S2R_MAX_HPMS       4
#define S2R_MAX_DISP_PGS   4
#define S2R_MAX_ATC        2
#define S2R_MAX_NI         6
#define S2R_MAX_SKIP_PINS  4

struct s2r_soc_info {
    u32 chip_id;
    const char *name;
    enum s2r_spmi_gen spmi_gen;
    enum s2r_pmu_type pmu_type;
    enum s2r_hpm_type hpm_type;
    u32 flags;

    /* CPU / CPM / GPCE0 / AIC */
    u32 num_cpus;
    u32 num_ecores;
    u64 ecore_ps_base;
    u64 pcore_ps_base;
    u64 pwrgate_base;
    u32 ecpm_pg_off;
    u32 pcpm_pg_off;
    u64 gpce_base;
    bool gpce_has_ave;
    u64 aic_mask_base;
    u64 aic_iack_addr;
    u32 aic_mask_words;

    /* Polled SPMI & PMU/HPM defaults */
    u64 spmi0_base;
    u64 spmi1_base;
    u64 spmi_a0_base;
    u8 pmu_usid;
    u8 default_hpm_count;
    u8 default_hpm_usids[S2R_MAX_HPMS];
    u32 spmi0_irq_en[2];
    u32 spmi1_irq_en[2];
    u32 spmi_a0_irq_en[2];
    u32 spmi0_ctl;
    u32 spmi1_ctl;
    u32 spmi_a0_ctl;

    /* AON_WAKE / AON_PST / WDT */
    u64 aon_wake_mask_base;
    u64 aon_wake_sts_base;
    u32 aon_wake_words;
    u32 aon_wake_last_mask;
    u32 aon_wake_unmask[S2R_MAX_WAKE_WORDS];
    u64 aon_pst_commit;
    u64 wdt_base;
    u64 wdt2_base;

    /* SMC & SEP mailboxes */
    u64 smc_mbox_base;
    u64 smc_ctrl_base;
    u64 smc_shmem_base;
    u64 sep_mbox_base;
    u64 sep_dart_flush;
    u64 sep_ps_addr;

    /* PMGR tables */
    u64 pmgr_soc_base;
    u64 pmgr_aon_base;
    const u16 *auto_en_soc;
    u32 auto_en_soc_count;
    const u16 *auto_en_aon;
    u32 auto_en_aon_count;
    const struct s2r_reg_mask *pmgr_unlocks;
    u32 pmgr_unlock_count;
    u64 pmgr_wake_pmp_unlock_addr;
    u32 pmgr_wake_pmp_unlock_mask;
    u64 pmgr_wake_sep_unlock_addr;
    u32 pmgr_wake_sep_unlock_mask;
    const u64 *off_doms;
    u32 off_doms_count;
    const u64 *wake_ps;
    u32 wake_ps_count;
    const u64 *aon_save_ps;
    u32 aon_save_ps_count;
    u64 sio_cpu_ps;
    u64 pmp_ps;
    u64 pmp_sram_ps;
    u64 pmp_mbox_base;
    u64 pmp_ctrl_base;
    const u64 *late_auto_en;
    u32 late_auto_en_count;

    /* Display power-gate sequencers & saved child domains */
    struct s2r_disp_pg disp_pgs[S2R_MAX_DISP_PGS];
    u32 disp_pg_count;
    const u64 *disp_child_ps;
    u32 disp_child_ps_count;
    const u64 *disp_parent_ps;
    u32 disp_parent_ps_count;
    u64 dcpext_mbox_base;
    u64 dcpext_ctrl_base;
    u64 dcpext_sys_ps;
    u64 dcpext_cpu_ps;

    /* ATC USB domains */
    struct s2r_atc_desc atc[S2R_MAX_ATC];
    u32 atc_count;

    /* Gen-4 APCIE / ANS / SART */
    u64 apcie_gp_ps;
    u64 apcie_sys_gp_ps;
    u64 apcie_sys_gp_ocla_ps;
    u64 apcie_st_ps;
    u64 apcie_sys_st_ps;
    u64 apcie_sys_st_ocla_ps;
    u64 apcie_phy_sw_ps;
    u64 apcie_st0_aus5_aon_ps;
    u64 apcie_st0_aus5_ps;
    u64 ans_ps;
    u64 apcie_phy_ctrl_base;
    u64 apcie_phy_ip_base;
    u64 apcie_clkgen_base;
    u64 apcie_cio3_base;
    u64 apcie_axi2af_base;
    u64 ans_axi2af_base;
    u64 apcie_port0_status;
    u64 sart_base;
    u64 sart_pwr_reg;
    u32 default_perst_pin;

    /* Non-AON GPIO0 */
    u64 gpio0_ps;
    u64 gpio0_base;
    u32 gpio0_pins;
    u64 gpio0_clamp_addr;
    u64 gpio0_irq_base;
    u32 gpio0_skip_pins[S2R_MAX_SKIP_PINS];
    u32 gpio0_skip_count;

    /* GFX PMGR */
    u64 gpx_ps;
    u64 gfx_ps;

    /* AMCC / DCS / SoC-NI / PMC */
    u64 amcc_base;
    u64 amcc_stride;
    u32 amcc_planes;
    u8 amcc_seq[12][2];
    u32 amcc_seq_len;
    u64 dcs_base;
    u64 dcs_stride;
    u32 dcs_channels;
    u32 dcs_r584_channels;
    bool dcs_has_r100;
    bool dcs_zero_7a0_048;
    u64 socni_base;
    u64 socni_stride;
    u32 socni_count;
    u32 socni_words[S2R_MAX_NI];
    u64 mem_clk_reg;
    u32 mem_clk_val;
    u64 pms_sram_clear_addr;

    /* PMC / ClkGenAON / PMGR enter & wake tables */
    const struct s2r_reg_val *enter_writes;
    u32 enter_writes_count;
    const struct s2r_reg_mask *enter_clears;
    u32 enter_clears_count;
    const struct s2r_reg_mask *post_gpce_clears;
    u32 post_gpce_clears_count;
    const struct s2r_reg_val *wake_writes;
    u32 wake_writes_count;
    const u64 *save_restore_regs;
    u32 save_restore_count;
    u64 pmc_voter_ap;
    u64 pmc_voter_pmp;
    u64 pmc_voter_2;
    u64 pmc_voter_3;
    u64 pmc_ch_base;
    u64 pmc_pre_dcs_zero;

    /* Extra MMIO regions outside /arm-io required in EFI 1:1 map */
    const struct s2r_mmio_range *extra_mmio;
    u32 extra_mmio_count;
};

/* ==================== T8140 (A18 Pro / MacBook Neo) Tables ==================== */

static const u16 t8140_auto_en_soc[] = {
    0x100, 0x128, 0x130, 0x138, 0x198, 0x1a8, 0x1b8, 0x1c0, 0x1c8, 0x1d0, 0x1d8, 0x1e0,
    0x1e8, 0x1f8, 0x200, 0x208, 0x210, 0x218, 0x220, 0x228, 0x260, 0x3d0, 0x3d8, 0xc00,
};

static const u16 t8140_auto_en_aon[] = {
    0x0000, 0x0058, 0x0060, 0x0068, 0x0070, 0x00a0, 0x00a8, 0x00b0, 0x4000, 0x4010,
    0x4060, 0x4068, 0x4070, 0x4098, 0x40c8, 0x8000, 0x8010, 0x8060, 0x8068, 0xc000,
    0xc010, 0xc028, 0xc030, 0xc038, 0xc048,
};

static const struct s2r_reg_mask t8140_pmgr_unlocks[] = {
    {0x30079c700ULL, 0x10U}, /* DISPEXT0_CPU GAPF clock protection */
    {0x30079c880ULL, 0x10U}, /* DISP_CPU GAPF clock protection */
};

static const u64 t8140_off_doms[] = {
    0x30828c058ULL, 0x30828c050ULL, 0x308288028ULL, 0x308284198ULL, 0x308284190ULL,
    0x308284188ULL, 0x308284178ULL, 0x308284140ULL, 0x308284130ULL, 0x308284100ULL,
    0x3082840f8ULL, 0x3082840f0ULL, 0x3082840d8ULL, 0x3082840d0ULL, 0x3082840a8ULL,
    0x3082840a0ULL, 0x308284038ULL, 0x308284020ULL, 0x308280118ULL, 0x308280110ULL,
    0x308280108ULL, 0x308280100ULL, 0x3082800f8ULL, 0x3082800f0ULL, 0x3082800e8ULL,
    0x3082800e0ULL, 0x3082800d8ULL, 0x3082800d0ULL, 0x3082800c8ULL, 0x3082800c0ULL,
    0x3082800b8ULL, 0x308280080ULL, 0x308280050ULL, 0x308280048ULL, 0x308280040ULL,
    0x308280038ULL, 0x308280030ULL, 0x308280028ULL, 0x308280020ULL, 0x308280018ULL,
    0x308280010ULL, 0x308280008ULL, 0x300710040ULL, 0x300710038ULL, 0x300710030ULL,
    0x300710028ULL, 0x300710020ULL, 0x300710018ULL, 0x300710010ULL, 0x300710008ULL,
    0x300710000ULL, 0x30070c050ULL, 0x30070c048ULL, 0x30070c040ULL, 0x30070c038ULL,
    0x30070c030ULL, 0x30070c028ULL, 0x30070c020ULL, 0x30070c018ULL, 0x30070c010ULL,
    0x30070c008ULL, 0x30070c000ULL, 0x300708078ULL, 0x300708070ULL, 0x300708068ULL,
    0x300708060ULL, 0x300708058ULL, 0x300708050ULL, 0x300708048ULL, 0x300708040ULL,
    0x300708038ULL, 0x300708030ULL, 0x300708028ULL, 0x300708020ULL, 0x300708018ULL,
    0x300708010ULL, 0x300708008ULL, 0x300708000ULL, 0x300704180ULL, 0x300704178ULL,
    0x300704170ULL, 0x300704168ULL, 0x300704160ULL, 0x300704158ULL, 0x300704150ULL,
    0x300704148ULL, 0x300704140ULL, 0x300704138ULL, 0x300704130ULL, 0x300704128ULL,
    0x300704120ULL, 0x300704118ULL, 0x300704110ULL, 0x300704108ULL, 0x300704100ULL,
    0x3007040f8ULL, 0x3007040f0ULL, 0x3007040e8ULL, 0x3007040e0ULL, 0x3007040d8ULL,
    0x3007040d0ULL, 0x3007040c8ULL, 0x3007040c0ULL, 0x3007040b8ULL, 0x3007040b0ULL,
    0x3007040a8ULL, 0x3007040a0ULL, 0x300704098ULL, 0x300704090ULL, 0x300704088ULL,
    0x300704080ULL, 0x300704078ULL, 0x300704070ULL, 0x300704068ULL, 0x300704060ULL,
    0x300704058ULL, 0x300704050ULL, 0x300704048ULL, 0x300704040ULL, 0x300704038ULL,
    0x300704030ULL, 0x300704028ULL, 0x300704020ULL, 0x300704018ULL, 0x300704010ULL,
    0x300704008ULL, 0x300704000ULL, 0x3007003c8ULL, 0x3007003c0ULL, 0x3007003b8ULL,
    0x3007003b0ULL, 0x3007003a8ULL, 0x3007003a0ULL, 0x300700398ULL, 0x300700390ULL,
    0x300700350ULL, 0x300700348ULL, 0x300700340ULL, 0x300700338ULL, 0x300700330ULL,
    0x300700328ULL, 0x300700320ULL, 0x300700318ULL, 0x300700310ULL, 0x300700308ULL,
    0x3007002e8ULL, 0x3007002e0ULL, 0x3007002d8ULL, 0x3007002d0ULL, 0x3007002c8ULL,
    0x3007002c0ULL, 0x3007002b8ULL, 0x3007002b0ULL, 0x3007002a0ULL, 0x300700298ULL,
    0x300700290ULL, 0x300700288ULL, 0x300700280ULL, 0x300700278ULL, 0x300700270ULL,
    0x300700268ULL, 0x300700258ULL, 0x300700250ULL, 0x300700248ULL, 0x300700240ULL,
    0x300700238ULL, 0x300700230ULL, 0x3007001f0ULL, 0x3007001b0ULL, 0x3007001a0ULL,
    0x300700190ULL, 0x300700188ULL, 0x300700180ULL, 0x300700170ULL, 0x300700160ULL,
    0x300700158ULL, 0x300700150ULL, 0x300700148ULL, 0x300700140ULL, 0x300700108ULL,
};

static const u64 t8140_late_auto_en[] = {
    0x300700138ULL, /* PS_PMC */
    0x3007003d0ULL, /* PS_PMP */
    0x3007003d8ULL, /* PS_PMS_SRAM */
};

static const struct s2r_reg_val t8140_enter_writes[] = {
    {0x308008000ULL, 0x00000000U}, /* dcp0-expert AON ctrl */
    {0x308600090ULL, 0x00000001U}, /* nub-spmi1 clock gating */
    {0x3082dc048ULL, 0xa55ac33cU}, /* AON_DC magic enable */
    {0x30824003cULL, 0x10101100U}, /* ClkGenAON */
    {0x308240078ULL, 0x11100100U},
    {0x308240310ULL, 0x00000014U},
    {0x30827b800ULL, 0x00030001U},
    {0x3028aa058ULL, 0x00000200U}, /* PMC voter enables */
    {0x3028aa05cULL, 0x00000200U},
    {0x3028aa060ULL, 0x00000200U},
    {0x300724d0cULL, 0x00000001U}, /* PMGR_PWRGATE retention words */
    {0x300724d30ULL, 0x00000000U},
    {0x300724d8cULL, 0x00000001U},
    {0x300724db0ULL, 0x00000000U},
    {0x300724e0cULL, 0x00000001U},
    {0x300724e30ULL, 0x00000000U},
    {0x300724e8cULL, 0x00000001U},
    {0x300724eb0ULL, 0x00000000U},
    {0x300724f0cULL, 0x00000001U},
    {0x300724f30ULL, 0x00000000U},
    {0x30072518cULL, 0x00000001U},
    {0x3007251b0ULL, 0x00000000U},
    {0x300768004ULL, 0x7f7f7f18U},
    {0x300768018ULL, 0x7f7f0007U},
};

static const struct s2r_reg_mask t8140_post_gpce_clears[] = {
    {0x300768030ULL, 0x000000ffU},
    {0x300768034ULL, 0x000000ffU},
    {0x30076803cULL, 0x00030000U},
    {0x300768044ULL, 0x00000100U},
};

static const struct s2r_mmio_range t8140_extra_mmio[] = {
    {0x220000000ULL, 0x001000000ULL}, /* AMCC + DCS/MCC */
    {0x24f000000ULL, 0x003000000ULL}, /* SoC-NI 0..2 */
};

static const struct s2r_soc_info s2r_soc_t8140 = {
    .chip_id = T8140,
    .name = "T8140",
    .spmi_gen = S2R_SPMI_GEN3,
    .pmu_type = S2R_PMU_BAKU,
    .hpm_type = S2R_HPM_ACE2,
    .flags = S2R_F_PMC_PMP_PULSE | S2R_F_DCPEXT_RTKIT_QUIESCE,

    .num_cpus = 6,
    .num_ecores = 4,
    .ecore_ps_base = 0x300700000ULL,
    .pcore_ps_base = 0x300700030ULL,
    .pwrgate_base = 0x300724000ULL,
    .ecpm_pg_off = 0x60,
    .pcpm_pg_off = 0x68,
    .gpce_base = 0x300780000ULL,
    .gpce_has_ave = true,
    .aic_mask_base = 0x301014400ULL,
    .aic_iack_addr = 0x301040000ULL,
    .aic_mask_words = 128,

    .spmi0_base = 0x308714000ULL,
    .spmi1_base = 0x308614000ULL,
    .spmi_a0_base = 0x308908000ULL,
    .pmu_usid = 0x0e,
    .default_hpm_count = 2,
    .default_hpm_usids = {0x0c, 0x0a},
    .spmi0_irq_en = {0x00001004U, 0U},
    .spmi1_irq_en = {0U, 0U},
    .spmi_a0_irq_en = {0x000a0800U, 0U},
    .spmi0_ctl = 0x02000001U,
    .spmi1_ctl = 0x02000001U,
    .spmi_a0_ctl = 0x00000001U,

    .aon_wake_mask_base = 0x308004008ULL,
    .aon_wake_sts_base = 0x308004028ULL,
    .aon_wake_words = 8,
    .aon_wake_last_mask = 0xffffffffU,
    .aon_wake_unmask = {
        [4] = BIT(3), /* bit 131: NUB.SPMI0.SW3 (Baku RTC / power button) */
    },
    .aon_pst_commit = 0x3082d4000ULL,
    .wdt_base = 0x3082b0000ULL,
    .wdt2_base = 0x3082b8000ULL,

    .smc_mbox_base = 0x30c608000ULL,
    .smc_ctrl_base = 0x30c600000ULL,
    .smc_shmem_base = 0x30de7c000ULL,
    .sep_mbox_base = 0x280e08000ULL,
    .sep_dart_flush = 0x280b80080ULL,
    .sep_ps_addr = 0x300700c00ULL,

    .pmgr_soc_base = 0x300700000ULL,
    .pmgr_aon_base = 0x308280000ULL,
    .auto_en_soc = t8140_auto_en_soc,
    .auto_en_soc_count = ARRAY_SIZE(t8140_auto_en_soc),
    .auto_en_aon = t8140_auto_en_aon,
    .auto_en_aon_count = ARRAY_SIZE(t8140_auto_en_aon),
    .pmgr_unlocks = t8140_pmgr_unlocks,
    .pmgr_unlock_count = ARRAY_SIZE(t8140_pmgr_unlocks),
    .off_doms = t8140_off_doms,
    .off_doms_count = ARRAY_SIZE(t8140_off_doms),
    .sio_cpu_ps = 0x3007002a8ULL,
    .pmp_ps = 0x3007003d0ULL,
    .pmp_sram_ps = 0x3007003d8ULL,
    .late_auto_en = t8140_late_auto_en,
    .late_auto_en_count = ARRAY_SIZE(t8140_late_auto_en),

    .disp_pg_count = 0,
    .dcpext_mbox_base = 0x416e08000ULL,
    .dcpext_ctrl_base = 0x416e00000ULL,
    .dcpext_sys_ps = 0x300700288ULL,
    .dcpext_cpu_ps = 0x300700328ULL,

    .atc_count = 1,
    .atc = {
        {
            .common_ps = 0x3007003e8ULL,
            .usb_ps = 0x3007003f0ULL,
            .aon_ps = 0x3007003e0ULL,
            .axi2af_base = 0x40b050000ULL,
        },
    },

    .apcie_gp_ps = 0x300700258ULL,
    .apcie_sys_gp_ps = 0x3007002a0ULL,
    .apcie_st_ps = 0x300700310ULL,
    .apcie_sys_st_ps = 0x3007003a0ULL,
    .apcie_phy_sw_ps = 0x3007003c0ULL,
    .ans_ps = 0x300700278ULL,
    .apcie_phy_ctrl_base = 0x397008000ULL,
    .apcie_phy_ip_base = 0x397040000ULL,
    .apcie_clkgen_base = 0x395044000ULL,
    .apcie_axi2af_base = 0x396000000ULL,
    .ans_axi2af_base = 0x38b000000ULL,

    .amcc_base = 0x220000000ULL,
    .amcc_stride = 0x40000ULL,
    .amcc_planes = 4,
    .amcc_seq_len = 0,
    .dcs_base = 0x220400000ULL,
    .dcs_stride = 0x200000ULL,
    .dcs_channels = 4,
    .dcs_r584_channels = 3,
    .dcs_has_r100 = false,
    .dcs_zero_7a0_048 = true,
    .socni_base = 0x24f008000ULL,
    .socni_stride = 0x01000000ULL,
    .socni_count = 3,
    .socni_words = {31, 36, 35},
    .pms_sram_clear_addr = 0x3003d0bc8ULL,

    .enter_writes = t8140_enter_writes,
    .enter_writes_count = ARRAY_SIZE(t8140_enter_writes),
    .post_gpce_clears = t8140_post_gpce_clears,
    .post_gpce_clears_count = ARRAY_SIZE(t8140_post_gpce_clears),
    .pmc_voter_ap = 0x302800000ULL,
    .pmc_voter_pmp = 0x302804000ULL,
    .pmc_voter_3 = 0x30280c000ULL,
    .pmc_ch_base = 0x3028ac000ULL,
    .pmc_pre_dcs_zero = 0x3028ac028ULL,

    .extra_mmio = t8140_extra_mmio,
    .extra_mmio_count = ARRAY_SIZE(t8140_extra_mmio),
};

/* ==================== T8142 (M5 / MacBook Air) Tables ==================== */

static const u16 t8142_auto_en_soc[] = {
    0x118, 0x120, 0x138, 0x140, 0x170, 0x178, 0x180, 0x290, 0x2b8, 0x2c8, 0x2d0,
    0x2f0, 0x300, 0x308, 0x328, 0x348, 0x350, 0x358, 0x360, 0x368, 0x390, 0x398,
    0x3a0, 0x3a8, 0x410, 0x418, 0x430, 0x438, 0x440, 0x448, 0x450, 0x458, 0x460,
    0x468, 0x470, 0x478, 0x480, 0x488, 0x578, 0x598, 0x5a0,
};

static const u16 t8142_auto_en_aon[] = {
    0x58, 0x60, 0x68, 0x70, 0x78, 0x88, 0x98, 0xa0, 0xa8, 0xc8, 0xd0, 0xd8, 0xe0,
};

static const struct s2r_reg_mask t8142_pmgr_unlocks[] = {
    {0x380717fc0ULL, 0xffffffffU},
    {0x380717fdcULL, BIT(6)},
    {0x380717fe0ULL, BIT(12)},
    {0x380717fe8ULL, BIT(10) | BIT(15)},
    {0x380717fecULL, BIT(31)},
    {0x380717ff0ULL, BIT(28)},
    {0x380717ff8ULL, BIT(17)},
};

static const u64 t8142_disp_child_ps[] = {
    /* DISP0 children */
    0x380710008ULL, 0x380710010ULL, 0x380710018ULL, 0x380710020ULL, 0x380710028ULL,
    0x380710030ULL, 0x380710038ULL, 0x380710040ULL, 0x380710048ULL, 0x380710050ULL,
    0x380710058ULL, 0x380710060ULL, 0x380710068ULL, 0x380710070ULL, 0x380710078ULL,
    /* DISPEXT0 ADMA + children */
    0x380700420ULL, 0x380700528ULL, 0x380700538ULL, 0x380700540ULL, 0x380700548ULL,
    0x380700550ULL, 0x380700570ULL,
    /* DISPEXT1 ADMA + children */
    0x3807003b0ULL, 0x3807004a8ULL, 0x3807004b8ULL, 0x3807004c0ULL, 0x3807004c8ULL,
    0x3807004d0ULL, 0x380700558ULL, 0x380700590ULL,
};

static const u64 t8142_disp_parent_ps[] = {
    0x380700290ULL, /* disp_sys */
    0x380700318ULL, /* disp_fe */
    0x380700308ULL, /* dispext0_sys */
    0x380700418ULL, /* dispext0_fe */
    0x3807002b8ULL, /* dispext1_sys */
    0x3807003a8ULL, /* dispext1_fe */
};

static const u64 t8142_aon_save_ps[] = {
    0x388284180ULL, 0x388284108ULL, 0x3882840f8ULL,
    0x3882840d8ULL, 0x3882840b8ULL, 0x388284080ULL,
};

static const u64 t8142_off_doms[] = {
    /* DISPEXT0/1/DISP parents (after disp_pgs + children) */
    0x380700418ULL, 0x380700308ULL,
    0x3807003a8ULL, 0x3807002b8ULL,
    0x380700318ULL, 0x380700290ULL,
    /* ISP children */
    0x380704050ULL, 0x380704048ULL, 0x380704030ULL, 0x380704020ULL,
    0x380704018ULL, 0x380704008ULL, 0x380704000ULL,
    /* Non-essential SoC domains */
    0x38070c010ULL, 0x38070c008ULL, 0x38070c000ULL,
    0x380708020ULL, 0x380708018ULL, 0x380708010ULL, 0x380708008ULL, 0x380708000ULL,
    0x380700510ULL, 0x380700508ULL, 0x380700500ULL, 0x3807004f8ULL,
    0x3807004f0ULL, 0x3807004e8ULL, 0x3807004e0ULL, 0x3807004d8ULL,
    0x380700460ULL, 0x380700450ULL, 0x380700440ULL,
    0x380700400ULL, 0x3807003f8ULL, 0x3807003f0ULL, 0x3807003e8ULL,
    0x3807003e0ULL, 0x3807003d8ULL, 0x3807003d0ULL, 0x3807003c8ULL, 0x3807003c0ULL,
    0x3807003a0ULL, 0x380700360ULL, 0x380700350ULL,
    0x380700320ULL, 0x380700310ULL, 0x3807002f8ULL, 0x3807002e8ULL,
    0x3807002e0ULL, 0x3807002d8ULL, 0x3807002c0ULL,
    0x3807002a8ULL, 0x3807002a0ULL, 0x380700298ULL, 0x3807001b0ULL,
    0x380700198ULL, 0x380700190ULL,
    /* OS-managed AON domains (skipping AOP/MTP no_ps domains!) */
    0x388284180ULL, 0x388284108ULL, 0x3882840f8ULL, 0x3882840d8ULL, 0x3882840b8ULL, 0x388284080ULL,
    0x388280100ULL, 0x3882800f8ULL, 0x3882800f0ULL, 0x3882800e8ULL,
    /* Extra SoC domains */
    0x380700518ULL, 0x380700568ULL, 0x3807001a0ULL, 0x3807001a8ULL, 0x380700330ULL, 0x380700328ULL,
    0x3807004f8ULL, 0x380700500ULL, 0x3807003e8ULL, 0x3807003f0ULL, 0x3807002d8ULL,
    0x380700508ULL, 0x380700510ULL, 0x3807003f8ULL, 0x380700400ULL, 0x3807002e0ULL,
};

static const u64 t8142_wake_ps[] = {
    0x380700c00ULL, /* SEP */
    0x380700118ULL, /* AIC */
    0x380700120ULL, /* GPIO */
    0x380700138ULL, /* PMS_AWL */
    0x380700170ULL, /* PMS_C1PPT */
    0x380700178ULL, /* SOC_RC */
    0x380700180ULL, /* SOC_DPE */
    0x3807005a0ULL, /* PMS_SRAM */
    0x388280088ULL, /* NUB_AON_NOGATE */
    0x388280098ULL, /* NUB_DOCK_CH */
    0x3882800a0ULL, /* NUB_AWL */
    0x3882800a8ULL, /* NUB_GPIO */
    0x380700328ULL, /* SIO_CPU */
};

static const struct s2r_reg_val t8142_enter_writes[] = {
    {0x3882dc00cULL, 0xa55ac33cU},
    {0x38829bfecULL, 0x00000004U},
    {0x38829bff8ULL, 0x2000b820U},
    {0x388204018ULL, 0x95100400U},
    {0x388204024ULL, 0x90100000U},
    {0x388204058ULL, 0x92100400U},
    {0x388204060ULL, 0x92100400U},
    {0x388204064ULL, 0x92100400U},
    {0x388204070ULL, 0x90100400U},
    {0x388204074ULL, 0x90100400U},
    {0x388204078ULL, 0x91100400U},
    {0x38820407cULL, 0x91100400U},
    {0x388204080ULL, 0x11100400U},
    {0x388204310ULL, 0x00000014U},
    {0x388204314ULL, 0x01000000U},
    {0x388228000ULL, 0x00000001U},
    {0x3882b4000ULL, 0x00030001U},
    {0x38810c000ULL, 0x00000000U},
    {0x388600090ULL, 0x00000001U},
    {0x3827a4000ULL, 0x0000000fU},
    {0x382805c14ULL, 0x0000000fU},
    {0x382805c34ULL, 0x00000700U},
    {0x382806000ULL, 0x00000100U},
    {0x382806028ULL, 0x00000200U},
    {0x382806030ULL, 0x00000100U},
    {0x382806058ULL, 0x00000200U},
    {0x38280605cULL, 0x00000200U},
    {0x382806060ULL, 0x00000200U},
    {0x382806134ULL, 0x00000000U},
    {0x382806138ULL, 0x00000001U},
    {0x382808000ULL, 0x00000003U},
    {0x382808004ULL, 0x00000003U},
    {0x382808008ULL, 0x00000003U},
};

static const struct s2r_reg_mask t8142_enter_clears[] = {
    {0x380768058ULL, 0x00000100U},
};

static const struct s2r_reg_mask t8142_post_gpce_clears[] = {
    {0x380768050ULL, 0x00030000U},
};

static const struct s2r_reg_val t8142_wake_writes[] = {
    {0x3882dc00cULL, 0xa050c030U},
    {0x38829bfecULL, 0x00000000U},
    {0x38829bff8ULL, 0x0000b820U},
    {0x388228000ULL, 0x00000000U},
    {0x3882b4000ULL, 0x00030000U},
    {0x38810c000ULL, 0x00000002U},
    {0x388600090ULL, 0x00000000U},
    {0x380024000ULL, 0x00004333U},
    {0x380025000ULL, 0x00005333U},
    {0x380768044ULL, 0x00080027U},
    {0x380768054ULL, 0x00080000U},
    {0x380768058ULL, 0x00080000U},
};

static const u64 t8142_save_restore_regs[] = {
    /* ClkGenAON (12) */
    0x388204018ULL, 0x388204024ULL, 0x388204058ULL, 0x388204060ULL,
    0x388204064ULL, 0x388204070ULL, 0x388204074ULL, 0x388204078ULL,
    0x38820407cULL, 0x388204080ULL, 0x388204310ULL, 0x388204314ULL,
    /* PMC (14) */
    0x3827a4000ULL, 0x382805c14ULL, 0x382805c34ULL, 0x382806000ULL,
    0x382806028ULL, 0x382806030ULL, 0x382806058ULL, 0x38280605cULL,
    0x382806060ULL, 0x382806134ULL, 0x382806138ULL, 0x382808000ULL,
    0x382808004ULL, 0x382808008ULL,
};

static const struct s2r_mmio_range t8142_extra_mmio[] = {
    {0x220000000ULL, 0x002200000ULL}, /* AMCC + MCC/DCS 0..7 */
    {0x24f000000ULL, 0x006000000ULL}, /* SoC-NI 0..5 */
    {0x580e80000ULL, 0x000010000ULL}, /* GFX / GPX PMGR */
};

static const struct s2r_soc_info s2r_soc_t8142 = {
    .chip_id = T8142,
    .name = "T8142",
    .spmi_gen = S2R_SPMI_GEN4,
    .pmu_type = S2R_PMU_ABBEY,
    .hpm_type = S2R_HPM_ACE3,
    .flags = S2R_F_WFI_C1_6 | S2R_F_APCIE_ST0_AUS5 | S2R_F_APCIE_SYS_GP_RETRY | S2R_F_SMC_PMVC |
             S2R_F_GPCE_INIT | S2R_F_KEEP_ATC0_AON | S2R_F_SART_RESTORE | S2R_F_GPIO0_RESTORE |
             S2R_F_CIO3_RESTORE | S2R_F_GFX_PS | S2R_F_PMP_RTKIT_QUIESCE | S2R_F_WDT_EXT_CTL,

    .num_cpus = 10,
    .num_ecores = 6,
    .ecore_ps_base = 0x380700000ULL,
    .pcore_ps_base = 0x380700030ULL,
    .pwrgate_base = 0x380724000ULL,
    .ecpm_pg_off = 0xa0,
    .pcpm_pg_off = 0xa8,
    .gpce_base = 0x380780000ULL,
    .gpce_has_ave = false,
    .aic_mask_base = 0x381014400ULL,
    .aic_iack_addr = 0x381040000ULL,
    .aic_mask_words = 128,

    .spmi0_base = 0x388714000ULL,
    .spmi1_base = 0x388614000ULL,
    .spmi_a0_base = 0x388908000ULL,
    .pmu_usid = 0x0e,
    .default_hpm_count = 3,
    .default_hpm_usids = {0x0c, 0x0a, 0x08},
    .spmi0_irq_en = {0x4U, 0x40000000U},
    .spmi1_irq_en = {0x4U, 0x40000000U},
    .spmi_a0_irq_en = {0x000a0800U, 0x80002820U},
    .spmi0_ctl = 0x02000001U,
    .spmi1_ctl = 0x02000001U,
    .spmi_a0_ctl = 0x02000001U,

    .aon_wake_mask_base = 0x388004008ULL,
    .aon_wake_sts_base = 0x38800402cULL,
    .aon_wake_words = 9,
    .aon_wake_last_mask = 0x00000fffU,
    .aon_wake_unmask = {
        [2] = BIT(25),           /* bit  89: MTP.DOCK.CHANNELS.AP0.IRQ (keyboard/trackpad) */
        [3] = BIT(12),           /* bit 108: MTP.OutboxNotEmpty */
        [4] = BIT(24),           /* bit 152: NUB.SPMI0.SW3 (Abbey RTC / power button) */
        [5] = BIT(8) | BIT(30),  /* bits 168/190: SMC.CPUWakeupAP + SMC.OutboxNotEmpty */
    },
    .aon_pst_commit = 0x3882d4000ULL,
    .wdt_base = 0x3882b0000ULL,
    .wdt2_base = 0x3882b8000ULL,

    .smc_mbox_base = 0x38c608000ULL,
    .smc_ctrl_base = 0x38c600000ULL,
    .smc_shmem_base = 0x38de7c000ULL,
    .sep_mbox_base = 0x30a608000ULL,
    .sep_dart_flush = 0x308b80080ULL,
    .sep_ps_addr = 0x380700c00ULL,

    .pmgr_soc_base = 0x380700000ULL,
    .pmgr_aon_base = 0x388280000ULL,
    .auto_en_soc = t8142_auto_en_soc,
    .auto_en_soc_count = ARRAY_SIZE(t8142_auto_en_soc),
    .auto_en_aon = t8142_auto_en_aon,
    .auto_en_aon_count = ARRAY_SIZE(t8142_auto_en_aon),
    .pmgr_unlocks = t8142_pmgr_unlocks,
    .pmgr_unlock_count = ARRAY_SIZE(t8142_pmgr_unlocks),
    .pmgr_wake_pmp_unlock_addr = 0x380717ff8ULL,
    .pmgr_wake_pmp_unlock_mask = BIT(17),
    .pmgr_wake_sep_unlock_addr = 0x380717fe0ULL,
    .pmgr_wake_sep_unlock_mask = BIT(12),
    .off_doms = t8142_off_doms,
    .off_doms_count = ARRAY_SIZE(t8142_off_doms),
    .wake_ps = t8142_wake_ps,
    .wake_ps_count = ARRAY_SIZE(t8142_wake_ps),
    .aon_save_ps = t8142_aon_save_ps,
    .aon_save_ps_count = ARRAY_SIZE(t8142_aon_save_ps),
    .sio_cpu_ps = 0x380700328ULL,
    .pmp_ps = 0x380700598ULL,
    .pmp_sram_ps = 0x3807005a0ULL,
    .pmp_mbox_base = 0x380e08000ULL,
    .pmp_ctrl_base = 0x380e00000ULL,

    .disp_pg_count = 3,
    .disp_pgs = {
        {0x380700428ULL, 0x38072584cULL, 0x380725870ULL, 0x00040000U}, /* DISPEXT0_CPU */
        {0x3807003b8ULL, 0x380725cccULL, 0x380725cf0ULL, 0x00040000U}, /* DISPEXT1_CPU */
        {0x380710000ULL, 0x3807251ccULL, 0x3807251f0ULL, 0U},          /* DISP0_CPU */
    },
    .disp_child_ps = t8142_disp_child_ps,
    .disp_child_ps_count = ARRAY_SIZE(t8142_disp_child_ps),
    .disp_parent_ps = t8142_disp_parent_ps,
    .disp_parent_ps_count = ARRAY_SIZE(t8142_disp_parent_ps),

    .atc_count = 2,
    .atc = {
        {
            .common_ps = 0x3807002c8ULL,
            .usb_ps = 0x3882800d0ULL,
            .aon_ps = 0x3882800c8ULL,
            .axi2af_base = 0x403050000ULL,
        },
        {
            .common_ps = 0x3807002d0ULL,
            .usb_ps = 0x3882800e0ULL,
            .aon_ps = 0x3882800d8ULL,
            .axi2af_base = 0x40b050000ULL,
        },
    },

    .apcie_gp_ps = 0x3807002f0ULL,
    .apcie_sys_gp_ps = 0x380700408ULL,
    .apcie_sys_gp_ocla_ps = 0x380700518ULL,
    .apcie_st_ps = 0x380700410ULL,
    .apcie_sys_st_ps = 0x380700520ULL,
    .apcie_sys_st_ocla_ps = 0x380700568ULL,
    .apcie_phy_sw_ps = 0x380700560ULL,
    .apcie_st0_aus5_aon_ps = 0x380700578ULL,
    .apcie_st0_aus5_ps = 0x380700580ULL,
    .ans_ps = 0x380700300ULL,
    .apcie_phy_ctrl_base = 0x48f020000ULL,
    .apcie_phy_ip_base = 0x48f040000ULL,
    .apcie_clkgen_base = 0x48d044000ULL,
    .apcie_cio3_base = 0x48d046200ULL,
    .apcie_axi2af_base = 0x48e000000ULL,
    .ans_axi2af_base = 0x483000000ULL,
    .apcie_port0_status = 0x488028804ULL,
    .sart_base = 0x485c50000ULL,
    .sart_pwr_reg = 0x485cc13e8ULL,
    .default_perst_pin = 192,

    .gpio0_ps = 0x380700120ULL,
    .gpio0_base = 0x39a000000ULL,
    .gpio0_pins = 224,
    .gpio0_clamp_addr = 0x39a000c48ULL,
    .gpio0_irq_base = 0x39a000800ULL,
    .gpio0_skip_pins = {78, 203},
    .gpio0_skip_count = 2,

    .gpx_ps = 0x580e80000ULL,
    .gfx_ps = 0x580e80110ULL,

    .amcc_base = 0x220000000ULL,
    .amcc_stride = 0x40000ULL,
    .amcc_planes = 4,
    .amcc_seq = {
        {1, 0}, {2, 2}, {1, 2}, {0, 1}, {1, 3}, {0, 0},
        {1, 1}, {2, 3}, {0, 3}, {2, 1}, {0, 2}, {2, 0},
    },
    .amcc_seq_len = 12,
    .dcs_base = 0x221000000ULL,
    .dcs_stride = 0x200000ULL,
    .dcs_channels = 8,
    .dcs_r584_channels = 8,
    .dcs_has_r100 = true,
    .dcs_zero_7a0_048 = false,
    .socni_base = 0x24f010000ULL,
    .socni_stride = 0x01000000ULL,
    .socni_count = 6,
    .socni_words = {15, 16, 28, 30, 21, 14},
    .mem_clk_reg = 0x380038000ULL,
    .mem_clk_val = 0x00030000U,

    .enter_writes = t8142_enter_writes,
    .enter_writes_count = ARRAY_SIZE(t8142_enter_writes),
    .enter_clears = t8142_enter_clears,
    .enter_clears_count = ARRAY_SIZE(t8142_enter_clears),
    .post_gpce_clears = t8142_post_gpce_clears,
    .post_gpce_clears_count = ARRAY_SIZE(t8142_post_gpce_clears),
    .wake_writes = t8142_wake_writes,
    .wake_writes_count = ARRAY_SIZE(t8142_wake_writes),
    .save_restore_regs = t8142_save_restore_regs,
    .save_restore_count = ARRAY_SIZE(t8142_save_restore_regs),
    .pmc_voter_ap = 0x382700000ULL,
    .pmc_voter_pmp = 0x382704000ULL,
    .pmc_voter_2 = 0x382708000ULL,
    .pmc_voter_3 = 0x38270c000ULL,

    .extra_mmio = t8142_extra_mmio,
    .extra_mmio_count = ARRAY_SIZE(t8142_extra_mmio),
};

static const struct s2r_soc_info *const s2r_soc_table[] = {
    &s2r_soc_t8140,
    &s2r_soc_t8142,
};

static const struct s2r_soc_info *s2r_get_soc(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(s2r_soc_table); i++) {
        if (s2r_soc_table[i]->chip_id == chip_id)
            return s2r_soc_table[i];
    }
    return NULL;
}

bool s2r_supported(void)
{
    return s2r_get_soc() != NULL;
}

size_t s2r_get_extra_mmio(const struct s2r_mmio_range **out)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc || !soc->extra_mmio) {
        if (out)
            *out = NULL;
        return 0;
    }
    if (out)
        *out = soc->extra_mmio;
    return soc->extra_mmio_count;
}

/* ==================== Saved Runtime State (preserved across S2R) ==================== */

#define S2R_MAX_SAVE_REGS    64
#define S2R_MAX_SOCNI_WORDS  256
#define S2R_MAX_DISP_CH      64
#define S2R_MAX_AON_SAVE     16
#define S2R_MAX_GPIO0_PINS   256

struct s2r_saved_state {
    u8 hpm_count;
    u8 hpm_usids[S2R_MAX_HPMS];
    u32 perst_pin;

    u32 regs_ok;
    u32 regs[S2R_MAX_SAVE_REGS];

    u32 socni_ok;
    u32 socni[S2R_MAX_SOCNI_WORDS];

    u32 amcc_ok;
    u64 amcc[8];
    u32 amcc_err[16];

    u32 gpio0_ok;
    u32 gpio0[S2R_MAX_GPIO0_PINS];

    u32 sart_ok;
    u32 sart[48];

    u32 cio3_ok;
    u32 pcie_clk;
    u32 axi_en0;
    u32 axi_en1;
    u32 cio3[64];

    u32 disp_ch_ok;
    u32 disp_ch[S2R_MAX_DISP_CH];

    u32 aon_ps_ok;
    u32 aon_ps[S2R_MAX_AON_SAVE];

    u32 gfx_ok;
    u32 gpx_ps;
    u32 gfx_ps;

    u32 smc_mid;
};

static struct s2r_saved_state s2r_state __attribute__((aligned(64)));

/* ==================== Low-level Barrier & Delay Helpers ==================== */

static inline void s2r_dsb(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void s2r_isb(void)
{
    __asm__ volatile("isb" ::: "memory");
}

static inline u64 s2r_cntpct(void)
{
    u64 v;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v));
    return v;
}

static inline u64 s2r_cntfrq(void)
{
    u64 v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}

static void s2r_delay_us(u64 us)
{
    u64 t0 = s2r_cntpct();
    u64 ticks = (s2r_cntfrq() / 1000000ULL) * us;
    while (s2r_cntpct() - t0 < ticks)
        ;
}

/* ==================== Polled SPMI (Gen-3 and Gen-4) ==================== */

static void spmi_drain_rx(enum s2r_spmi_gen gen, u64 base)
{
    u64 sts_off = (gen == S2R_SPMI_GEN4) ? 0x200ULL : 0x00ULL;
    u64 rx_off = (gen == S2R_SPMI_GEN4) ? 0x220ULL : 0x08ULL;
    u32 empty_bit = (gen == S2R_SPMI_GEN4) ? BIT(30) : BIT(24);

    for (int i = 0; i < 64; i++) {
        if (read32(base + sts_off) & empty_bit)
            break;
        (void)read32(base + rx_off);
    }
}

static u32 spmi_read_rx(enum s2r_spmi_gen gen, u64 base)
{
    u64 sts_off = (gen == S2R_SPMI_GEN4) ? 0x200ULL : 0x00ULL;
    u64 rx_off = (gen == S2R_SPMI_GEN4) ? 0x220ULL : 0x08ULL;
    u32 empty_bit = (gen == S2R_SPMI_GEN4) ? BIT(30) : BIT(24);

    for (int i = 0; i < 250000; i++) {
        if ((read32(base + sts_off) & empty_bit) == 0U)
            return read32(base + rx_off);
    }
    return 0xffffffffU;
}

static void spmi_cmd(enum s2r_spmi_gen gen, u64 base, u8 usid, u8 opc, u16 extra, const u32 *tx,
                     int tx_n, u32 *rx, int rx_n)
{
    u64 cmd_off = (gen == S2R_SPMI_GEN4) ? 0x210ULL : 0x04ULL;
    u64 en_off = (gen == S2R_SPMI_GEN4) ? 0x420ULL : 0x40ULL;

    u32 saved_en = read32(base + en_off);
    write32(base + en_off, saved_en & ~1U);
    s2r_dsb();
    spmi_drain_rx(gen, base);

    u32 cmd = ((u32)extra << 16) | BIT(15) | ((u32)usid << 8) | (u32)opc;
    write32(base + cmd_off, cmd);
    for (int i = 0; i < tx_n; i++)
        write32(base + cmd_off, tx[i]);
    s2r_dsb();

    (void)spmi_read_rx(gen, base); /* status header */
    for (int i = 0; i < rx_n; i++) {
        u32 v = spmi_read_rx(gen, base);
        if (rx)
            rx[i] = v;
    }

    if (gen == S2R_SPMI_GEN4)
        write32(base + 0x620ULL, 1U);
    else
        spmi_drain_rx(gen, base);
    write32(base + en_off, saved_en);
    s2r_dsb();
}

static void spmi_rearm_for_wake(const struct s2r_soc_info *soc)
{
    u64 sbuses[3] = {soc->spmi0_base, soc->spmi1_base, soc->spmi_a0_base};

    if (soc->spmi_gen == S2R_SPMI_GEN4) {
        for (int b = 0; b < 3; b++) {
            for (u32 o = 0x600U; o <= 0x61cU; o += 4U) {
                u32 sv = read32(sbuses[b] + o);
                if (sv)
                    write32(sbuses[b] + o, sv);
            }
            write32(sbuses[b] + 0x620ULL, 0xffffffffU);
        }
        write32(soc->spmi0_base + 0x400ULL, soc->spmi0_irq_en[0]);
        write32(soc->spmi0_base + 0x404ULL, soc->spmi0_irq_en[1]);
        write32(soc->spmi0_base + 0x420ULL, soc->spmi0_ctl);
        write32(soc->spmi1_base + 0x400ULL, soc->spmi1_irq_en[0]);
        write32(soc->spmi1_base + 0x404ULL, soc->spmi1_irq_en[1]);
        write32(soc->spmi1_base + 0x420ULL, soc->spmi1_ctl);
        write32(soc->spmi_a0_base + 0x400ULL, soc->spmi_a0_irq_en[0]);
        write32(soc->spmi_a0_base + 0x404ULL, soc->spmi_a0_irq_en[1]);
        write32(soc->spmi_a0_base + 0x420ULL, soc->spmi_a0_ctl);
    } else {
        for (int b = 0; b < 3; b++) {
            for (u32 o = 0x60U; o <= 0x80U; o += 4U) {
                u32 sv = read32(sbuses[b] + o);
                if (sv)
                    write32(sbuses[b] + o, sv);
            }
        }
        write32(soc->spmi0_base + 0x20ULL, soc->spmi0_irq_en[0]);
        write32(soc->spmi0_base + 0x40ULL, soc->spmi0_ctl);
        write32(soc->spmi1_base + 0x40ULL, soc->spmi1_ctl);
        write32(soc->spmi_a0_base + 0x20ULL, soc->spmi_a0_irq_en[0]);
        write32(soc->spmi_a0_base + 0x40ULL, soc->spmi_a0_ctl);
    }

    for (u32 i = 0; i < soc->aon_wake_words; i++)
        write32(soc->aon_wake_sts_base + (u64)i * 4ULL, 0xffffffffU);
    s2r_dsb();
}

/* ==================== PMU Helpers (Baku / Abbey) ==================== */

static void pmu_write8(const struct s2r_soc_info *soc, u16 reg, u8 val)
{
    u32 w = val;
    spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x30U, reg, &w, 1, NULL, 0);
}

static u8 pmu_read8(const struct s2r_soc_info *soc, u16 reg)
{
    u32 w = 0;
    spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x38U, reg, NULL, 0, &w, 1);
    return (u8)(w & 0xffU);
}

static void pmu_set_boot_stage(const struct s2r_soc_info *soc, u8 stage)
{
    u16 reg = (soc->pmu_type == S2R_PMU_ABBEY) ? 0xf801U : 0xf701U;
    pmu_write8(soc, reg, stage);
}

static void pmu_clear_rtc_alarm(const struct s2r_soc_info *soc)
{
    if (soc->pmu_type == S2R_PMU_ABBEY) {
        pmu_write8(soc, 0x2000U, 0x02U);
    } else {
        pmu_write8(soc, 0xf80cU, 0xffU);
        pmu_write8(soc, 0xf800U, 0x01U);
    }
}

static void pmu_arm_rtc_delta(const struct s2r_soc_info *soc, u32 secs)
{
    if (soc->pmu_type == S2R_PMU_ABBEY) {
        /* Abbey 0x2002..0x2007 is a 6-byte latched counter: read from 0x2002 to latch seconds. */
        u32 rx[2] = {0, 0};
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x3dU, 0x2002U, NULL, 0, rx, 2);
        u32 now = (rx[0] >> 16) | ((rx[1] & 0xffffU) << 16);
        u32 target = now + secs;
        pmu_write8(soc, 0x2000U, 0x02U);
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x33U, 0x2008U, &target, 1, NULL,
                 0);
        pmu_write8(soc, 0x200eU, 0x00U);
        pmu_write8(soc, 0x2000U, 0x41U);
    } else {
        u32 rx[2] = {0, 0};
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x3dU, 0xf802U, NULL, 0, rx, 2);
        u32 now = (rx[0] >> 16) | ((rx[1] & 0xffffU) << 16);
        u32 target = now + secs;
        pmu_write8(soc, 0xf80cU, 0xffU);
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x33U, 0xf808U, &target, 1, NULL,
                 0);
        pmu_write8(soc, 0xf80eU, 0x00U);
        pmu_write8(soc, 0xf800U, 0x41U);
    }
}

static void pmu_ensure_rtc_margin(const struct s2r_soc_info *soc, u32 fallback_secs, u32 min_secs)
{
    u16 ctrl_reg = (soc->pmu_type == S2R_PMU_ABBEY) ? 0x2000U : 0xf800U;
    u16 cnt_reg = (soc->pmu_type == S2R_PMU_ABBEY) ? 0x2002U : 0xf802U;
    u16 alm_reg = (soc->pmu_type == S2R_PMU_ABBEY) ? 0x2008U : 0xf808U;

    u8 ctrl = pmu_read8(soc, ctrl_reg);
    if (fallback_secs && !(ctrl & 0x40U)) {
        pmu_arm_rtc_delta(soc, fallback_secs);
        return;
    }
    if (ctrl & 0x40U) {
        u32 rx[2] = {0, 0};
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x3dU, cnt_reg, NULL, 0, rx, 2);
        u32 now = (rx[0] >> 16) | ((rx[1] & 0xffffU) << 16);
        u32 alarm = 0;
        spmi_cmd(soc->spmi_gen, soc->spmi0_base, soc->pmu_usid, 0x3bU, alm_reg, NULL, 0, &alarm, 1);
        if ((s32)(alarm - now) < (s32)min_secs)
            pmu_arm_rtc_delta(soc, min_secs);
    } else if (soc->pmu_type == S2R_PMU_ABBEY && (ctrl & 0x02U)) {
        pmu_arm_rtc_delta(soc, min_secs);
    }
}

/* ==================== HPM Helpers (ACE2 / ACE3 over SPMI-A0) ==================== */

static void hpm_wakeup(const struct s2r_soc_info *soc, u8 usid)
{
    spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, 0x13U, 0, NULL, 0, NULL, 0);
    s2r_delay_us(15000);
}

static int hpm_select_page(const struct s2r_soc_info *soc, u8 usid, u8 page)
{
    u8 poll_opc = (soc->hpm_type == S2R_HPM_ACE3) ? 0x60U : 0x20U;
    spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, (u8)(0x80U | (page & 0x7fU)),
             (u16)((u16)page << 8), NULL, 0, NULL, 0);
    for (int i = 0; i < 100; i++) {
        u32 st = 0;
        spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, poll_opc, 0x0000U, NULL, 0, &st, 1);
        if ((st & 0xffU) == page)
            return 1;
        s2r_delay_us(1000);
    }
    return 0;
}

static void hpm_write(const struct s2r_soc_info *soc, u8 usid, u8 page, const u32 *data, int nbytes)
{
    u16 ext_reg = (soc->hpm_type == S2R_HPM_ACE3) ? 0x00a0U : 0x0020U;
    int tx_n = (nbytes + 3) / 4;
    (void)hpm_select_page(soc, usid, page);
    spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, (u8)(0x00U | ((u32)(nbytes - 1) & 0xfU)),
             ext_reg, data, tx_n, NULL, 0);
    if (soc->hpm_type == S2R_HPM_ACE3) {
        spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, (u8)(0x80U | page), (u16)((u16)page << 8),
                 NULL, 0, NULL, 0);
    }
}

static u32 hpm_read4(const struct s2r_soc_info *soc, u8 usid, u8 page)
{
    (void)hpm_select_page(soc, usid, page);
    if (soc->hpm_type == S2R_HPM_ACE3) {
        u32 len = 0;
        spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, 0x7fU, 0x001fU, NULL, 0, &len, 1);
    }
    u32 val = 0;
    spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usid, 0x23U, 0x0020U, NULL, 0, &val, 1);
    return val;
}

static u8 hpm_list(const struct s2r_soc_info *soc, u8 out[S2R_MAX_HPMS])
{
    if (s2r_state.hpm_count > 0) {
        for (u8 i = 0; i < s2r_state.hpm_count; i++)
            out[i] = s2r_state.hpm_usids[i];
        return s2r_state.hpm_count;
    }
    for (u8 i = 0; i < soc->default_hpm_count; i++)
        out[i] = soc->default_hpm_usids[i];
    return soc->default_hpm_count;
}

static void hpm_all_ssps3_and_sleep(const struct s2r_soc_info *soc)
{
    u8 usids[S2R_MAX_HPMS];
    u8 n = hpm_list(soc, usids);
    u32 d = 3U;             /* S3 */
    u32 cmd = 0x53505353U;  /* 'SSPS' */

    for (u8 i = 0; i < n; i++) {
        hpm_wakeup(soc, usids[i]);
        hpm_write(soc, usids[i], 0x09U, &d, 1);
        hpm_write(soc, usids[i], 0x08U, &cmd, 4);
        for (int t = 0; t < 100; t++) {
            s2r_delay_us(1000);
            if (hpm_read4(soc, usids[i], 0x08U) == 0U)
                break;
        }
        spmi_cmd(soc->spmi_gen, soc->spmi_a0_base, usids[i], 0x11U, 0, NULL, 0, NULL, 0);
    }
}

void s2r_wake_hpm_s0(void)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
        return;

    u8 usids[S2R_MAX_HPMS];
    u8 n = hpm_list(soc, usids);
    u32 d = 0U;             /* S0 */
    u32 cmd = 0x53505353U;  /* 'SSPS' */
    u32 pending = (1U << n) - 1U;

    for (u8 i = 0; i < n; i++) {
        hpm_wakeup(soc, usids[i]);
        hpm_write(soc, usids[i], 0x09U, &d, 1);
        hpm_write(soc, usids[i], 0x08U, &cmd, 4);
    }
    for (int t = 0; t < 150 && pending; t++) {
        s2r_delay_us(200);
        for (u8 i = 0; i < n; i++) {
            if ((pending & BIT(i)) && hpm_read4(soc, usids[i], 0x08U) == 0U)
                pending &= ~BIT(i);
        }
    }
    s2r_delay_us(5000);
}

/* ==================== PMGR Helpers ==================== */

static int pmgr_lower(u64 addr)
{
    u32 v = read32(addr);
    if (((v >> 4) & 0xfU) == 0U && (v & 0xfU) == 0U)
        return 1;
    if (v & BIT(28)) {
        write32(addr, v & ~(BIT(28) | 0x300U));
        s2r_dsb();
        (void)read32(addr);
        v = read32(addr);
    }
    write32(addr, (v & ~0xfU) | 0x300U);
    s2r_dsb();
    for (int t = 0; t < 200000; t++) {
        u32 rv = read32(addr);
        if (((rv >> 4) & 0xfU) == 0U && !(rv & BIT(23)))
            return 1;
    }
    return (((read32(addr) >> 4) & 0xfU) == 0U) ? 1 : 0;
}

static int pmgr_raise(u64 addr)
{
    u32 v = read32(addr);
    if (((v >> 4) & 0xfU) == 0xfU)
        return 1;
    write32(addr, (v & ~(0x30fU | BIT(28))) | 0xfU);
    s2r_dsb();
    for (int t = 0; t < 200000; t++) {
        u32 rv = read32(addr);
        if (((rv >> 4) & 0xfU) == 0xfU && !(rv & BIT(23)))
            return 1;
    }
    return (((read32(addr) >> 4) & 0xfU) == 0xfU) ? 1 : 0;
}

static void pmgr_arm_auto_enable_one(u64 pa)
{
    u32 v = read32(pa);
    if (((v >> 4) & 0xfU) != 0U && !(v & BIT(28))) {
        u32 vc = v & ~0x300U;
        write32(pa, vc);
        s2r_dsb();
        (void)read32(pa);
        write32(pa, vc | BIT(28));
        s2r_dsb();
    }
}

static void pmgr_arm_auto_enable(const struct s2r_soc_info *soc)
{
    for (u32 i = 0; i < soc->auto_en_soc_count; i++)
        pmgr_arm_auto_enable_one(soc->pmgr_soc_base + soc->auto_en_soc[i]);
    for (u32 i = 0; i < soc->auto_en_aon_count; i++)
        pmgr_arm_auto_enable_one(soc->pmgr_aon_base + soc->auto_en_aon[i]);
}

/* ==================== Polled Mailbox / SMC / RTKit / SEP Helpers ==================== */

static void mbox_send(u64 mbox, u64 m0, u64 m1)
{
    for (int t = 0; t < 200000; t++) {
        if ((read32(mbox + 0x110ULL) & BIT(16)) == 0U)
            break;
    }
    write64(mbox + 0x800ULL, m0);
    write64(mbox + 0x808ULL, m1);
    s2r_dsb();
}

static void smc_handle_bg_rx(u64 mbox, u64 r0, u64 r1)
{
    u32 ep = (u32)(r1 & 0xffULL);
    if (ep == 2U && (r0 >> 52) == 5ULL)
        mbox_send(mbox, r0, 2ULL);
    else if (ep == 4U && ((r0 >> 52) == 8ULL || (r0 >> 52) == 0xcULL))
        mbox_send(mbox, r0, 4ULL);
}

static void smc_drain_rx(u64 mbox)
{
    for (int i = 0; i < 64 && !(read32(mbox + 0x114ULL) & BIT(17)); i++) {
        u64 r0 = read64(mbox + 0x830ULL);
        u64 r1 = read64(mbox + 0x838ULL);
        smc_handle_bg_rx(mbox, r0, r1);
    }
}

static int smc_write_key32(const struct s2r_soc_info *soc, u32 key, u32 val)
{
    u64 mbox = soc->smc_mbox_base;
    u64 shmem = soc->smc_shmem_base;
    u32 mid = ++s2r_state.smc_mid;

    write32(shmem, val);
    dc_civac_range((void *)shmem, 64);
    s2r_dsb();

    u64 m0 = ((u64)key << 32) | (4ULL << 16) | (((u64)(mid & 0xfU)) << 12) | 0x11ULL;
    mbox_send(mbox, m0, 0x20ULL);

    u64 t0 = s2r_cntpct();
    u64 lim = s2r_cntfrq() * 2ULL;
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mbox + 0x114ULL) & BIT(17)) == 0U) {
            u64 r0 = read64(mbox + 0x830ULL);
            u64 r1 = read64(mbox + 0x838ULL);
            if ((r1 & 0xffULL) == 0x20ULL && (r0 & 0xffULL) != 0x18ULL)
                return (r0 & 0xffULL) == 0ULL;
            smc_handle_bg_rx(mbox, r0, r1);
        }
    }
    return 0;
}

static int smc_read_key(const struct s2r_soc_info *soc, u32 key, u32 len)
{
    u64 mbox = soc->smc_mbox_base;
    u32 mid = ++s2r_state.smc_mid;

    u64 m0 = ((u64)key << 32) | ((u64)len << 16) | (((u64)(mid & 0xfU)) << 12) | 0x10ULL;
    mbox_send(mbox, m0, 0x20ULL);

    u64 t0 = s2r_cntpct();
    u64 lim = s2r_cntfrq() * 2ULL;
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mbox + 0x114ULL) & BIT(17)) == 0U) {
            u64 r0 = read64(mbox + 0x830ULL);
            u64 r1 = read64(mbox + 0x838ULL);
            if ((r1 & 0xffULL) == 0x20ULL && (r0 & 0xffULL) != 0x18ULL)
                return (r0 & 0xffULL) == 0ULL;
            smc_handle_bg_rx(mbox, r0, r1);
        }
    }
    return 0;
}

static void smc_wait_ap_pwr_state(const struct s2r_soc_info *soc, u64 msg)
{
    u64 mbox = soc->smc_mbox_base;
    mbox_send(mbox, msg, 0ULL);
    u64 t0 = s2r_cntpct();
    u64 lim = s2r_cntfrq() * 2ULL;
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mbox + 0x114ULL) & BIT(17)) == 0U) {
            u64 r0 = read64(mbox + 0x830ULL);
            u64 r1 = read64(mbox + 0x838ULL);
            if ((r1 & 0xffULL) == 0ULL && r0 == msg)
                break;
            smc_handle_bg_rx(mbox, r0, r1);
        }
    }
}

static void rtkit_quiesce_polled(u64 mb, u64 ctrl, u64 ap_state, u64 iop_state)
{
    for (int i = 0; i < 64 && !(read32(mb + 0x114ULL) & BIT(17)); i++) {
        (void)read64(mb + 0x830ULL);
        (void)read64(mb + 0x838ULL);
    }
    mbox_send(mb, (0xbULL << 52) | ap_state, 0ULL);
    u64 t0 = s2r_cntpct();
    u64 lim = s2r_cntfrq() / 2ULL;
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mb + 0x114ULL) & BIT(17)) == 0U) {
            u64 r0 = read64(mb + 0x830ULL);
            u64 r1 = read64(mb + 0x838ULL);
            u32 ep = (u32)(r1 & 0xffULL);
            if (ep == 0U && r0 == ((0xbULL << 52) | ap_state))
                break;
            if (ep == 2U || ep == 4U || ep == 7U)
                mbox_send(mb, r0, ep);
        }
    }
    mbox_send(mb, (0x6ULL << 52) | iop_state, 0ULL);
    t0 = s2r_cntpct();
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mb + 0x114ULL) & BIT(17)) == 0U) {
            u64 r0 = read64(mb + 0x830ULL);
            u64 r1 = read64(mb + 0x838ULL);
            u32 ep = (u32)(r1 & 0xffULL);
            if (ep == 0U && r0 == ((0x7ULL << 52) | iop_state))
                break;
            if (ep == 2U || ep == 4U || ep == 7U)
                mbox_send(mb, r0, ep);
        }
    }
    write32(mb + 0x114ULL, 0x00021100U);
    write32(ctrl + 0x44ULL, 0U);
    s2r_dsb();
    write32(ctrl + 0x44ULL, 0U);
    s2r_dsb();
}

static void sep_sleep_polled(const struct s2r_soc_info *soc)
{
    if (!soc->sep_mbox_base || !soc->sep_ps_addr)
        return;
    if (((read32(soc->sep_ps_addr) >> 4) & 0xfU) == 0U)
        return;

    u64 mb = soc->sep_mbox_base;
    if (soc->sep_dart_flush) {
        write32(soc->sep_dart_flush, 0x0000a102U);
        s2r_dsb();
    }
    mbox_send(mb, 0x020c0800ULL, 0ULL); /* cntl Sleep 0x0C param=2 tag=8 */

    int got_ack = 0;
    u64 t0 = s2r_cntpct();
    u64 lim = s2r_cntfrq();
    while (s2r_cntpct() - t0 < lim) {
        if ((read32(mb + 0x114ULL) & BIT(17)) == 0U) {
            u64 m0 = read64(mb + 0x830ULL);
            (void)read64(mb + 0x838ULL);
            u32 ep = (u32)(m0 & 0xffULL);
            u32 tag = (u32)((m0 >> 8) & 0xffULL);
            u32 op = (u32)((m0 >> 16) & 0xffULL);
            if (ep == 0U && tag == 8U && op == 1U) {
                got_ack = 1;
                break;
            } else if (ep >= 0x10U && op != 0x1dU && op != 0x1eU && op != 0x1fU) {
                /* Strict read-only NACK (EINVAL) so SEP never writes NVRAM/xarm */
                u64 bank = (m0 >> 40) & 1ULL;
                u64 nack = (u64)ep | ((u64)tag << 8) | (0x16ULL << 16) | (bank << 40);
                mbox_send(mb, nack, 0ULL);
            }
        }
    }
    if (got_ack) {
        write32(mb + 0x114ULL, 0x00021100U);
        s2r_dsb();
        for (int i = 0; i < 50; i++) {
            s2r_delay_us(10000);
            if (((read32(soc->sep_ps_addr) >> 4) & 0xfU) == 0U)
                break;
        }
    }
}

/* ==================== CPU / GPCE0 / Core Deep-WFI ==================== */

static void gpce_init_engine(const struct s2r_soc_info *soc)
{
    if (!(soc->flags & S2R_F_GPCE_INIT))
        return;
    write32(soc->gpce_base + 0x08ULL, 0x00000305U);
    write32(soc->gpce_base + 0x0cULL, 0x00000305U);
    write32(soc->gpce_base + 0x10ULL, 0x00000001U);
    write32(soc->gpce_base + 0x24ULL, 0xfffffffcU);
    s2r_dsb();
}

bool s2r_cpu_is_phys_off(int cid)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc || cid < 0 || (u32)cid >= soc->num_cpus)
        return true;

    u64 addr = ((u32)cid < soc->num_ecores)
                   ? (soc->ecore_ps_base + (u64)cid * 8ULL)
                   : (soc->pcore_ps_base + (u64)((u32)cid - soc->num_ecores) * 8ULL);
    return (((read32(addr) >> 4) & 0xfU) == 0U);
}

void s2r_prep_cpu_on(int cid)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc || cid < 0 || (u32)cid >= soc->num_cpus)
        return;

    /* Clear per-core CPM power-gate wake bit so core stays awake in WFE before launch */
    u64 pg_core = soc->pwrgate_base + (u64)cid * 0x10ULL;
    write32(pg_core, read32(pg_core) & ~BIT(31));
    s2r_dsb();

    if ((u32)cid < soc->num_ecores) {
        /* Ensure EACC complex is requested ON before launching an E-core */
        if ((read32(soc->gpce_base) & 0x0fU) != 0x0fU) {
            write32(soc->gpce_base, 0x0fU);
            s2r_dsb();
            s2r_delay_us(50);
            for (int t = 0; t < 500 && (read32(soc->gpce_base) & 0x0fU) != 0x0fU; t++)
                s2r_delay_us(10);
            s2r_delay_us(200);
        }
    }
}

void s2r_arm_core_pwrgate(int cid)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc || cid < 0 || (u32)cid >= soc->num_cpus)
        return;

    u64 pg_core = soc->pwrgate_base + (u64)cid * 0x10ULL;
    write32(pg_core, read32(pg_core) | BIT(31));
    write32(soc->pwrgate_base + soc->ecpm_pg_off,
            read32(soc->pwrgate_base + soc->ecpm_pg_off) | BIT(31));
    write32(soc->pwrgate_base + soc->pcpm_pg_off,
            read32(soc->pwrgate_base + soc->pcpm_pg_off) | BIT(31));
    s2r_dsb();
}

static void s2r_arm_all_pwrgates(const struct s2r_soc_info *soc)
{
    for (u32 i = 0; i < soc->num_cpus; i++) {
        u64 a = soc->pwrgate_base + (u64)i * 0x10ULL;
        write32(a, read32(a) | BIT(31));
    }
    write32(soc->pwrgate_base + soc->ecpm_pg_off,
            read32(soc->pwrgate_base + soc->ecpm_pg_off) | BIT(31));
    write32(soc->pwrgate_base + soc->pcpm_pg_off,
            read32(soc->pwrgate_base + soc->pcpm_pg_off) | BIT(31));
    s2r_dsb();
}

void __attribute__((noinline, noreturn)) s2r_core_sleep(void)
{
    const struct s2r_soc_info *soc = s2r_get_soc();

    __asm__ volatile("msr daifset, #0xf" ::: "memory");

    if (in_el2()) {
        msr(HCR_EL2, HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO |
                         HCR_FMO);
        msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, 0);
    }
    msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    s2r_isb();

    if (soc && (soc->flags & S2R_F_WFI_C1_6)) {
        u64 v16 = 0;
        __asm__ volatile("mrs %0, s3_5_c15_c1_6" : "=r"(v16));
        v16 |= 0x1c000000ULL;
        __asm__ volatile("msr s3_5_c15_c1_6, %0\nisb\n" ::"r"(v16) : "memory");
    }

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

    u64 iack = soc ? soc->aic_iack_addr : 0;
    for (;;) {
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
        __asm__ volatile("dsb sy\nisb\nwfi\n" ::: "memory");
        if (iack)
            (void)read32(iack);
        __asm__ volatile("msr s3_5_c15_c1_1, %0\n" ::"r"(one) : "memory");
    }
}

/* ==================== Cold-Boot State Save ==================== */

static void s2r_discover_adt_params(const struct s2r_soc_info *soc)
{
    if (!adt)
        return;

    /* Discover SPMI-A0 HPM USIDs */
    int spmi_node = adt_path_offset(adt, "/arm-io/nub-spmi-a0");
    if (spmi_node >= 0) {
        u8 count = 0;
        int child = spmi_node;
        ADT_FOREACH_CHILD(adt, child)
        {
            const char *name = adt_get_name(adt, child);
            if (!name || memcmp(name, "hpm", 3) != 0)
                continue;
            u32 len = 0;
            const u8 *reg = adt_getprop(adt, child, "reg", &len);
            if (!reg || len < 1)
                continue;
            if (count < S2R_MAX_HPMS)
                s2r_state.hpm_usids[count++] = reg[0] & 0x0fU;
        }
        if (count > 0)
            s2r_state.hpm_count = count;
    }

    /* Discover PCIe port 0 PERST# GPIO pin from ADT function-reset if present */
    s2r_state.perst_pin = soc->default_perst_pin;
    static const char *const bridge_paths[] = {
        "/arm-io/apcie/pci-bridge0",
        "/arm-io/apcie0/pci-bridge0",
    };
    for (size_t i = 0; i < ARRAY_SIZE(bridge_paths); i++) {
        int bnode = adt_path_offset(adt, bridge_paths[i]);
        if (bnode < 0)
            continue;
        u32 fn[4];
        if (ADT_GETPROP_ARRAY(adt, bnode, "function-reset", fn) >= 12) {
            s2r_state.perst_pin = fn[2] & 0xffffU;
            break;
        }
    }
}

static bool s2r_pin_skipped(const struct s2r_soc_info *soc, u32 pin)
{
    for (u32 i = 0; i < soc->gpio0_skip_count; i++) {
        if (soc->gpio0_skip_pins[i] == pin)
            return true;
    }
    return false;
}

void s2r_save_cold(void)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
        return;

    s2r_discover_adt_params(soc);

    if ((soc->flags & S2R_F_SART_RESTORE) && !s2r_state.sart_ok && soc->ans_ps &&
        (((read32(soc->ans_ps) >> 4) & 0xfU) == 0xfU)) {
        for (u32 i = 0; i < 16U; i++) {
            s2r_state.sart[i] = read32(soc->sart_base + (u64)i * 4ULL);
            s2r_state.sart[16U + i] = read32(soc->sart_base + 0x40ULL + (u64)i * 4ULL);
            s2r_state.sart[32U + i] = read32(soc->sart_base + 0x80ULL + (u64)i * 4ULL);
        }
        s2r_state.sart_ok = 1;
    }

    if ((soc->flags & S2R_F_GPIO0_RESTORE) && !s2r_state.gpio0_ok && soc->gpio0_ps &&
        (((read32(soc->gpio0_ps) >> 4) & 0xfU) == 0xfU)) {
        u32 n = min(soc->gpio0_pins, (u32)S2R_MAX_GPIO0_PINS);
        for (u32 pin = 0; pin < n; pin++) {
            if (s2r_pin_skipped(soc, pin))
                continue;
            s2r_state.gpio0[pin] = read32(soc->gpio0_base + (u64)pin * 4ULL);
        }
        s2r_state.gpio0_ok = 1;
    }

    if (soc->save_restore_regs && !s2r_state.regs_ok) {
        u32 n = min(soc->save_restore_count, (u32)S2R_MAX_SAVE_REGS);
        for (u32 i = 0; i < n; i++)
            s2r_state.regs[i] = read32(soc->save_restore_regs[i]);
        s2r_state.regs_ok = 1;
    }

    if (soc->socni_count && !s2r_state.socni_ok) {
        u32 idx = 0;
        for (u32 ni = 0; ni < soc->socni_count; ni++) {
            u64 base = soc->socni_base + (u64)ni * soc->socni_stride;
            for (u32 w = 0; w < soc->socni_words[ni] && idx < S2R_MAX_SOCNI_WORDS; w++, idx++)
                s2r_state.socni[idx] = read32(base + (u64)w * 4ULL);
        }
        s2r_state.socni_ok = 1;
    }

    if (soc->amcc_planes && !s2r_state.amcc_ok) {
        u32 pl_max = min(soc->amcc_planes, 8U);
        for (u32 pl = 0; pl < pl_max; pl++) {
            s2r_state.amcc[pl] = read64(soc->amcc_base + (u64)pl * soc->amcc_stride + 0x28000ULL);
            u64 err = soc->amcc_base + (u64)pl * soc->amcc_stride + 0x200ULL;
            s2r_state.amcc_err[pl * 2] = read32(err);
            s2r_state.amcc_err[pl * 2 + 1] = read32(err + 4ULL);
        }
        s2r_state.amcc_ok = 1;
    }

    dc_civac_range(&s2r_state, sizeof(s2r_state));
    s2r_dsb();
}

/* ==================== APCIE / ANS Teardown & Restore ==================== */

static void s2r_apcie_shutdown(const struct s2r_soc_info *soc)
{
    if (!soc->apcie_gp_ps)
        return;

    if (((read32(soc->apcie_gp_ps) >> 4) & 0xfU) != 0U) {
        (void)pmgr_raise(soc->apcie_gp_ps);
        (void)pmgr_raise(soc->apcie_sys_gp_ps);
        (void)pmgr_raise(soc->apcie_st_ps);
        (void)pmgr_raise(soc->apcie_sys_st_ps);

        if ((soc->flags & S2R_F_CIO3_RESTORE) && !s2r_state.cio3_ok && soc->apcie_cio3_base) {
            s2r_state.pcie_clk = read32(soc->apcie_clkgen_base);
            s2r_state.axi_en0 = read32(soc->apcie_axi2af_base + 0x104ULL);
            s2r_state.axi_en1 = read32(soc->apcie_axi2af_base + 0x108ULL);
            for (u32 i = 0; i < 64U; i++)
                s2r_state.cio3[i] = read32(soc->apcie_cio3_base + (u64)i * 4ULL);
            s2r_state.cio3_ok = 1;
            dc_civac_range(&s2r_state, sizeof(s2r_state));
            s2r_dsb();
        }

        /* 1. Shut down Gen-4 APCIE PHY */
        if (soc->apcie_phy_sw_ps && (((read32(soc->apcie_phy_sw_ps) >> 4) & 0xfU) != 0U)) {
            (void)pmgr_raise(soc->apcie_phy_sw_ps);
            if (soc->flags & S2R_F_APCIE_ST0_AUS5) {
                (void)pmgr_raise(soc->apcie_st0_aus5_aon_ps);
                (void)pmgr_raise(soc->apcie_st0_aus5_ps);
            }
            const u64 ctrl = soc->apcie_phy_ctrl_base;
            const u64 run = soc->apcie_phy_ctrl_base + 4ULL;
            const u64 phy_ip = soc->apcie_phy_ip_base;

            write32(ctrl, read32(ctrl) | BIT(27));
            s2r_dsb();
            s2r_delay_us(10);

            write32(phy_ip + 0x38ULL, read32(phy_ip + 0x38ULL) & ~(3U << 26));
            write32(phy_ip + 0x8cULL, read32(phy_ip + 0x8cULL) | (0xfU << 24));
            s2r_dsb();
            s2r_delay_us(5);

            write32(ctrl, read32(ctrl) | BIT(4)); /* RESET */
            s2r_dsb();
            s2r_delay_us(2);

            write32(ctrl, read32(ctrl) & ~BIT(1)); /* CLK1REQ = 0 */
            s2r_dsb();
            for (int t = 0; t < 5000 && (read32(ctrl) & BIT(3)); t++)
                s2r_delay_us(10);
            s2r_delay_us(2);

            write32(ctrl, read32(ctrl) & ~BIT(0)); /* CLK0REQ = 0 */
            s2r_dsb();
            for (int t = 0; t < 5000 && (read32(ctrl) & BIT(2)); t++)
                s2r_delay_us(10);
            s2r_delay_us(2);

            if (soc->flags & S2R_F_APCIE_ST0_AUS5) {
                (void)pmgr_lower(soc->apcie_st0_aus5_ps);
                (void)pmgr_lower(soc->apcie_st0_aus5_aon_ps);
            }

            write32(ctrl, read32(ctrl) & ~BIT(27));
            s2r_dsb();
            s2r_delay_us(10);

            write32(run, read32(run) & ~BIT(4));
            write32(run, read32(run) & ~BIT(0));
            s2r_dsb();
        } else if (soc->flags & S2R_F_APCIE_ST0_AUS5) {
            (void)pmgr_lower(soc->apcie_st0_aus5_ps);
            (void)pmgr_lower(soc->apcie_st0_aus5_aon_ps);
        }
        if (soc->apcie_phy_sw_ps)
            (void)pmgr_lower(soc->apcie_phy_sw_ps);

        /* 2. Shut down pcieclkgen PLL */
        if (soc->apcie_clkgen_base) {
            u64 clk = soc->apcie_clkgen_base;
            write32(clk, (read32(clk) | (3U << 3)) & ~BIT(5));
            write32(clk, (read32(clk) | BIT(1)) & ~BIT(0));
            s2r_dsb();
            for (int t = 0; t < 200 && (read32(clk) & BIT(31)); t++)
                s2r_delay_us(100);
            write32(clk, read32(clk) | BIT(2));
            write32(clk, (read32(clk) & ~BIT(1)) | BIT(0));
            s2r_dsb();
        }

        (void)pmgr_lower(soc->apcie_sys_st_ps);
        (void)pmgr_lower(soc->apcie_st_ps);

        /* 3. Disable APCIE AXI2AF bridge before lowering APCIE_SYS_GP/GP */
        if (soc->apcie_axi2af_base) {
            write32(soc->apcie_axi2af_base + 0x104ULL,
                    read32(soc->apcie_axi2af_base + 0x104ULL) & ~1U);
            write32(soc->apcie_axi2af_base + 0x108ULL,
                    read32(soc->apcie_axi2af_base + 0x108ULL) & ~7U);
            s2r_dsb();
        }

        (void)pmgr_lower(soc->apcie_sys_gp_ps);
        (void)pmgr_lower(soc->apcie_gp_ps);
    } else if (soc->flags & S2R_F_APCIE_ST0_AUS5) {
        (void)pmgr_lower(soc->apcie_st0_aus5_ps);
        (void)pmgr_lower(soc->apcie_st0_aus5_aon_ps);
    }

    /* Disable ANS AXI2AF bridge before lowering PS_ANS */
    if (soc->ans_ps) {
        if (((read32(soc->ans_ps) >> 4) & 0xfU) != 0U && soc->ans_axi2af_base) {
            (void)pmgr_raise(soc->ans_ps);
            write32(soc->ans_axi2af_base + 0x104ULL, read32(soc->ans_axi2af_base + 0x104ULL) & ~1U);
            write32(soc->ans_axi2af_base + 0x108ULL, read32(soc->ans_axi2af_base + 0x108ULL) & ~7U);
            s2r_dsb();
        }
        (void)pmgr_lower(soc->ans_ps);
    }
}

/* ==================== System Suspend Preparation & Entry ==================== */

void s2r_prepare_system_suspend(u32 fallback_wake_secs)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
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
        s2r_delay_us(50000);

    /* Wait for all secondary CPUs to physically power OFF before touching GPCE0_E */
    for (int t = 0; t < 500; t++) {
        bool any_on = false;
        for (u32 i = 0; i < soc->num_cpus; i++) {
            if ((int)i != boot_cpu_idx && !s2r_cpu_is_phys_off((int)i)) {
                any_on = true;
                break;
            }
        }
        if (!any_on)
            break;
        s2r_delay_us(1000);
    }

    /* Drop GPCE0_E now that all E-cores are physically OFF */
    gpce_init_engine(soc);
    if (read32(soc->gpce_base) & 0x1fU) {
        write32(soc->gpce_base, 0U);
        s2r_dsb();
        for (int t = 0; t < 500 && (read32(soc->gpce_base) & 0x1fU); t++)
            s2r_delay_us(200);
    }

    pmu_ensure_rtc_margin(soc, fallback_wake_secs, 4U);
}

void s2r_enter(bool do_ssps, bool do_smc_sleep, u32 extra_wake_w4)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
        s2r_core_sleep();

    __asm__ volatile("msr daifset, #0xf" ::: "memory");
    s2r_isb();

    /* 1. Arm all core + CPM power-gate wake bits & PMGR PS_AUTO_ENABLE */
    s2r_arm_all_pwrgates(soc);
    pmgr_arm_auto_enable(soc);

    /* 2. Optional HPM SSPS=3 + SPMI SLEEP */
    if (do_ssps)
        hpm_all_ssps3_and_sleep(soc);

    /* 3. Early SMC MBSE='slpw' (+ optional pmVC) */
    if (do_smc_sleep && soc->smc_ctrl_base && (read32(soc->smc_ctrl_base + 0x44ULL) & 0x10U)) {
        smc_drain_rx(soc->smc_mbox_base);
        (void)smc_write_key32(soc, 0x4d425345U, 0x736c7077U); /* 'MBSE' = 'slpw' */
        if (soc->flags & S2R_F_SMC_PMVC) {
            s2r_delay_us(45000);
            (void)smc_write_key32(soc, 0x706d5643U, 0x00000101U); /* 'pmVC' */
        }
    }

    /* 4. Sleep SEP if awake (strict zero-brick read-only NACK on xarm) */
    sep_sleep_polled(soc);

    /* 5. Unlock PMGR PS / GAPF write-disable locks */
    for (u32 i = 0; i < soc->pmgr_unlock_count; i++) {
        u64 a = soc->pmgr_unlocks[i].addr;
        write32(a, read32(a) & ~soc->pmgr_unlocks[i].clear_mask);
    }
    s2r_dsb();

    /* 6. Disarm WDT0 and configure AON_WAKE */
    write32(soc->wdt_base + 0x00ULL, 0U);
    write32(soc->wdt_base + 0x10ULL, 0U);
    {
        u32 wmask[S2R_MAX_WAKE_WORDS];
        for (u32 i = 0; i < soc->aon_wake_words; i++)
            wmask[i] = (i == soc->aon_wake_words - 1U) ? soc->aon_wake_last_mask : 0xffffffffU;
        for (u32 i = 0; i < soc->aon_wake_words; i++)
            wmask[i] &= ~soc->aon_wake_unmask[i];
        if (soc->aon_wake_words > 4U)
            wmask[4] &= ~extra_wake_w4;
        for (u32 i = 0; i < soc->aon_wake_words; i++)
            write32(soc->aon_wake_mask_base + (u64)i * 4ULL, wmask[i]);
        for (u32 i = 0; i < soc->aon_wake_words; i++)
            write32(soc->aon_wake_sts_base + (u64)i * 4ULL, 0xffffffffU);
        s2r_dsb();
    }

    /* 7. Save active display child & OS-managed AON PMGR states once before lowering */
    if (soc->disp_child_ps && !s2r_state.disp_ch_ok) {
        u32 n = min(soc->disp_child_ps_count, (u32)S2R_MAX_DISP_CH);
        for (u32 i = 0; i < n; i++)
            s2r_state.disp_ch[i] = read32(soc->disp_child_ps[i]);
        s2r_state.disp_ch_ok = 1;
    }
    if (soc->aon_save_ps && !s2r_state.aon_ps_ok) {
        u32 n = min(soc->aon_save_ps_count, (u32)S2R_MAX_AON_SAVE);
        for (u32 i = 0; i < n; i++)
            s2r_state.aon_ps[i] = read32(soc->aon_save_ps[i]);
        s2r_state.aon_ps_ok = 1;
    }

    /* 8. Quiesce DCPEXT if active & lower display CPU power-gate sequencers */
    if ((soc->flags & S2R_F_DCPEXT_RTKIT_QUIESCE) && soc->dcpext_sys_ps && soc->dcpext_cpu_ps &&
        (((read32(soc->dcpext_sys_ps) >> 4) & 0xfU) != 0U) &&
        (((read32(soc->dcpext_cpu_ps) >> 4) & 0xfU) != 0U) &&
        (read32(soc->dcpext_ctrl_base + 0x44ULL) & 0x10U)) {
        rtkit_quiesce_polled(soc->dcpext_mbox_base, soc->dcpext_ctrl_base, 0x201ULL, 0x001ULL);
    }
    for (u32 i = 0; i < soc->disp_pg_count; i++) {
        write32(soc->disp_pgs[i].ps_addr, read32(soc->disp_pgs[i].ps_addr) & ~BIT(28));
        write32(soc->disp_pgs[i].pg_ctl_addr, 3U);
        write32(soc->disp_pgs[i].pg_en_addr, 0U);
        s2r_dsb();
        (void)pmgr_lower(soc->disp_pgs[i].ps_addr);
    }
    for (u32 i = 0; i < soc->disp_child_ps_count; i++)
        (void)pmgr_lower(soc->disp_child_ps[i]);

    /* 9. Lower non-essential SoC/AON PMGR domains (2 passes for parent/child ordering) */
    for (int pass = 0; pass < 2; pass++) {
        for (u32 i = 0; i < soc->off_doms_count; i++)
            (void)pmgr_lower(soc->off_doms[i]);
    }

    /* 10. Shut down HV USB proxy & lower ATC domains */
    for (int i = 0; i < IODEV_MAX; i++)
        iodev_set_usage(i, 0);
    usb_iodev_shutdown_unused();

    for (u32 i = 0; i < soc->atc_count; i++) {
        if (((read32(soc->atc[i].common_ps) >> 4) & 0xfU) != 0U) {
            write32(soc->atc[i].axi2af_base + 0x04ULL,
                    read32(soc->atc[i].axi2af_base + 0x04ULL) & ~1U);
            write32(soc->atc[i].axi2af_base + 0x08ULL,
                    read32(soc->atc[i].axi2af_base + 0x08ULL) & ~1U);
            s2r_dsb();
        }
        (void)pmgr_lower(soc->atc[i].usb_ps);
        (void)pmgr_lower(soc->atc[i].common_ps);
        if (i > 0 || !(soc->flags & S2R_F_KEEP_ATC0_AON))
            (void)pmgr_lower(soc->atc[i].aon_ps);
    }

    /* 11. Gen-4 APCIE PHY + pcieclkgen + AXI2AF + ANS shutdown */
    s2r_apcie_shutdown(soc);

    /* 12. Save & lower GFX PMGR if present */
    if (soc->flags & S2R_F_GFX_PS) {
        if (!s2r_state.gfx_ok) {
            s2r_state.gpx_ps = read32(soc->gpx_ps);
            s2r_state.gfx_ps = read32(soc->gfx_ps);
            s2r_state.gfx_ok = 1;
        }
        (void)pmgr_lower(soc->gfx_ps);
    }

    /* 13. Quiesce PMP over RTKit (or arm late AUTO_ENABLE on PMP/PMC/PMS_SRAM) */
    if ((soc->flags & S2R_F_PMP_RTKIT_QUIESCE) && soc->pmp_ps && soc->pmp_mbox_base) {
        if (((read32(soc->pmp_ps) >> 4) & 0xfU) != 0U &&
            (read32(soc->pmp_ctrl_base + 0x44ULL) & 0x10U)) {
            rtkit_quiesce_polled(soc->pmp_mbox_base, soc->pmp_ctrl_base, 0x201ULL, 0x201ULL);
        }
        (void)pmgr_lower(soc->pmp_ps);
        s2r_dsb();
        s2r_delay_us(20000);
    }
    for (u32 i = 0; i < soc->late_auto_en_count; i++)
        pmgr_arm_auto_enable_one(soc->late_auto_en[i]);

    /* 14. Arm 5s WD2 safety watchdog so S2R entry stall resets cleanly */
    if ((soc->flags & S2R_F_WDT_EXT_CTL) && soc->wdt2_base)
        write32(soc->wdt2_base + 0x2cULL, read32(soc->wdt2_base + 0x2cULL) | 0x20U);
    write32(soc->wdt_base + 0x0cULL, 0U);
    write32(soc->wdt_base + 0x2cULL, 0U);
    if (soc->flags & S2R_F_WDT_EXT_CTL) {
        write32(soc->wdt_base + 0x04ULL, 0xffffffffU);
        write32(soc->wdt_base + 0x08ULL, 5U * 24000000U);
    }
    write32(soc->wdt_base + 0x20ULL, 0U);
    write32(soc->wdt_base + 0x24ULL, 0xffffffffU);
    write32(soc->wdt_base + 0x28ULL, 5U * 24000000U);
    write32(soc->wdt_base + 0x2cULL, 1U);
    if ((soc->flags & S2R_F_WDT_EXT_CTL) && soc->wdt2_base)
        write32(soc->wdt2_base + 0x08ULL, 0U);
    s2r_dsb();

    /* 15. PMU boot stage 0x50 + Late SMC MBSE='slpa' + AP_PWR_STATE=0x0201 + SPMI wake re-arm */
    pmu_set_boot_stage(soc, 0x50U);
    if (do_smc_sleep && soc->smc_ctrl_base && (read32(soc->smc_ctrl_base + 0x44ULL) & 0x10U)) {
        (void)smc_write_key32(soc, 0x4d425345U, 0x736c7061U); /* 'MBSE' = 'slpa' */
        s2r_delay_us(6000);
        smc_wait_ap_pwr_state(soc, 0x00b0000000000201ULL);
        s2r_delay_us(30000);
        smc_drain_rx(soc->smc_mbox_base);
    }
    spmi_rearm_for_wake(soc);

    /* 16. Phase 4: AMCC planes, SoC-NI zeroing, MCC/DCS channels, mem_clk */
    if (soc->pmc_pre_dcs_zero) {
        write32(soc->pmc_pre_dcs_zero, 0U);
        s2r_dsb();
    }
    for (u32 s = 0; s < soc->amcc_seq_len; s++) {
        u64 a = soc->amcc_base + (u64)soc->amcc_seq[s][0] * soc->amcc_stride + 0x28000ULL;
        u32 pair = soc->amcc_seq[s][1];
        for (int k = 0; k < 2; k++) {
            u64 bit = 1ULL << (2U * pair + 1U + (u32)k);
            u64 v = read64(a);
            if (v & bit) {
                write64(a, v & ~bit);
                s2r_dsb();
                (void)read64(a);
            }
        }
    }
    for (u32 pl = 0; pl < soc->amcc_planes; pl++) {
        u64 a = soc->amcc_base + (u64)pl * soc->amcc_stride + 0x28000ULL;
        u64 v = read64(a);
        if (v & 0x1feULL) {
            for (int b = 1; b <= 8; b++) {
                if (v & BIT(b)) {
                    v &= ~BIT(b);
                    write64(a, v);
                    s2r_dsb();
                    v = read64(a);
                }
            }
        }
        u64 err = soc->amcc_base + (u64)pl * soc->amcc_stride + 0x200ULL;
        write32(err, read32(err) & ~BIT(25));
        write32(err + 4ULL, read32(err + 4ULL) & ~BIT(8));
    }
    for (u32 ni = 0; ni < soc->socni_count; ni++) {
        u64 base = soc->socni_base + (u64)ni * soc->socni_stride;
        for (u32 w = 0; w < soc->socni_words[ni]; w++) {
            u64 a = base + (u64)w * 4ULL;
            if (read32(a) != 0U)
                write32(a, 0U);
        }
    }
    for (u32 ch = 0; ch < soc->dcs_r584_channels; ch++) {
        u64 r584 = soc->dcs_base + (u64)ch * soc->dcs_stride + 0x584ULL;
        u32 en = read32(r584);
        while (en) {
            en &= (en - 1U);
            write32(r584, en);
            s2r_dsb();
            en = read32(r584);
        }
    }
    for (int pass = 0; pass < 2; pass++) {
        for (int l = 0; l < 2; l++) {
            int n = pass * 2 + l;
            u32 lbit = 1U << (4 * n);
            u32 sbit = 1U << (16 + 4 * n);
            for (u32 ch = 0; ch < soc->dcs_r584_channels; ch++) {
                u64 b = soc->dcs_base + (u64)ch * soc->dcs_stride + 0x580ULL;
                u32 v = read32(b + 0x08ULL);
                if (v & lbit) {
                    if (soc->dcs_has_r100)
                        write32(b + 0x100ULL, read32(b + 0x100ULL));
                    write32(b + 0x0cULL, read32(b + 0x0cULL));
                    write32(b + 0x08ULL, v | sbit);
                    s2r_dsb();
                    write32(b + 0x08ULL, read32(b + 0x08ULL) & ~lbit);
                    s2r_dsb();
                }
            }
        }
    }
    if (soc->dcs_zero_7a0_048) {
        for (u32 ch = 0; ch < soc->dcs_channels; ch++) {
            u64 b = soc->dcs_base + (u64)ch * soc->dcs_stride;
            write32(b + 0x7a0ULL, 0U);
            write32(b + 0x048ULL, 0U);
        }
    }
    if (soc->pms_sram_clear_addr && soc->pmp_sram_ps &&
        (((read32(soc->pmp_sram_ps) >> 4) & 0xfU) != 0U)) {
        write64(soc->pms_sram_clear_addr, 0ULL);
        write64(soc->pms_sram_clear_addr + 8ULL, 0ULL);
    }
    if (soc->mem_clk_reg)
        write32(soc->mem_clk_reg, soc->mem_clk_val);
    s2r_dsb();

    /* 17. AON_DC / ClkGenAON / PMC / SIO_CPU suspend writes */
    for (u32 i = 0; i < soc->enter_writes_count; i++)
        write32(soc->enter_writes[i].addr, soc->enter_writes[i].val);
    for (u32 i = 0; i < soc->enter_clears_count; i++) {
        u64 a = soc->enter_clears[i].addr;
        write32(a, read32(a) & ~soc->enter_clears[i].clear_mask);
    }
    if (soc->sio_cpu_ps) {
        u32 sio = read32(soc->sio_cpu_ps);
        if (sio & BIT(28))
            write32(soc->sio_cpu_ps, sio & ~BIT(28));
    }
    gpce_init_engine(soc);

    /* 18. Core & CPM power gates around PMC voter release */
    s2r_arm_all_pwrgates(soc);
    s2r_arm_all_pwrgates(soc);
    if (soc->flags & S2R_F_PMC_PMP_PULSE) {
        write32(soc->pmc_voter_3, 0U);
        write32(soc->pmc_voter_3, 0U);
        write32(soc->pmc_voter_ap, 0x24U);
        s2r_dsb();
        s2r_delay_us(500);
        write32(soc->pmc_voter_ap, 0U);
        write32(soc->pmc_voter_ap, 0U);
        s2r_dsb();
        s2r_delay_us(500);
        write32(soc->pmc_voter_pmp, 0x0b000000U);
        s2r_dsb();
        if ((read32(soc->pmc_ch_base) & 0xfU) == 0xbU) {
            for (int ch = 0; ch < 4; ch++)
                write32(soc->pmc_ch_base + (u64)ch * 4ULL, 0x0aU);
            s2r_dsb();
            s2r_delay_us(500);
            for (int ch = 0; ch < 4; ch++)
                write32(soc->pmc_ch_base + (u64)ch * 4ULL, 0x02U);
            s2r_dsb();
            s2r_delay_us(2000);
        } else {
            for (int ch = 0; ch < 4; ch++)
                write32(soc->pmc_ch_base + (u64)ch * 4ULL, 0x09U);
        }
        s2r_dsb();
    } else {
        (void)read32(soc->pmc_voter_ap);
        write32(soc->pmc_voter_ap, 0U);
        write32(soc->pmc_voter_pmp, 0U);
        if (soc->pmc_voter_2)
            write32(soc->pmc_voter_2, 0U);
        (void)read32(soc->pmc_voter_3);
        write32(soc->pmc_voter_3, 0U);
        s2r_dsb();
        (void)read32(soc->pmc_voter_3 + 4ULL);
    }
    write32(soc->pwrgate_base + soc->ecpm_pg_off,
            read32(soc->pwrgate_base + soc->ecpm_pg_off) | BIT(31));
    write32(soc->pwrgate_base + soc->pcpm_pg_off,
            read32(soc->pwrgate_base + soc->pcpm_pg_off) | BIT(31));
    s2r_dsb();

    /* ==================== 33 ms HARDWARE DEADLINE STARTS HERE ==================== */
    if (soc->gpce_has_ave) {
        write32(soc->gpce_base + 0x08ULL, 0U);
        s2r_dsb();
        for (int t = 0; t < 10000 && (read32(soc->gpce_base + 0x08ULL) & 0x10U); t++)
            ;
    }
    write32(soc->gpce_base + 0x00ULL, 0U);
    write32(soc->gpce_base + 0x04ULL, 0U);
    for (u32 i = 0; i < soc->post_gpce_clears_count; i++) {
        u64 a = soc->post_gpce_clears[i].addr;
        write32(a, read32(a) & ~soc->post_gpce_clears[i].clear_mask);
    }
    s2r_dsb();

    /* Flush saved state and all L1/L2 caches to DRAM before AON_PST_COMMIT */
    dc_civac_range(&s2r_state, sizeof(s2r_state));
    dcsw_op_all(DCSW_OP_DCCISW);
    s2r_dsb();
    s2r_isb();

    /* Commit S2R */
    write32(soc->aon_pst_commit, 1U);
    s2r_dsb();

    /* Mask all AIC3 interrupts */
    for (u32 i = 0; i < soc->aic_mask_words; i++)
        write32(soc->aic_mask_base + (u64)i * 4ULL, 0xffffffffU);
    s2r_dsb();

    /* Mandatory 3 ms pre-WFI settle delay */
    s2r_delay_us(3000);

    /* Enter boot-core deep WFI loop */
    s2r_core_sleep();
}

/* ==================== Warm-Wake Early & Hardware Restore ==================== */

void s2r_wake_early(u32 *aon_wake_out, size_t max_words)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
        return;

    /* Disarm WDT0 & WD2 immediately on warm wake */
    write32(soc->wdt_base + 0x0cULL, 0U);
    write32(soc->wdt_base + 0x2cULL, 0U);
    if (soc->wdt2_base)
        write32(soc->wdt2_base + 0x2cULL, 0U);
    s2r_dsb();

    /* Snapshot AON_WAKE status words before anything clears them */
    if (aon_wake_out && max_words) {
        size_t n = min(max_words, (size_t)soc->aon_wake_words);
        for (size_t i = 0; i < n; i++)
            aon_wake_out[i] = read32(soc->aon_wake_sts_base + (u64)i * 4ULL);
    }

    /* Restore PMU normal awake boot stage (0x30) & clear RTC alarm event */
    pmu_set_boot_stage(soc, 0x30U);
    pmu_clear_rtc_alarm(soc);
    s2r_dsb();
}

void s2r_wake_restore(bool do_smc)
{
    const struct s2r_soc_info *soc = s2r_get_soc();
    if (!soc)
        return;

    /* 1. Power EACC & PACC back ON via GPCE0 */
    gpce_init_engine(soc);
    write32(soc->gpce_base + 0x00ULL, 0x0fU);
    write32(soc->gpce_base + 0x04ULL, 0x0fU);
    s2r_dsb();
    s2r_delay_us(50);
    for (int t = 0; t < 500 && (read32(soc->gpce_base) & 0x0fU) != 0x0fU; t++)
        s2r_delay_us(10);
    s2r_delay_us(200);

    /* 2. Unlock PMP & SEP PMGR PS write-disable locks if present */
    if (soc->pmgr_wake_pmp_unlock_addr) {
        write32(soc->pmgr_wake_pmp_unlock_addr,
                read32(soc->pmgr_wake_pmp_unlock_addr) & ~soc->pmgr_wake_pmp_unlock_mask);
    }
    if (soc->pmgr_wake_sep_unlock_addr) {
        write32(soc->pmgr_wake_sep_unlock_addr,
                read32(soc->pmgr_wake_sep_unlock_addr) & ~soc->pmgr_wake_sep_unlock_mask);
    }
    if (soc->sep_ps_addr)
        write32(soc->sep_ps_addr, read32(soc->sep_ps_addr) & ~BIT(10));
    s2r_dsb();

    /* 3. Wake SMC out of S2R state (AP_PWR_STATE=ON + MBSE='waka' [+ pmVC]) */
    if (do_smc && soc->smc_ctrl_base && (read32(soc->smc_ctrl_base + 0x44ULL) & 0x10U)) {
        smc_drain_rx(soc->smc_mbox_base);
        smc_wait_ap_pwr_state(soc, 0x00b0000000000020ULL);
        if (soc->flags & S2R_F_SMC_PMVC) {
            (void)smc_read_key(soc, 0x4d425345U, 4U); /* MBSE */
            (void)smc_read_key(soc, 0x4d425357U, 8U); /* MBSW */
        }
        (void)smc_write_key32(soc, 0x4d425345U, 0x77616b61U); /* 'MBSE' = 'waka' */
        if (soc->flags & S2R_F_SMC_PMVC) {
            (void)smc_read_key(soc, 0x4d534c44U, 1U);         /* MSLD */
            (void)smc_write_key32(soc, 0x706d5643U, 0x00000101U); /* 'pmVC' */
        }
        s2r_delay_us(2000);
        smc_drain_rx(soc->smc_mbox_base);
    }

    /* 4. Wake USB-C HPMs back to S0 */
    s2r_wake_hpm_s0();

    /* 5. Restore ClkGenAON / PMC / SoC-NI / AMCC registers lost across S2R */
    for (u32 i = 0; i < soc->wake_writes_count; i++)
        write32(soc->wake_writes[i].addr, soc->wake_writes[i].val);

    if (soc->save_restore_regs && s2r_state.regs_ok) {
        u32 n = min(soc->save_restore_count, (u32)S2R_MAX_SAVE_REGS);
        for (u32 i = 0; i < n; i++) {
            if (read32(soc->save_restore_regs[i]) != s2r_state.regs[i])
                write32(soc->save_restore_regs[i], s2r_state.regs[i]);
        }
    }
    if (soc->socni_count && s2r_state.socni_ok) {
        u32 idx = 0;
        for (u32 ni = 0; ni < soc->socni_count; ni++) {
            u64 base = soc->socni_base + (u64)ni * soc->socni_stride;
            for (u32 w = 0; w < soc->socni_words[ni] && idx < S2R_MAX_SOCNI_WORDS; w++, idx++) {
                u64 a = base + (u64)w * 4ULL;
                if (read32(a) != s2r_state.socni[idx])
                    write32(a, s2r_state.socni[idx]);
            }
        }
    }
    if (soc->amcc_planes && s2r_state.amcc_ok) {
        u32 pl_max = min(soc->amcc_planes, 8U);
        for (u32 pl = 0; pl < pl_max; pl++) {
            u64 a = soc->amcc_base + (u64)pl * soc->amcc_stride + 0x28000ULL;
            if (read64(a) != s2r_state.amcc[pl])
                write64(a, s2r_state.amcc[pl]);
            u64 err = soc->amcc_base + (u64)pl * soc->amcc_stride + 0x200ULL;
            if (read32(err) != s2r_state.amcc_err[pl * 2])
                write32(err, s2r_state.amcc_err[pl * 2]);
            if (read32(err + 4ULL) != s2r_state.amcc_err[pl * 2 + 1])
                write32(err + 4ULL, s2r_state.amcc_err[pl * 2 + 1]);
        }
    }
    s2r_dsb();

    /* 6. Raise core SoC/AON PMGR domains & re-arm AUTO_ENABLE */
    for (u32 i = 0; i < soc->wake_ps_count; i++) {
        (void)pmgr_raise(soc->wake_ps[i]);
        u32 v = read32(soc->wake_ps[i]) & ~0x300U;
        write32(soc->wake_ps[i], v | BIT(28));
    }
    s2r_dsb();

    /* 7. Restore non-AON gpio0 (release pad clamp first, keep PCIe PERST# asserted) */
    if ((soc->flags & S2R_F_GPIO0_RESTORE) && s2r_state.gpio0_ok) {
        (void)pmgr_raise(soc->gpio0_ps);
        s2r_dsb();
        write32(soc->gpio0_clamp_addr, 1U);
        write32(soc->gpio0_clamp_addr + 4ULL, 1U);
        s2r_dsb();
        for (u32 grp = 0; grp < 7U; grp++) {
            for (u32 w = 0; w < 7U; w++)
                write32(soc->gpio0_irq_base + (u64)grp * 0x40ULL + (u64)w * 4ULL, 0xffffffffU);
        }
        s2r_dsb();
        u32 n = min(soc->gpio0_pins, (u32)S2R_MAX_GPIO0_PINS);
        u32 perst_pin = s2r_state.perst_pin ? s2r_state.perst_pin : soc->default_perst_pin;
        for (u32 pin = 0; pin < n; pin++) {
            if (s2r_pin_skipped(soc, pin))
                continue;
            u64 pa = soc->gpio0_base + (u64)pin * 4ULL;
            u32 want = s2r_state.gpio0[pin] & ~BIT(21);
            if (pin == perst_pin)
                want &= ~1U;
            if ((read32(pa) & ~BIT(21)) != want)
                write32(pa, want);
        }
        s2r_dsb();
    }

    /* 8. Raise PMP/ANS/APCIE domains & restore AXI2AF (+ optional APCIE_SYS_GP retry) */
    if (soc->pmp_ps)
        (void)pmgr_raise(soc->pmp_ps);
    if (soc->ans_ps)
        (void)pmgr_raise(soc->ans_ps);
    if (soc->apcie_gp_ps) {
        (void)pmgr_raise(soc->apcie_gp_ps);
        (void)pmgr_raise(soc->apcie_sys_gp_ps);
        if (soc->apcie_sys_gp_ocla_ps)
            (void)pmgr_raise(soc->apcie_sys_gp_ocla_ps);
        s2r_dsb();

        if (soc->apcie_axi2af_base) {
            u32 axi0 = s2r_state.axi_en0 ? s2r_state.axi_en0 : 0x00010003U;
            u32 axi1 = s2r_state.axi_en1 ? s2r_state.axi_en1 : 0x000413b1U;
            write32(soc->apcie_axi2af_base + 0x100ULL, 0x000000ffU);
            write32(soc->apcie_axi2af_base + 0x104ULL, axi0);
            write32(soc->apcie_axi2af_base + 0x108ULL, axi1);
            s2r_dsb();

            if ((soc->flags & S2R_F_APCIE_SYS_GP_RETRY) && soc->apcie_port0_status) {
                for (u32 retry = 0; retry < 24U && !(read32(soc->apcie_port0_status) & BIT(2));
                     retry++) {
                    write32(soc->apcie_axi2af_base + 0x104ULL, axi0 & ~1U);
                    write32(soc->apcie_axi2af_base + 0x108ULL, axi1 & ~7U);
                    s2r_dsb();
                    if (soc->apcie_sys_gp_ocla_ps)
                        (void)pmgr_lower(soc->apcie_sys_gp_ocla_ps);
                    (void)pmgr_lower(soc->apcie_sys_gp_ps);
                    s2r_delay_us(50);
                    (void)pmgr_raise(soc->apcie_sys_gp_ps);
                    if (soc->apcie_sys_gp_ocla_ps)
                        (void)pmgr_raise(soc->apcie_sys_gp_ocla_ps);
                    write32(soc->apcie_axi2af_base + 0x100ULL, 0x000000ffU);
                    write32(soc->apcie_axi2af_base + 0x104ULL, axi0);
                    write32(soc->apcie_axi2af_base + 0x108ULL, axi1);
                    s2r_dsb();
                }
            }
        }

        (void)pmgr_raise(soc->apcie_st_ps);
        (void)pmgr_raise(soc->apcie_sys_st_ps);
        if (soc->apcie_sys_st_ocla_ps)
            (void)pmgr_raise(soc->apcie_sys_st_ocla_ps);
        if (soc->apcie_phy_sw_ps)
            (void)pmgr_raise(soc->apcie_phy_sw_ps);
        if (soc->flags & S2R_F_APCIE_ST0_AUS5) {
            (void)pmgr_raise(soc->apcie_st0_aus5_aon_ps);
            (void)pmgr_raise(soc->apcie_st0_aus5_ps);
        }
        s2r_dsb();
    }

    /* 9. Restore SART entries & ANS AXI2AF */
    if ((soc->flags & S2R_F_SART_RESTORE) && soc->sart_base) {
        if (s2r_state.sart_ok) {
            for (u32 i = 0; i < 16U; i++) {
                u32 c = s2r_state.sart[i];
                if (c) {
                    write32(soc->sart_base + 0x40ULL + (u64)i * 4ULL, s2r_state.sart[16U + i]);
                    write32(soc->sart_base + 0x80ULL + (u64)i * 4ULL, s2r_state.sart[32U + i]);
                    write32(soc->sart_base + (u64)i * 4ULL, c);
                } else {
                    write32(soc->sart_base + (u64)i * 4ULL, 0U);
                    write32(soc->sart_base + 0x40ULL + (u64)i * 4ULL, 0U);
                    write32(soc->sart_base + 0x80ULL + (u64)i * 4ULL, 0U);
                }
            }
        }
        if (soc->sart_pwr_reg)
            write32(soc->sart_pwr_reg, 1U);
        s2r_dsb();
    }
    if (soc->ans_axi2af_base) {
        write32(soc->ans_axi2af_base + 0x100ULL, 0x000000ffU);
        write32(soc->ans_axi2af_base + 0x104ULL, 0x00010003U);
        write32(soc->ans_axi2af_base + 0x108ULL, 0x000413b0U);
        s2r_dsb();
    }

    /* 10. Restore display CPU power-gate sequencers, saved display children, GFX, & AON domains */
    for (u32 i = 0; i < soc->disp_pg_count; i++) {
        write32(soc->disp_pgs[i].pg_ctl_addr, 0U);
        write32(soc->disp_pgs[i].pg_en_addr, 1U);
    }
    if (s2r_state.disp_ch_ok && soc->disp_child_ps) {
        for (u32 i = 0; i < soc->disp_parent_ps_count; i++)
            (void)pmgr_raise(soc->disp_parent_ps[i]);
        for (u32 i = 0; i < soc->disp_pg_count; i++) {
            if (soc->disp_pgs[i].ps_min_restore) {
                write32(soc->disp_pgs[i].ps_addr,
                        (read32(soc->disp_pgs[i].ps_addr) & ~0x000f0300U) |
                            soc->disp_pgs[i].ps_min_restore);
            }
        }
        u32 n = min(soc->disp_child_ps_count, (u32)S2R_MAX_DISP_CH);
        for (u32 i = 0; i < n; i++) {
            u32 v = s2r_state.disp_ch[i];
            if (((v >> 4) & 0xfU) == 0xfU) {
                (void)pmgr_raise(soc->disp_child_ps[i]);
                if (v & BIT(28)) {
                    u32 cur = read32(soc->disp_child_ps[i]) & ~0x300U;
                    write32(soc->disp_child_ps[i], cur | BIT(28));
                }
            } else if ((v & 0xfU) == 0xfU && (v & BIT(28))) {
                write32(soc->disp_child_ps[i], v & ~0x300U);
            }
        }
    }
    if ((soc->flags & S2R_F_GFX_PS) && s2r_state.gfx_ok) {
        if (((s2r_state.gpx_ps >> 4) & 0xfU) != 0U)
            (void)pmgr_raise(soc->gpx_ps);
        if (((s2r_state.gfx_ps >> 4) & 0xfU) != 0U)
            (void)pmgr_raise(soc->gfx_ps);
    }
    if (s2r_state.aon_ps_ok && soc->aon_save_ps) {
        u32 n = min(soc->aon_save_ps_count, (u32)S2R_MAX_AON_SAVE);
        for (u32 i = 0; i < n; i++) {
            u32 v = s2r_state.aon_ps[i];
            if (((v >> 4) & 0xfU) == 0xfU) {
                (void)pmgr_raise(soc->aon_save_ps[i]);
                if (v & BIT(28)) {
                    u32 cur = read32(soc->aon_save_ps[i]) & ~0x300U;
                    write32(soc->aon_save_ps[i], cur | BIT(28));
                }
            } else if ((v & 0xfU) == 0xfU && (v & BIT(28))) {
                write32(soc->aon_save_ps[i], v & ~0x300U);
            }
        }
    }
    s2r_dsb();

    /* 11. Restore cio3pllcore & pcieclkgen if unlocked across S2R */
    if ((soc->flags & S2R_F_CIO3_RESTORE) && soc->apcie_cio3_base && soc->apcie_clkgen_base) {
        u64 cio3 = soc->apcie_cio3_base;
        u64 clk = soc->apcie_clkgen_base;
        u32 clk_before = read32(clk);

        if (!(read32(cio3 + 0x34ULL) & BIT(31))) {
            if (s2r_state.cio3_ok) {
                for (u32 i = 0; i < 64U; i++) {
                    u32 off = i * 4U;
                    if (off == 0x00U || off == 0x34U)
                        continue;
                    if (read32(cio3 + off) != s2r_state.cio3[i])
                        write32(cio3 + off, s2r_state.cio3[i]);
                }
            }
            write32(cio3 + 0x00ULL, 0x00081f55U);
            write32(cio3 + 0x24ULL, 0x00000818U);
            write32(cio3 + 0x28ULL, 0x00000b18U);
            write32(cio3 + 0x4cULL, s2r_state.cio3_ok ? s2r_state.cio3[0x4c / 4] : 0x1f800093U);
            write32(cio3 + 0xe8ULL, 0x01024201U);
            s2r_dsb();
            for (int t = 0; t < 200 && !(read32(cio3 + 0x34ULL) & BIT(31)); t++)
                s2r_delay_us(50);
        }
        if ((clk_before & 0x3ffU) != 0x239U) {
            write32(clk + 0x00ULL, 0x0000023dU);
            write32(clk + 0x04ULL, 0x80000030U);
            write32(clk + 0x00ULL, 0x00000239U);
            s2r_dsb();
            for (int t = 0; t < 200 && (read32(clk) & BIT(31)); t++)
                s2r_delay_us(50);
            s2r_delay_us(100);
            write32(clk + 0x00ULL, 0x00000239U);
            s2r_dsb();
            for (int t = 0; t < 200 && (read32(clk) & BIT(31)); t++)
                s2r_delay_us(50);
            s2r_delay_us(100);
        }
    }
}
