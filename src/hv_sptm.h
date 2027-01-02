/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef HV_SPTM_H
#define HV_SPTM_H

#include "exception.h"
#include "types.h"

/*
 * Logical guest domains hosted on physical {EL1, GL1, EL0, GL0}:
 *  - HV_SPTM_DOM_VGL2_SPTM : SPTM running in physical GL1 with HCR_EL2.NV=1
 *  - HV_SPTM_DOM_VEL2_XNU  : XNU running in physical EL1 with HCR_EL2.NV=1
 *                            (transitions EL1 <-> GL1 directly via HW genter/gexit)
 *  - HV_SPTM_DOM_VGL1_CL4  : ExclaveOS / cL4 running in physical GL1 with NV=0
 *                            (runs Exclave apps in physical GL0 via HW gexit)
 *  - HV_SPTM_DOM_VEL1_GUEST: Optional L2 VM (Hypervisor.framework) in physical EL1 (NV=0)
 */
enum hv_sptm_domain {
    HV_SPTM_DOM_VGL2_SPTM = 0,
    HV_SPTM_DOM_VEL2_XNU = 1,
    HV_SPTM_DOM_VGL1_CL4 = 2,
    HV_SPTM_DOM_VEL1_GUEST = 3,
};

/*
 * Physical EL1/GL1/SPRR/GXF state bank saved/restored when multiplexing
 * physical GL1 between SPTM (vGL2) and cL4 (vGL1).
 */
struct hv_sptm_gl_bank {
    u64 ttbr0_el1;
    u64 ttbr1_el1;
    u64 tcr_el1;
    u64 mair_el1;
    u64 amair_el1;
    u64 sctlr_el1;
    u64 vbar_el1;
    u64 elr_el1;
    u64 spsr_el1;
    u64 esr_el1;
    u64 far_el1;
    u64 afsr0_el1;
    u64 afsr1_el1;
    u64 contextidr_el1;
    u64 cpacr_el1;
    u64 vmsa_lock;
    /* Architectural Pointer Authentication keys (EL1) */
    u64 apiakeylo_el1;
    u64 apiakeyhi_el1;
    u64 apibkeylo_el1;
    u64 apibkeyhi_el1;
    u64 apdakeylo_el1;
    u64 apdakeyhi_el1;
    u64 apdbkeylo_el1;
    u64 apdbkeyhi_el1;
    u64 apgakeylo_el1;
    u64 apgakeyhi_el1;
    /* Apple PAuth control & kernel keys */
    u64 apctl_el1;
    u64 apsts_el1;
    u64 kernkeylo_el1;
    u64 kernkeyhi_el1;
    u64 apl_key_c14[4];
    u64 apl_key_c2[2];
    /* GXF / SPRR hardware registers */
    u64 gxf_config;
    u64 gxf_entry;
    u64 gxf_pabentry;
    u64 sprr_config;
    u64 sprr_amrange;
    u64 sprr_pperm;
    u64 sprr_uperm;
    u64 sprr_umprr;
    u64 sprr_pmprr;
    u64 sprr_pperm_sh[3];
    u64 sprr_uperm_sh[3];
    /* GL1 exception registers */
    u64 vbar_gl1;
    u64 spsr_gl1;
    u64 aspsr_gl1;
    u64 esr_gl1;
    u64 elr_gl1;
    u64 far_gl1;
    u64 afsr1_gl1;
    u64 sp_gl1;
    u64 tpidr_gl1;
};

/* Virtual CTRR / AMCC RO region shadows (used when iBoot pre-locks hardware CTRR) */
struct hv_sptm_ctrr_shadow {
    u64 a_lwr_el1;
    u64 a_upr_el1;
    u64 ctl_el1;
    u64 lock_el1;
    u64 a_lwr_el2;
    u64 a_upr_el2;
    u64 ctl_el2;
    u64 lock_el2;
    u64 b_lwr_el12;
    u64 b_upr_el12;
    u64 amcc_rorgn_begin;
    u64 amcc_rorgn_end;
    /* M4/M5 ACC CTRR/CTXR registers: op1 in {0,4,6}, CRn=11, CRm=0..15, op2=0..7 */
    u64 c11[3][16][8];
};

struct hv_sptm_stats {
    u64 eret_traps;
    u64 genter_traps;
    u64 hvc_traps;
    u64 msr_traps;
    u64 ctrr_traps;
    u64 gxf_sysreg_traps;
    u64 nv_sysreg_traps;
    u64 domain_switches;
};

/*
 * ARMv8.4 FEAT_NV2 VNCR_EL2 backing page offsets (ARM DDI 0487, Table D19-3).
 */
#define VNCR_OFF_VTTBR_EL2      0x008
#define VNCR_OFF_VTCR_EL2       0x010
#define VNCR_OFF_HCR_EL2        0x018
#define VNCR_OFF_CPTR_EL2       0x020
#define VNCR_OFF_MDCR_EL2       0x028
#define VNCR_OFF_CNTHCTL_EL2    0x038
#define VNCR_OFF_CNTVOFF_EL2    0x040
#define VNCR_OFF_VMPIDR_EL2     0x050
#define VNCR_OFF_VPIDR_EL2      0x058
#define VNCR_OFF_ACTLR_EL2      0x078
#define VNCR_OFF_TPIDR_EL2      0x080
#define VNCR_OFF_SCTLR_EL1      0x100
#define VNCR_OFF_TTBR0_EL1      0x108
#define VNCR_OFF_TTBR1_EL1      0x110
#define VNCR_OFF_TCR_EL1        0x118
#define VNCR_OFF_MAIR_EL1       0x120
#define VNCR_OFF_AMAIR_EL1      0x128
#define VNCR_OFF_VBAR_EL1       0x130
#define VNCR_OFF_ELR_EL1        0x138
#define VNCR_OFF_SPSR_EL1       0x140
#define VNCR_OFF_ESR_EL1        0x148
#define VNCR_OFF_FAR_EL1        0x150
#define VNCR_OFF_AFSR1_EL1      0x158
#define VNCR_OFF_CONTEXTIDR_EL1 0x160
#define VNCR_OFF_CPACR_EL1      0x168
#define VNCR_OFF_AFSR0_EL1      0x2b0

struct hv_sptm_vcpu {
    u8 *vncr_page;  /* 16 KiB aligned VNCR_EL2 backing page */
    u8 *avncr_page; /* 16 KiB aligned Apple AVNCR_EL2 backing page */
    enum hv_sptm_domain domain;
    bool initialized;
    bool guest_vhe;      /* Guest vHCR_EL2.E2H == 1 */
    bool guest_gxf_live; /* Guest has enabled GXF_CONFIG_EL12 */
    u64 vhcr_el2;
    u64 hacr_el2_shadow;
    u64 tpidr_gl2;               /* SPTM's TPIDR_GL2 (S3_6_C15_C11_1), distinct from TPIDR_GL1 */
    struct hv_sptm_gl_bank vgl2; /* SPTM + XNU (vEL2/vGL2) */
    struct hv_sptm_gl_bank vgl1; /* ExclaveOS / cL4 (vGL1/vGL0) */
    struct hv_sptm_ctrr_shadow ctrr;
    struct hv_sptm_stats stats;
};

/* Lifecycle hooks called from hv.c / hv_exc.c */
bool hv_sptm_active(void);
int hv_sptm_init(bool trace_domains);
void hv_sptm_start_primary(void);
void hv_sptm_prepare_secondary(int cpu);
void hv_sptm_init_secondary(int cpu);
void hv_sptm_enter_prep(void);
void hv_sptm_teardown_cpu(void);
void hv_sptm_finish(void);

/* Exception hooks called from hv_exc.c / hv_asm.S */
bool hv_sptm_handle_sync(struct exc_info *ctx, u64 *aspsr_gl2);
void hv_sptm_exc_genter(struct exc_info *ctx, u64 *aspsr_gl2);

/* CTRR shadow seeding & diagnostics */
void hv_sptm_seed_ctrr(u64 op1, u64 crm, u64 op2, u64 val);
void hv_sptm_dump_stats(int cpu);

/* Detached S2R mode (proxy-free macOS guest suspend/resume) */
#define HV_SPTM_WAKE_MAILBOX_SIZE 0x10000
extern u8 sptm_wake_buf[HV_SPTM_WAKE_MAILBOX_SIZE];
#define SPTM_WAKE_MAILBOX ((u64)sptm_wake_buf)

#define SPTM_MBOX_MAGIC        0x00 /* "WAKE_HV!" on proxy drop */
#define SPTM_MBOX_CURRENTEL    0x08
#define SPTM_MBOX_CNTPCT       0x10
#define SPTM_MBOX_BOOTARGS     0x18 /* saved boot_args_addr */
#define SPTM_MBOX_WARM_WAKE       0x20 /* 1 = warm-wake proxy drop active */
#define SPTM_MBOX_DROP_ON_WAKE    0x28 /* >0: drop to USB proxy on wake #N (1=wake#1, 2=wake#2) */
#define SPTM_MBOX_DUMP_MAGIC      0x30 /* "S2RDUMP!" if pre-WFI snapshot taken */
#define SPTM_MBOX_DUMP_CNTPCT     0x38
#define SPTM_MBOX_DUMP_COUNT      0x40
#define SPTM_MBOX_MPIDR           0x48
#define SPTM_MBOX_WAKE_COUNT      0x50 /* cumulative S2R resume count */
#define SPTM_MBOX_TRACE_STOP_SECS 0x58 /* >0: auto-stop recording N secs after Wake #1 */
#define SPTM_MBOX_TRACE_MAGIC     0x60 /* "S2RTRC!\0" when ring buffer active */
#define SPTM_MBOX_TRACE_BUF       0x68 /* PA of struct hv_sptm_trace_evt ring buffer */
#define SPTM_MBOX_TRACE_CAP       0x70 /* ring buffer capacity (entries) */
#define SPTM_MBOX_TRACE_COUNT     0x78 /* total events recorded (monotonic) */
#define SPTM_MBOX_TRACE_PHASE     0x80 /* current phase (0=boot/suspend, 1+=wake #N) */
#define SPTM_MBOX_TRACE_WAKE_T    0x88 /* CNTPCT_EL0 at Wake #1 */
#define SPTM_MBOX_TRACE_FREQ      0x90 /* CNTFRQ_EL0 */
#define SPTM_MBOX_TRACE_FLAGS     0x98 /* HV_SPTM_TRACE_* setup flags */

#define SPTM_TRACE_MAGIC_VAL 0x0021435254523253ULL /* "S2RTRC!\0" */

/* Synthetic marker IPAs emitted into the trace ring buffer */
#define SPTM_TRACE_IPA_COMMIT     0xdead0001ULL /* AON_PST_COMMIT bit 0 write */
#define SPTM_TRACE_IPA_WAKE       0xdead0002ULL /* Primary CPU warm-wake entry */
#define SPTM_TRACE_IPA_TRACE_STOP 0xdead0003ULL /* Resume trace window elapsed */

#define HV_SPTM_DETACHED_DROP_MASK 0xffULL /* drop_on_wake target N (0=never, 1=wake#1, 2=wake#2) */

/* Flags for hv_sptm_trace_setup() */
#define HV_SPTM_TRACE_ON_WAKE_ONLY BIT(0) /* start recording only on Wake #1 */

/* Flags for hv_sptm_trace_add_range() */
#define HV_SPTM_TRACE_WRITE_ONLY BIT(0) /* pass reads through without logging */

/* Bitfields inside struct hv_sptm_trace_evt.flags */
#define HV_SPTM_EVT_WRITE       BIT(0)
#define HV_SPTM_EVT_WIDTH_SHIFT 1  /* 3 bits (0=1B, 1=2B, 2=4B, 3=8B) */
#define HV_SPTM_EVT_CPU_SHIFT   4  /* 8 bits */
#define HV_SPTM_EVT_PHASE_SHIFT 12 /* 12 bits (0=boot/suspend, 1+=resume #N) */
#define HV_SPTM_EVT_KIND_SHIFT  24 /* 4 bits (0=MMIO, 1=SMC shmem, 2=marker) */

struct hv_sptm_trace_evt {
    u64 cntpct;
    u64 ipa;
    u64 val;
    u32 flags;
    u32 pc_lo;
};

bool hv_sptm_detached(void);
bool hv_sptm_should_park_secondary(void);
u64 hv_sptm_get_mailbox(void);
u64 hv_sptm_setup_detached(u64 ctrr_a_lo, u64 ctrr_a_hi, u64 ctrr_c_lo, u64 ctrr_c_hi,
                           u64 default_rvbar, u64 flags);
int hv_sptm_trace_setup(u64 buf_pa, u64 cap, u64 trace_stop_secs, u64 flags, u64 smc_mbox_send1,
                        u64 smc_shmem_pa);
int hv_sptm_trace_add_range(u64 ipa, u64 size, u64 flags);
void hv_sptm_on_detached_timer(void);
void hv_sptm_prepare_detached_entry(void);
void hv_sptm_warm_resume_primary(void) __attribute__((noreturn));
void hv_sptm_detached_panic(struct exc_info *ctx, u32 reason, u32 type) __attribute__((noreturn));
void hv_sptm_wake_hpms_s0(void);

/* Assembly helpers in hv_asm.S */
extern char _hv_vectors_start[];
extern char _hv_gl2_vectors_start[];
extern char _hv_genter_entry[];

void hv_install_gl2_vectors(void *vbar_gl2, void *genter_el2, void *abort_el2);
void hv_leave_gl2(void);

#endif
