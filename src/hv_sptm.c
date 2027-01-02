/* SPDX-License-Identifier: GPL-2.0-or-later */

/*
 * M4+ SPTM / GL2 Virtualization Support (hv_sptm)
 *
 * Extends Graviton's hypervisor to run unmodified SPTM + TXM + ExclaveOS
 * (cL4 & Exclave apps) + XNU directly in Apple Silicon's hardware Guarded
 * Execution Levels (GL1/GL0) under EL2/GL2 using ARMv8.4 FEAT_NV2 and Stage-2
 * hardware passthrough.
 *
 * Domain mapping onto physical {EL1, GL1, EL0, GL0}:
 *   - SPTM            (vGL2) -> Physical GL1 with HCR_EL2.NV=1 (ASPSR.G=1)
 *   - XNU             (vEL2) -> Physical EL1 with HCR_EL2.NV=1 (ASPSR.G=0)
 *       XNU <-> SPTM genter/gexit execute directly in hardware (EL1 <-> GL1).
 *   - cL4 / SK        (vGL1) -> Physical GL1 with HCR_EL2.NV=0 (ASPSR.G=1)
 *   - ExclaveApp      (vGL0) -> Physical GL0 with HCR_EL2.NV=0 (ASPSR.G=1)
 *       cL4 <-> ExclaveApp gexit/svc execute directly in hardware (GL1 <-> GL0).
 *   - TXM             (vGL0) -> Physical GL0 under SPTM (ASPSR.G=1)
 *   - macOS Userspace (vEL0) -> Physical EL0 under XNU  (ASPSR.G=0)
 *
 * Physical GL1 is multiplexed only across the SPTM (vGL2) <-> cL4 (vGL1)
 * boundary (trapped via ERET under NV=1 and genter/HVC from GL1 under NV=0).
 */

#include "hv_sptm.h"
#include "adt.h"
#include "assert.h"
#include "chickens.h"
#include "cpu_regs.h"
#include "exception.h"
#include "gxf.h"
#include "hv.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "sapt.h"
#include "smp.h"
#include "spmi.h"
#include "string.h"
#include "tps6598x.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

extern char _base[];
extern char _end[];
extern char _vectors_start[];
extern void *_reset_stack;
extern u8 _stack_bot[];
extern u64 boot_args_addr;
extern void _start(u64 boot_args) __attribute__((noreturn));
extern void hv_enter_guest(u64 x0, u64 x1, u64 x2, u64 x3, void *entry);

#define _SYSREG_ISS(_1, _2, op0, op1, CRn, CRm, op2)                                               \
    (((op0) << ESR_ISS_MSR_OP0_SHIFT) | ((op1) << ESR_ISS_MSR_OP1_SHIFT) |                         \
     ((CRn) << ESR_ISS_MSR_CRn_SHIFT) | ((CRm) << ESR_ISS_MSR_CRm_SHIFT) |                         \
     ((op2) << ESR_ISS_MSR_OP2_SHIFT))
#define SYSREG_ISS(...) _SYSREG_ISS(__VA_ARGS__)

#define SPTM_PSTATE_EL1H_MASKED 0x3c5ULL
#define SPTM_GENTER_MASK        0xfffffc20U
#define SPTM_GENTER_MATCH       0x00201420U
#define SPTM_GEXIT_INSN         0x00201400U

enum hv_sptm_nv_mode {
    HV_SPTM_NV_NONE = 0,
    HV_SPTM_NV1 = 1,
    HV_SPTM_NV2 = 2,
};

static bool sptm_enabled;
static bool sptm_detached;
static volatile bool sptm_park_secondaries;
static bool sptm_trace_domains;
static bool sptm_shadow_ctrr;
static bool sptm_host_gxf_rw;
static bool sptm_host_gl2_active;
static enum hv_sptm_nv_mode sptm_nv_mode;
static struct hv_sptm_vcpu sptm_vcpus[MAX_CPUS];

/* Kept in .data (non-zero initializer) so warm-wake _start_c() BSS clear preserves it */
u8 sptm_wake_buf[HV_SPTM_WAKE_MAILBOX_SIZE] ALIGNED(SZ_16K) = {1};

bool hv_sptm_active(void)
{
    return sptm_enabled;
}

bool hv_sptm_detached(void)
{
    return sptm_enabled && sptm_detached;
}

bool hv_sptm_should_park_secondary(void)
{
    return sptm_park_secondaries;
}

static inline struct hv_sptm_vcpu *sptm_cur_vcpu(void)
{
    return &sptm_vcpus[smp_id()];
}

static inline u64 sptm_vncr_read(const struct hv_sptm_vcpu *vcpu, u32 offset)
{
    return read64((u64)vcpu->vncr_page + offset);
}

static inline void sptm_vncr_write(struct hv_sptm_vcpu *vcpu, u32 offset, u64 val)
{
    write64((u64)vcpu->vncr_page + offset, val);
}

static u64 sptm_safe_mrs_ctrr_lock_el2(bool *ok)
{
    exc_count = 0;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    u64 val = mrs(SYS_IMP_APL_CTRR_LOCK_EL2);
    sysop("isb");
    exc_guard = GUARD_OFF;
    if (ok)
        *ok = (exc_count == 0);
    return exc_count ? 0 : val;
}

static bool sptm_probe_host_gxf_writable(void)
{
    exc_count = 0;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    u64 orig = mrs(SYS_IMP_APL_SPRR_CONFIG_EL1);
    if (exc_count == 0) {
        msr(SYS_IMP_APL_SPRR_CONFIG_EL1, orig);
        sysop("isb");
    }
    exc_guard = GUARD_OFF;
    return exc_count == 0;
}

static void sptm_probe_hw(void)
{
    const u32 pa_table[] = {32, 36, 40, 42, 44, 48, 52};
    u64 pa_idx = FIELD_GET(ID_AA64MMFR0_PARange, mrs(ID_AA64MMFR0_EL1));
    u32 pa_bits = pa_idx < ARRAY_SIZE(pa_table) ? pa_table[pa_idx] : 36;
    u64 mmfr2 = mrs(SYS_ID_AA64MMFR2_EL1);
    u32 nv_level = FIELD_GET(ID_AA64MMFR2_NV, mmfr2);
    u64 aidr = mrs(AIDR_EL1);

    if (nv_level >= 2)
        sptm_nv_mode = HV_SPTM_NV2;
    else if (nv_level >= 1)
        sptm_nv_mode = HV_SPTM_NV1;
    else
        sptm_nv_mode = HV_SPTM_NV_NONE;

    sptm_host_gxf_rw = (aidr & AIDR_EL1_GXF) && sptm_probe_host_gxf_writable();

    bool ctrr_ok = false;
    u64 ctrr_lock = sptm_safe_mrs_ctrr_lock_el2(&ctrr_ok);
    sptm_shadow_ctrr = ctrr_ok && (ctrr_lock & BIT(0));

    printf("HV: SPTM mode PA=%u-bit NV=%u GXF_rw=%d CTRR_prelocked=%d\n", pa_bits, nv_level,
           sptm_host_gxf_rw, sptm_shadow_ctrr);
}

/*
 * Save/restore the physical EL1/GL1/GXF/SPRR register bank when multiplexing
 * physical GL1 between SPTM (vGL2) and cL4 (vGL1).
 */
static void sptm_save_gl1_hw(struct hv_sptm_gl_bank *dst, bool gxf_live)
{
    dst->ttbr0_el1 = mrs(TTBR0_EL12);
    dst->ttbr1_el1 = mrs(TTBR1_EL12);
    dst->tcr_el1 = mrs(TCR_EL12);
    dst->mair_el1 = mrs(MAIR_EL12);
    dst->amair_el1 = mrs(AMAIR_EL12);
    dst->sctlr_el1 = mrs(SCTLR_EL12);
    dst->vbar_el1 = mrs(VBAR_EL12);
    dst->elr_el1 = mrs(ELR_EL12);
    dst->spsr_el1 = mrs(SPSR_EL12);
    dst->esr_el1 = mrs(ESR_EL12);
    dst->far_el1 = mrs(FAR_EL12);
    dst->afsr0_el1 = mrs(AFSR0_EL12);
    dst->afsr1_el1 = mrs(AFSR1_EL12);
    dst->contextidr_el1 = mrs(CONTEXTIDR_EL12);
    dst->cpacr_el1 = mrs(CPACR_EL12);
    dst->vmsa_lock = mrs(SYS_IMP_APL_VMSA_LOCK_EL12);
    dst->apiakeylo_el1 = mrs(S3_0_C2_C1_0);
    dst->apiakeyhi_el1 = mrs(S3_0_C2_C1_1);
    dst->apibkeylo_el1 = mrs(S3_0_C2_C1_2);
    dst->apibkeyhi_el1 = mrs(S3_0_C2_C1_3);
    dst->apdakeylo_el1 = mrs(S3_0_C2_C2_0);
    dst->apdakeyhi_el1 = mrs(S3_0_C2_C2_1);
    dst->apdbkeylo_el1 = mrs(S3_0_C2_C2_2);
    dst->apdbkeyhi_el1 = mrs(S3_0_C2_C2_3);
    dst->apgakeylo_el1 = mrs(S3_0_C2_C3_0);
    dst->apgakeyhi_el1 = mrs(S3_0_C2_C3_1);

    if (!gxf_live)
        return;

    dst->apctl_el1 = mrs(SYS_IMP_APL_APCTL_EL12);
    dst->apsts_el1 = mrs(SYS_IMP_APL_APSTS_EL12);
    dst->kernkeylo_el1 = mrs(S3_4_C15_C1_0);
    dst->kernkeyhi_el1 = mrs(S3_4_C15_C1_1);
    dst->apl_key_c14[0] = mrs(S3_4_C15_C14_0);
    dst->apl_key_c14[1] = mrs(S3_4_C15_C14_1);
    dst->apl_key_c14[2] = mrs(S3_4_C15_C14_2);
    dst->apl_key_c14[3] = mrs(S3_4_C15_C14_3);
    dst->apl_key_c2[0] = mrs(S3_6_C15_C2_3);
    dst->apl_key_c2[1] = mrs(S3_6_C15_C2_4);
    dst->gxf_config = mrs(SYS_IMP_APL_GXF_CONFIG_EL12);
    dst->gxf_entry = mrs(SYS_IMP_APL_GXF_ENTER_EL12);
    dst->gxf_pabentry = mrs(SYS_IMP_APL_GXF_ABORT_EL12);
    dst->sprr_config = mrs(SYS_IMP_APL_SPRR_CONFIG_EL12);
    dst->sprr_amrange = mrs(SYS_IMP_APL_SPRR_AMRANGE_EL12);
    dst->sprr_pperm = mrs(SYS_IMP_APL_SPRR_PERM_EL12);
    dst->sprr_uperm = mrs(SYS_IMP_APL_SPRR_PERM_EL02);
    dst->sprr_umprr = mrs(SYS_IMP_APL_SPRR_UMPRR_EL12);
    dst->sprr_pmprr = mrs(SYS_IMP_APL_SPRR_PMPRR_EL12);
    dst->sprr_pperm_sh[0] = mrs(SYS_IMP_APL_SPRR_PPERM_SH1_EL12);
    dst->sprr_pperm_sh[1] = mrs(SYS_IMP_APL_SPRR_PPERM_SH2_EL12);
    dst->sprr_pperm_sh[2] = mrs(SYS_IMP_APL_SPRR_PPERM_SH3_EL12);
    dst->sprr_uperm_sh[0] = mrs(SYS_IMP_APL_SPRR_UPERM_SH1_EL12);
    dst->sprr_uperm_sh[1] = mrs(SYS_IMP_APL_SPRR_UPERM_SH2_EL12);
    dst->sprr_uperm_sh[2] = mrs(SYS_IMP_APL_SPRR_UPERM_SH3_EL12);
    dst->vbar_gl1 = mrs(SYS_IMP_APL_VBAR_GL12);
    dst->spsr_gl1 = mrs(SYS_IMP_APL_SPSR_GL12);
    dst->aspsr_gl1 = mrs(SYS_IMP_APL_ASPSR_GL12);
    dst->esr_gl1 = mrs(SYS_IMP_APL_ESR_GL12);
    dst->elr_gl1 = mrs(SYS_IMP_APL_ELR_GL12);
    dst->far_gl1 = mrs(SYS_IMP_APL_FAR_GL12);
    dst->afsr1_gl1 = mrs(SYS_IMP_APL_AFSR1_GL12);
    dst->sp_gl1 = mrs(SYS_IMP_APL_SP_GL12);
    dst->tpidr_gl1 = mrs(SYS_IMP_APL_TPIDR_GL1);
}

static void sptm_restore_gl1_hw(const struct hv_sptm_gl_bank *src, bool gxf_live)
{
    /* Clear guest VMSA_LOCK_EL12 first so TTBR/TCR/SCTLR/VBAR writes succeed */
    msr(SYS_IMP_APL_VMSA_LOCK_EL12, 0);
    sysop("isb");

    msr(TTBR0_EL12, src->ttbr0_el1);
    msr(TTBR1_EL12, src->ttbr1_el1);
    msr(TCR_EL12, src->tcr_el1);
    msr(MAIR_EL12, src->mair_el1);
    msr(AMAIR_EL12, src->amair_el1);
    msr(VBAR_EL12, src->vbar_el1);
    msr(ELR_EL12, src->elr_el1);
    msr(SPSR_EL12, src->spsr_el1);
    msr(ESR_EL12, src->esr_el1);
    msr(FAR_EL12, src->far_el1);
    msr(AFSR0_EL12, src->afsr0_el1);
    msr(AFSR1_EL12, src->afsr1_el1);
    msr(CONTEXTIDR_EL12, src->contextidr_el1);
    msr(CPACR_EL12, src->cpacr_el1);
    msr(S3_0_C2_C1_0, src->apiakeylo_el1);
    msr(S3_0_C2_C1_1, src->apiakeyhi_el1);
    msr(S3_0_C2_C1_2, src->apibkeylo_el1);
    msr(S3_0_C2_C1_3, src->apibkeyhi_el1);
    msr(S3_0_C2_C2_0, src->apdakeylo_el1);
    msr(S3_0_C2_C2_1, src->apdakeyhi_el1);
    msr(S3_0_C2_C2_2, src->apdbkeylo_el1);
    msr(S3_0_C2_C2_3, src->apdbkeyhi_el1);
    msr(S3_0_C2_C3_0, src->apgakeylo_el1);
    msr(S3_0_C2_C3_1, src->apgakeyhi_el1);

    if (gxf_live) {
        msr(SYS_IMP_APL_APCTL_EL12, src->apctl_el1);
        msr(SYS_IMP_APL_APSTS_EL12, src->apsts_el1);
        msr(S3_4_C15_C1_0, src->kernkeylo_el1);
        msr(S3_4_C15_C1_1, src->kernkeyhi_el1);
        msr(S3_4_C15_C14_0, src->apl_key_c14[0]);
        msr(S3_4_C15_C14_1, src->apl_key_c14[1]);
        msr(S3_4_C15_C14_2, src->apl_key_c14[2]);
        msr(S3_4_C15_C14_3, src->apl_key_c14[3]);
        msr(S3_6_C15_C2_3, src->apl_key_c2[0]);
        msr(S3_6_C15_C2_4, src->apl_key_c2[1]);
        if (src->sprr_config & SPRR_CONFIG_EN) {
            msr(SYS_IMP_APL_SPRR_CONFIG_EL12, SPRR_CONFIG_EN);
            sysop("isb");
            msr(SYS_IMP_APL_SPRR_AMRANGE_EL12, src->sprr_amrange);
            msr(SYS_IMP_APL_SPRR_PERM_EL12, src->sprr_pperm);
            msr(SYS_IMP_APL_SPRR_PERM_EL02, src->sprr_uperm);
            msr(SYS_IMP_APL_SPRR_UMPRR_EL12, src->sprr_umprr);
            msr(SYS_IMP_APL_SPRR_PMPRR_EL12, src->sprr_pmprr);
            msr(SYS_IMP_APL_SPRR_PPERM_SH1_EL12, src->sprr_pperm_sh[0]);
            msr(SYS_IMP_APL_SPRR_PPERM_SH2_EL12, src->sprr_pperm_sh[1]);
            msr(SYS_IMP_APL_SPRR_PPERM_SH3_EL12, src->sprr_pperm_sh[2]);
            msr(SYS_IMP_APL_SPRR_UPERM_SH1_EL12, src->sprr_uperm_sh[0]);
            msr(SYS_IMP_APL_SPRR_UPERM_SH2_EL12, src->sprr_uperm_sh[1]);
            msr(SYS_IMP_APL_SPRR_UPERM_SH3_EL12, src->sprr_uperm_sh[2]);
        }
        msr(SYS_IMP_APL_SPRR_CONFIG_EL12, src->sprr_config);
        sysop("isb");
        /*
         * When returning from Host GL2 to lower EL1/GL1, Apple Silicon requires
         * GXF_CONFIG_EL12.EN == 1 (otherwise ERET from GL2->EL1 produces IL=1).
         */
        u64 gxf_cfg = src->gxf_config;
        if (in_gl12() && !(gxf_cfg & GXF_CONFIG_EN))
            gxf_cfg |= GXF_CONFIG_EN;
        msr(SYS_IMP_APL_GXF_CONFIG_EL12, gxf_cfg);
        sysop("isb");
        if (gxf_cfg & GXF_CONFIG_EN) {
            msr(SYS_IMP_APL_GXF_ENTER_EL12, src->gxf_entry);
            msr(SYS_IMP_APL_GXF_ABORT_EL12, src->gxf_pabentry);
            msr(SYS_IMP_APL_VBAR_GL12, src->vbar_gl1);
            msr(SYS_IMP_APL_SPSR_GL12, src->spsr_gl1);
            msr(SYS_IMP_APL_ASPSR_GL12, src->aspsr_gl1);
            msr(SYS_IMP_APL_ESR_GL12, src->esr_gl1);
            msr(SYS_IMP_APL_ELR_GL12, src->elr_gl1);
            msr(SYS_IMP_APL_FAR_GL12, src->far_gl1);
            msr(SYS_IMP_APL_AFSR1_GL12, src->afsr1_gl1);
            msr(SYS_IMP_APL_SP_GL12, src->sp_gl1);
            msr(SYS_IMP_APL_TPIDR_GL1, src->tpidr_gl1);
        }
    }

    sysop("isb");
    msr(SCTLR_EL12, src->sctlr_el1);
    msr(SYS_IMP_APL_VMSA_LOCK_EL12, src->vmsa_lock);
    sysop("dsb ishst");
    sysop("tlbi vmalle1");
    sysop("dsb ish");
    sysop("isb");
}

static u64 sptm_save_gl1_gl2_cb(u64 dst, u64 gxf_live)
{
    sptm_save_gl1_hw((struct hv_sptm_gl_bank *)dst, gxf_live != 0);
    return 0;
}

static u64 sptm_restore_gl1_gl2_cb(u64 src, u64 gxf_live)
{
    sptm_restore_gl1_hw((const struct hv_sptm_gl_bank *)src, gxf_live != 0);
    return 0;
}

static void sptm_save_gl1_safe(struct hv_sptm_gl_bank *dst, bool gxf_live)
{
    if (gxf_enabled() && !in_gl12())
        gl2_call(sptm_save_gl1_gl2_cb, (u64)dst, gxf_live ? 1 : 0, 0, 0);
    else
        sptm_save_gl1_hw(dst, gxf_live);
}

static void sptm_restore_gl1_safe(const struct hv_sptm_gl_bank *src, bool gxf_live)
{
    if (gxf_enabled() && !in_gl12())
        gl2_call(sptm_restore_gl1_gl2_cb, (u64)src, gxf_live ? 1 : 0, 0, 0);
    else
        sptm_restore_gl1_hw(src, gxf_live);
}

/*
 * Compute physical HCR_EL2 for the active domain of this vCPU.
 *  - In vGL2 (SPTM) / vEL2 (XNU): enable HCR_EL2.NV (+ NV2 if supported),
 *    and set NV1 = !guest_vhe (1 before guest enables E2H, 0 in VHE mode).
 *  - In vGL1 (cL4) / vEL1 (L2 VM): clear NV/NV1/NV2 so the domain executes
 *    as a direct hardware GL1/EL1/GL0/EL0 guest with zero NV overhead.
 */
static u64 sptm_compute_hcr(const struct hv_sptm_vcpu *vcpu)
{
    u64 hcr = HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_AMO | HCR_FMO | HCR_VM;
    hcr |= mrs(HCR_EL2) & (HCR_VF | HCR_VI | HCR_VSE);

    u64 pfr0 = mrs(ID_AA64PFR0_EL1);
    u64 pfr1 = mrs(ID_AA64PFR1_EL1);

    if (FIELD_GET(GENMASK(11, 8), pfr1) >= 2)
        hcr |= HCR_ATA | HCR_DCT;

    /* Pass SCXTNUM_EL0/EL1 directly through to hardware when FEAT_CSV2_2/1p2 is present. */
    u64 csv2 = FIELD_GET(GENMASK(59, 56), pfr0);
    if (csv2 >= 2 || (csv2 == 1 && FIELD_GET(GENMASK(35, 32), pfr1) >= 2))
        hcr |= HCR_EnSCXT;

    bool in_vel2 = (vcpu->domain == HV_SPTM_DOM_VGL2_SPTM || vcpu->domain == HV_SPTM_DOM_VEL2_XNU);

    if (in_vel2 && sptm_nv_mode != HV_SPTM_NV_NONE) {
        hcr |= HCR_NV;
        if (sptm_nv_mode == HV_SPTM_NV2)
            hcr |= HCR_NV2;
        if (!vcpu->guest_vhe)
            hcr |= HCR_NV1;
    }

    return hcr;
}

static void sptm_alloc_vncr_pages(struct hv_sptm_vcpu *vcpu, bool unmap_stage2)
{
    bool allocated = false;

    if (!vcpu->vncr_page) {
        vcpu->vncr_page = memalign(SZ_16K, SZ_16K);
        memset(vcpu->vncr_page, 0, SZ_16K);
        allocated = true;
    }
    if (!vcpu->avncr_page) {
        vcpu->avncr_page = memalign(SZ_16K, SZ_16K);
        memset(vcpu->avncr_page, 0, SZ_16K);
        allocated = true;
    }

    if (unmap_stage2 && allocated) {
        hv_unmap(ALIGN_DOWN((u64)vcpu->vncr_page, SZ_16K), SZ_16K);
        hv_unmap(ALIGN_DOWN((u64)vcpu->avncr_page, SZ_16K), SZ_16K);
        sysop("dsb ishst");
        sysop("tlbi vmalls12e1is");
        sysop("dsb ish");
        sysop("isb");
    }
}

static u64 sptm_clear_guest_gxf_cb(void)
{
    exc_count = 0;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    msr(SYS_IMP_APL_GXF_CONFIG_EL12, 0);
    msr(SYS_IMP_APL_SPRR_CONFIG_EL12, 0);
    sysop("isb");
    exc_guard = GUARD_OFF;
    return 0;
}

static void sptm_apply_cpu_config(struct hv_sptm_vcpu *vcpu)
{
    sptm_alloc_vncr_pages(vcpu, false);

    msr(VMPIDR_EL2, mrs(MPIDR_EL1));
    msr(VPIDR_EL2, mrs(MIDR_EL1));

    if (sptm_nv_mode == HV_SPTM_NV2) {
        msr(SYS_VNCR_EL2, (u64)vcpu->vncr_page);
        exc_count = 0;
        exc_guard = GUARD_SKIP | GUARD_SILENT;
        msr(SYS_IMP_APL_AVNCR_EL2, (u64)vcpu->avncr_page);
        sysop("isb");
        exc_guard = GUARD_OFF;
    }

    vcpu->vgl1.apsts_el1 = 1;

    /*
     * Hardware passthrough HACR_EL2 policy:
     *   - Keep TRAP_GXF=0, TRAP_SPRR=0, TRAP_AMX=0 so SPTM, cL4, TXM, and
     *     XNU execute directly on hardware.
     *   - Trap IPI and PM because HCR_EL2.FMO=1 routes physical FIQs to Host EL2,
     *     so hv_exc.c must virtualize IPI_RR/IPI_SR and PMCR0 FIQ state.
     *   - Trap CTRR when iBoot pre-locks hardware CTRR.
     */
    u64 hacr = HACR_TRAP_IPI | HACR_TRAP_PM;
    if (sptm_shadow_ctrr)
        hacr |= HACR_TRAP_CTRR;
    msr(HACR_EL2, hacr);

    msr(VBAR_EL1, (u64)_hv_vectors_start);

    if (sptm_host_gxf_rw) {
        gxf_init();
        gl2_call(hv_install_gl2_vectors, (u64)_hv_gl2_vectors_start, (u64)_hv_genter_entry,
                 (u64)_hv_gl2_vectors_start, 0);
        sptm_host_gl2_active = true;
    }

    hv_write_hcr(sptm_compute_hcr(vcpu));
    sysop("dsb ishst");
    sysop("tlbi alle1is");
    sysop("dsb ish");
    sysop("isb");

    if (sptm_host_gl2_active)
        gl2_call(sptm_clear_guest_gxf_cb, 0, 0, 0, 0);

    msr(SCTLR_EL12, 0x30d50980);
    msr(VBAR_EL12, 0);
    msr(TTBR0_EL12, 0);
    msr(TTBR1_EL12, 0);
    msr(TCR_EL12, 0);
    sysop("isb");

    vcpu->initialized = true;
}

static void sptm_protect_host(void)
{
    u64 host_start = ALIGN_DOWN((u64)_base, SZ_16K);
    u64 host_end = ALIGN_UP((u64)_end, SZ_16K);
    hv_unmap(host_start, host_end - host_start);

    for (int i = 0; i < MAX_CPUS; i++) {
        if (sptm_vcpus[i].vncr_page)
            hv_unmap(ALIGN_DOWN((u64)sptm_vcpus[i].vncr_page, SZ_16K), SZ_16K);
        if (sptm_vcpus[i].avncr_page)
            hv_unmap(ALIGN_DOWN((u64)sptm_vcpus[i].avncr_page, SZ_16K), SZ_16K);
    }

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");

    printf("HV: protected host=[0x%lx..0x%lx) and VNCR/AVNCR pages in Stage-2\n", host_start,
           host_end);
}

int hv_sptm_init(bool trace_domains)
{
    memset(sptm_vcpus, 0, sizeof(sptm_vcpus));
    sptm_trace_domains = trace_domains;
    sptm_host_gl2_active = false;
    sptm_probe_hw();

    /*
     * Clear debug traps set by HV.init() so MDSCR_EL1, OSLAR_EL1, and debug
     * registers pass through directly to hardware instead of trapping to EL2.
     */
    reg_clr(MDCR_EL2, MDCR_TDE | MDCR_TDA | MDCR_TDOSA | MDCR_TDRA);
    sysop("isb");

    struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
    vcpu->domain = HV_SPTM_DOM_VGL2_SPTM;
    vcpu->guest_vhe = true; /* SPTM runs with VHE (HCR_EL2.E2H=1) from early boot */
    sptm_alloc_vncr_pages(vcpu, false);

    sptm_enabled = true;
    return sptm_nv_mode;
}

void hv_sptm_start_primary(void)
{
    sptm_protect_host();

    struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
    vcpu->domain = HV_SPTM_DOM_VGL2_SPTM;
    vcpu->guest_vhe = true;
    sptm_apply_cpu_config(vcpu);
    hv_sptm_enter_prep();
}

void hv_sptm_prepare_secondary(int cpu)
{
    struct hv_sptm_vcpu *vcpu = &sptm_vcpus[cpu];
    sptm_alloc_vncr_pages(vcpu, true);
    if (sptm_host_gxf_rw)
        gxf_alloc_stacks(cpu);
    /* Reset transient vGL2/vEL2 state while preserving vncr_page, avncr_page, and vgl1 across S2R */
    memset(&vcpu->vgl2, 0, sizeof(vcpu->vgl2));
    vcpu->vhcr_el2 = 0;
    vcpu->hacr_el2_shadow = 0;
    vcpu->tpidr_gl2 = 0;
    vcpu->guest_gxf_live = false;
    vcpu->domain = HV_SPTM_DOM_VGL2_SPTM;
    vcpu->guest_vhe = true;
    /*
     * Inherit the boot CPU's live CTRR/CTXR shadow (programmed/locked by
     * SPTM during cold boot) so secondary cores see coherent cluster/SoC CTRR
     * bounds and lock bits.
     */
    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS && boot_cpu_idx != cpu)
        vcpu->ctrr = sptm_vcpus[boot_cpu_idx].ctrr;
}

void hv_sptm_init_secondary(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return;

    sptm_apply_cpu_config(&sptm_vcpus[cpu]);
}

void hv_sptm_enter_prep(void)
{
    if (sptm_host_gl2_active) {
        /*
         * Keep Host SPRR/GXF enabled so once SPTM enables GXF_CONFIG_EL12=1,
         * traps from GL1/EL1 route to Host VBAR_GL2. Cold-boot guest entry
         * runs from unguarded EL2 because hardware rejects GL2->EL1 eret while
         * GXF_CONFIG_EL12==0.
         */
        msr_sync(SYS_IMP_APL_SPRR_CONFIG_EL1, SPRR_CONFIG_EN);
        msr_sync(SYS_IMP_APL_GXF_CONFIG_EL1, GXF_CONFIG_EN);
    }
}

static u64 sptm_teardown_gl2_cb(void)
{
    msr(SYS_IMP_APL_VMSA_LOCK_EL12, 0);
    msr(HACR_EL2, 0);
    msr(VBAR_EL1, (u64)_vectors_start);
    msr(HCR_EL2,
        HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO | HCR_FMO);
    sysop("isb");
    return 0;
}

void hv_sptm_teardown_cpu(void)
{
    if (in_gl12()) {
        sptm_teardown_gl2_cb();
        hv_leave_gl2();
    } else if (gxf_enabled()) {
        gl2_call(sptm_teardown_gl2_cb, 0, 0, 0, 0);
    } else {
        msr(VBAR_EL1, (u64)_vectors_start);
        msr(HCR_EL2,
            HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO | HCR_FMO);
        sysop("isb");
    }

    if (sptm_host_gl2_active) {
        msr_sync(SYS_IMP_APL_GXF_CONFIG_EL1, 0);
        if (!cpu_features->mmu_sprr)
            msr_sync(SYS_IMP_APL_SPRR_CONFIG_EL1, 0);
    }
}

void hv_sptm_finish(void)
{
    sptm_enabled = false;
    hv_sptm_dump_stats(smp_id());
}

static void sptm_sync_vncr_to_bank(const struct hv_sptm_vcpu *vcpu, struct hv_sptm_gl_bank *dst)
{
    dst->sctlr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_SCTLR_EL1);
    dst->ttbr0_el1 = sptm_vncr_read(vcpu, VNCR_OFF_TTBR0_EL1);
    dst->ttbr1_el1 = sptm_vncr_read(vcpu, VNCR_OFF_TTBR1_EL1);
    dst->tcr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_TCR_EL1);
    dst->mair_el1 = sptm_vncr_read(vcpu, VNCR_OFF_MAIR_EL1);
    dst->amair_el1 = sptm_vncr_read(vcpu, VNCR_OFF_AMAIR_EL1);
    dst->vbar_el1 = sptm_vncr_read(vcpu, VNCR_OFF_VBAR_EL1);
    dst->elr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_ELR_EL1);
    dst->spsr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_SPSR_EL1);
    dst->esr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_ESR_EL1);
    dst->far_el1 = sptm_vncr_read(vcpu, VNCR_OFF_FAR_EL1);
    dst->afsr0_el1 = sptm_vncr_read(vcpu, VNCR_OFF_AFSR0_EL1);
    dst->afsr1_el1 = sptm_vncr_read(vcpu, VNCR_OFF_AFSR1_EL1);
    dst->contextidr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_CONTEXTIDR_EL1);
    dst->cpacr_el1 = sptm_vncr_read(vcpu, VNCR_OFF_CPACR_EL1);
}

static void sptm_sync_bank_to_vncr(struct hv_sptm_vcpu *vcpu, const struct hv_sptm_gl_bank *src)
{
    sptm_vncr_write(vcpu, VNCR_OFF_SCTLR_EL1, src->sctlr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_TTBR0_EL1, src->ttbr0_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_TTBR1_EL1, src->ttbr1_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_TCR_EL1, src->tcr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_MAIR_EL1, src->mair_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_AMAIR_EL1, src->amair_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_VBAR_EL1, src->vbar_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_ELR_EL1, src->elr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_SPSR_EL1, src->spsr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_ESR_EL1, src->esr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_FAR_EL1, src->far_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_AFSR0_EL1, src->afsr0_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_AFSR1_EL1, src->afsr1_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_CONTEXTIDR_EL1, src->contextidr_el1);
    sptm_vncr_write(vcpu, VNCR_OFF_CPACR_EL1, src->cpacr_el1);
}

static void sptm_switch_domain(struct hv_sptm_vcpu *vcpu, enum hv_sptm_domain next_domain)
{
    if (vcpu->domain == next_domain)
        return;

    bool old_is_el1 =
        (vcpu->domain == HV_SPTM_DOM_VGL1_CL4 || vcpu->domain == HV_SPTM_DOM_VEL1_GUEST);
    bool new_is_el1 =
        (next_domain == HV_SPTM_DOM_VGL1_CL4 || next_domain == HV_SPTM_DOM_VEL1_GUEST);

    if (!vcpu->guest_gxf_live && in_gl12()) {
        if (mrs(SYS_IMP_APL_GXF_CONFIG_EL12) & GXF_CONFIG_EN)
            vcpu->guest_gxf_live = true;
    }

    if (sptm_trace_domains &&
        (vcpu->stats.domain_switches <= 60 || (vcpu->stats.domain_switches % 1000) == 0)) {
        printf("HV-SPTM[cpu%d]: domain %d -> %d (gxf_live=%d, sw#%lu)\n", smp_id(), vcpu->domain,
               next_domain, vcpu->guest_gxf_live, vcpu->stats.domain_switches);
    }

    /*
     * Multiplex physical EL1/GL1 hardware registers when crossing between
     * SPTM/XNU (vGL2/vEL2, NV=1) and ExclaveOS/cL4 (vGL1/vEL1, NV=0).
     */
    if (old_is_el1 != new_is_el1) {
        if (old_is_el1) {
            sptm_save_gl1_safe(&vcpu->vgl1, vcpu->guest_gxf_live);
            sptm_sync_bank_to_vncr(vcpu, &vcpu->vgl1);
            sptm_restore_gl1_safe(&vcpu->vgl2, vcpu->guest_gxf_live);
        } else {
            sptm_save_gl1_safe(&vcpu->vgl2, vcpu->guest_gxf_live);
            sptm_sync_vncr_to_bank(vcpu, &vcpu->vgl1);
            sptm_restore_gl1_safe(&vcpu->vgl1, vcpu->guest_gxf_live);
        }
    }

    vcpu->domain = next_domain;
    vcpu->stats.domain_switches++;

    hv_write_hcr(sptm_compute_hcr(vcpu));
    sysop("isb");
}

/*
 * Handle trapped ERET / ERETAA / ERETAB under HCR_EL2.NV=1 (ESR_EC_ERET = 0x1a)
 * and trapped GEXIT (ESR_EC_IMPDEF, ISS == 0x22).
 * Decodes target SPSR + target Guarded bit to dispatch:
 *   - vGL2 (SPTM) -> vEL2 (XNU)        : keep NV=1, clear ASPSR.G
 *   - vGL2 (SPTM) -> vGL1 (cL4)        : swap GL1 bank -> vgl1, clear NV, set ASPSR.G=1
 *   - vGL2 (SPTM) -> vGL0 (TXM)        : enter EL0t with ASPSR.G=1
 *   - vEL2 (XNU)  -> vEL0 (userspace)  : enter EL0t with ASPSR.G=0
 *   - vGL2/vEL2   -> vEL1 (L2 guest)   : clear NV, clear ASPSR.G=0
 */
static bool sptm_handle_eret_trap(struct exc_info *ctx, u64 *aspsr_gl2, bool is_gexit)
{
    struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
    vcpu->stats.eret_traps++;

    bool from_guarded = (*aspsr_gl2 & GXF_STATUS_GUARDED) != 0;
    u64 from_aspsr = *aspsr_gl2;
    u64 target_spsr, target_elr;
    u64 target_aspsr = 0;
    bool target_guarded = false;

    if (from_guarded) {
        /* ERET/GEXIT from physical GL1 (SPTM in vGL2): read GL12 exception link regs */
        target_spsr = mrs(SYS_IMP_APL_SPSR_GL12);
        target_elr = mrs(SYS_IMP_APL_ELR_GL12);
        target_aspsr = mrs(SYS_IMP_APL_ASPSR_GL12);
        if (is_gexit) {
            /* GEXIT always drops guarded mode (GL2 -> unguarded EL2/EL1, G=0). */
            target_aspsr = 0;
            target_guarded = false;
        } else {
            /*
             * On Apple Silicon GXF, ERET from guarded mode (GL2/GL1) always
             * returns to guarded mode (GL0/GL1/GL2, G=1) regardless of whether
             * ASPSR_GL12 still holds 0 from a preceding unguarded EL1 genter.
             */
            target_aspsr |= GXF_STATUS_GUARDED;
            target_guarded = true;
        }
    } else {
        target_spsr = vcpu->guest_vhe ? mrs(SPSR_EL12) : sptm_vncr_read(vcpu, VNCR_OFF_SPSR_EL1);
        target_elr = vcpu->guest_vhe ? mrs(ELR_EL12) : sptm_vncr_read(vcpu, VNCR_OFF_ELR_EL1);
        target_aspsr = 0;
        target_guarded = false;
    }

    /* Strip PAC bits for ERETAA / ERETAB (ISS[1] == 1, only for ERET trap) */
    if (!is_gexit && (FIELD_GET(ESR_ISS, ctx->esr) & BIT(1))) {
        if (target_elr & BIT(55))
            target_elr |= 0xff80000000000000ULL;
        else
            target_elr &= 0x007fffffffffffffULL;
    }

    u64 target_mode = FIELD_GET(SPSR_M_EL, target_spsr);

    if (sptm_trace_domains &&
        (vcpu->stats.eret_traps <= 80 || (is_gexit && vcpu->stats.eret_traps <= 120) ||
         (vcpu->stats.eret_traps % 100000) == 0)) {
        printf("HV-SPTM[cpu%d]: %s trap #%lu (fromA=0x%lx->0x%lx) ELR=0x%lx -> target ELR=0x%lx "
               "SPSR=0x%lx G=%d x0=0x%lx x1=0x%lx\n",
               smp_id(), is_gexit ? "GEXIT" : "ERET", vcpu->stats.eret_traps, from_aspsr,
               target_aspsr, ctx->elr, target_elr, target_spsr, target_guarded, ctx->regs[0],
               ctx->regs[1]);
    }

    *aspsr_gl2 = target_aspsr;

    /*
     * When unguarded XNU (vEL2) executes ERET to return from its Virtual FIQ
     * handler, re-evaluate hv_update_fiq() immediately so HCR_EL2.VF is cleared
     * and VM_TMR_FIQ_ENA_EL2 is re-armed without waiting for the next tick.
     */
    if (!from_guarded && (mrs(HCR_EL2) & HCR_VF))
        hv_update_fiq();

    switch (target_mode) {
        case SPSR_M_EL2T:
        case SPSR_M_EL2H: {
            /* Returning within vEL2/vGL2 (map EL2t/EL2h -> physical EL1t/EL1h under NV) */
            u64 phys_mode = (target_mode == SPSR_M_EL2H) ? SPSR_M_EL1H : SPSR_M_EL1T;
            ctx->spsr = (target_spsr & ~SPSR_M_EL) | phys_mode;
            ctx->elr = target_elr;
            if (!target_guarded)
                *aspsr_gl2 = 0;
            sptm_switch_domain(vcpu, target_guarded ? HV_SPTM_DOM_VGL2_SPTM : HV_SPTM_DOM_VEL2_XNU);
            return true;
        }
        case SPSR_M_EL1T:
        case SPSR_M_EL1H: {
            /* Entering lower privileged domain: vGL1 (cL4) if G=1, else vEL1 (L2 VM) */
            ctx->spsr = target_spsr;
            ctx->elr = target_elr;
            if (target_guarded)
                sptm_switch_domain(vcpu, HV_SPTM_DOM_VGL1_CL4);
            else
                sptm_switch_domain(vcpu, HV_SPTM_DOM_VEL1_GUEST);
            return true;
        }
        case SPSR_M_EL0: {
            /* Entering user mode: vGL0 (TXM / ExclaveApp) if G=1, else vEL0 (macOS app) */
            ctx->spsr = target_spsr;
            ctx->elr = target_elr;
            if (!target_guarded)
                *aspsr_gl2 = 0;
            return true;
        }
        default:
            printf("HV-SPTM: unexpected ERET target mode 0x%lx (SPSR=0x%lx)\n", target_mode,
                   target_spsr);
            return false;
    }
}

/*
 * Handle trapped/escalated `genter` from physical GL1/EL1 (e.g. cL4 in GL1
 * calling SPTM in vGL2, or XNU when hardware traps genter under NV=1).
 */
static bool sptm_handle_genter(struct exc_info *ctx, u64 *aspsr_gl2, bool elr_is_next)
{
    struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
    vcpu->stats.genter_traps++;

    u64 ret_elr = elr_is_next ? ctx->elr : (ctx->elr + 4);
    u64 ret_spsr = ctx->spsr;
    u64 ret_aspsr = *aspsr_gl2;

    /* If genter came from vEL2 (XNU running in physical EL1 under NV=1), expose EL2 mode to SPTM */
    if (vcpu->domain == HV_SPTM_DOM_VEL2_XNU) {
        u64 m = FIELD_GET(SPSR_M_EL, ret_spsr);
        if (m == SPSR_M_EL1H)
            ret_spsr = (ret_spsr & ~SPSR_M_EL) | SPSR_M_EL2H;
        else if (m == SPSR_M_EL1T)
            ret_spsr = (ret_spsr & ~SPSR_M_EL) | SPSR_M_EL2T;
    }

    /* Switch active domain to SPTM (vGL2 in physical GL1, NV=1, G=1) */
    sptm_switch_domain(vcpu, HV_SPTM_DOM_VGL2_SPTM);

    if (!vcpu->vgl2.gxf_entry && in_gl12())
        vcpu->vgl2.gxf_entry = mrs(SYS_IMP_APL_GXF_ENTER_EL12);

    if (!vcpu->vgl2.gxf_entry) {
        printf("HV-SPTM[cpu%d]: genter from ELR=0x%lx but vGL2 gxf_entry is unset!\n", smp_id(),
               ctx->elr);
        return false;
    }

    /* Record return point in SPTM's GL2 exception link registers (shadow + live HW) */
    vcpu->vgl2.elr_gl1 = ret_elr;
    vcpu->vgl2.spsr_gl1 = ret_spsr;
    vcpu->vgl2.aspsr_gl1 = ret_aspsr;
    if (in_gl12()) {
        msr(SYS_IMP_APL_ELR_GL12, ret_elr);
        msr(SYS_IMP_APL_SPSR_GL12, ret_spsr);
        msr(SYS_IMP_APL_ASPSR_GL12, ret_aspsr);
    }

    ctx->elr = vcpu->vgl2.gxf_entry;
    ctx->spsr = SPTM_PSTATE_EL1H_MASKED;
    *aspsr_gl2 |= GXF_STATUS_GUARDED;
    return true;
}

/*
 * Handle trapped Apple CTRR / AMCC RO / VMSA_LOCK registers.
 * Allows SPTM to configure and lock its virtual CTRR region cleanly even
 * when iBoot pre-locked hardware CTRR_LOCK_EL2 in nosptm mode.
 */
static bool sptm_handle_ctrr_msr(struct hv_sptm_vcpu *vcpu, u64 reg, u64 *regs, u64 rt,
                                 bool is_read)
{
    u64 *slot = NULL;

    u64 op0 = FIELD_GET(ESR_ISS_MSR_OP0, reg);
    u64 op1 = FIELD_GET(ESR_ISS_MSR_OP1, reg);
    u64 crn = FIELD_GET(ESR_ISS_MSR_CRn, reg);
    u64 crm = FIELD_GET(ESR_ISS_MSR_CRm, reg);
    u64 op2 = FIELD_GET(ESR_ISS_MSR_OP2, reg);

    if (op0 == 3 && op1 == 0 && crn == 11 && crm == 9 && (op2 == 0 || op2 == 1)) {
        /* MTE TagOffset_EL2 / EL1 (S3_0_C11_C9_{0,1}): collateral of HACR_TRAP_CTRR, pass through
         */
        vcpu->stats.ctrr_traps++;
        if (is_read && rt < 31) {
            u64 tag_val = 0;
            if (op2 == 0)
                __asm__ volatile("mrs %0, S3_0_C11_C9_0" : "=r"(tag_val));
            else
                __asm__ volatile("mrs %0, S3_0_C11_C9_1" : "=r"(tag_val));
            regs[rt] = tag_val;
        }
        return true;
    }

    if (op0 == 3 && crn == 11 && crm <= 8 && (op1 == 0 || op1 == 4 || op1 == 6)) {
        u32 bank = (op1 == 0) ? 0 : (op1 == 4 ? 1 : 2);
        slot = &vcpu->ctrr.c11[bank][crm][op2];
    } else {
        switch (reg) {
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_LWR_EL1):
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_LWR_EL12):
                slot = &vcpu->ctrr.a_lwr_el1;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_UPR_EL1):
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_UPR_EL12):
                slot = &vcpu->ctrr.a_upr_el1;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_CTL_EL1):
            case SYSREG_ISS(SYS_IMP_APL_CTRR_CTL_EL12):
                slot = &vcpu->ctrr.ctl_el1;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_LOCK_EL1):
            case SYSREG_ISS(SYS_IMP_APL_CTRR_LOCK_EL12):
                slot = &vcpu->ctrr.lock_el1;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_LWR_EL2):
                slot = &vcpu->ctrr.a_lwr_el2;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_A_UPR_EL2):
                slot = &vcpu->ctrr.a_upr_el2;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_CTL_EL2):
                slot = &vcpu->ctrr.ctl_el2;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_LOCK_EL2):
                slot = &vcpu->ctrr.lock_el2;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_B_LWR_EL12):
            case SYSREG_ISS(sys_reg(3, 4, 15, 11, 2)):
                slot = &vcpu->ctrr.b_lwr_el12;
                break;
            case SYSREG_ISS(SYS_IMP_APL_CTRR_B_UPR_EL12):
            case SYSREG_ISS(sys_reg(3, 4, 15, 11, 3)):
                slot = &vcpu->ctrr.b_upr_el12;
                break;
            case SYSREG_ISS(SYS_IMP_APL_AMCC_RORGN_BEGIN):
                slot = &vcpu->ctrr.amcc_rorgn_begin;
                break;
            case SYSREG_ISS(SYS_IMP_APL_AMCC_RORGN_END):
                slot = &vcpu->ctrr.amcc_rorgn_end;
                break;
            case SYSREG_ISS(SYS_IMP_APL_VMSA_LOCK_EL1):
                slot = &vcpu->vgl2.vmsa_lock;
                break;
            case SYSREG_ISS(SYS_IMP_APL_VMSA_LOCK_EL12):
            case SYSREG_ISS(sys_reg(3, 4, 15, 9, 7)):
                slot = &vcpu->vgl1.vmsa_lock;
                break;
            default:
                return false;
        }
    }

    vcpu->stats.ctrr_traps++;
    if (is_read) {
        if (rt < 31)
            regs[rt] = *slot;
    } else {
        u64 val = rt < 31 ? regs[rt] : 0;
        /*
         * Respect hardware CTRR lock bits (writes are ignored once locked):
         *  - Legacy EL1 CTRR regs locked by lock_el1 BIT(0)
         *  - Legacy EL2 CTRR regs locked by lock_el2 BIT(0)
         *  - M4/M5 ACC CTRR/CTXR lock/cfg regs locked by BIT(63)
         */
        bool locked = false;
        if (slot == &vcpu->ctrr.ctl_el1 || slot == &vcpu->ctrr.lock_el1 ||
            slot == &vcpu->ctrr.a_lwr_el1 || slot == &vcpu->ctrr.a_upr_el1) {
            locked = (vcpu->ctrr.lock_el1 & BIT(0)) != 0;
        } else if (slot == &vcpu->ctrr.ctl_el2 || slot == &vcpu->ctrr.lock_el2 ||
                   slot == &vcpu->ctrr.a_lwr_el2 || slot == &vcpu->ctrr.a_upr_el2 ||
                   slot == &vcpu->ctrr.b_lwr_el12 || slot == &vcpu->ctrr.b_upr_el12) {
            locked = (vcpu->ctrr.lock_el2 & BIT(0)) != 0;
        } else if (op0 == 3 && op1 == 0 && crn == 11) {
            bool is_bound =
                (crm == 0 || crm == 2 || crm == 3 || crm == 4 || crm == 7 ||
                 (crm == 5 && op2 <= 1) || (crm == 6 && op2 >= 6) || (crm == 8 && op2 <= 1));
            if (is_bound)
                val &= ~0xfffULL;
            else if (*slot & BIT(63))
                locked = true;
        }
        if (!locked)
            *slot = val;
    }
    return true;
}

static u64 sptm_mirror_gxf_to_hw_gl1(u64 reg, u64 val)
{
    switch (reg) {
        case SYSREG_ISS(SYS_IMP_APL_SPRR_CONFIG_EL2):
            msr(SYS_IMP_APL_SPRR_CONFIG_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_AMRANGE_EL2):
            msr(SYS_IMP_APL_SPRR_AMRANGE_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PERM_EL2):
            msr(SYS_IMP_APL_SPRR_PERM_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UMPRR_EL2):
            msr(SYS_IMP_APL_SPRR_UMPRR_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PMPRR_EL2):
            msr(SYS_IMP_APL_SPRR_PMPRR_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH1_EL2):
            msr(SYS_IMP_APL_SPRR_PPERM_SH1_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH2_EL2):
            msr(SYS_IMP_APL_SPRR_PPERM_SH2_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH3_EL2):
            msr(SYS_IMP_APL_SPRR_PPERM_SH3_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH1_EL2):
            msr(SYS_IMP_APL_SPRR_UPERM_SH1_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH2_EL2):
            msr(SYS_IMP_APL_SPRR_UPERM_SH2_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH3_EL2):
            msr(SYS_IMP_APL_SPRR_UPERM_SH3_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_CONFIG_EL2):
            msr(SYS_IMP_APL_GXF_CONFIG_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_ENTRY_EL2):
            msr(SYS_IMP_APL_GXF_ENTER_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_PABENTRY_EL2):
            msr(SYS_IMP_APL_GXF_ABORT_EL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_VBAR_GL2):
            msr(SYS_IMP_APL_VBAR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPSR_GL2):
            msr(SYS_IMP_APL_SPSR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ASPSR_GL2):
            msr(SYS_IMP_APL_ASPSR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ESR_GL2):
            msr(SYS_IMP_APL_ESR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ELR_GL2):
            msr(SYS_IMP_APL_ELR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_FAR_GL2):
            msr(SYS_IMP_APL_FAR_GL12, val);
            break;
        case SYSREG_ISS(SYS_IMP_APL_AFSR1_GL2):
            msr(SYS_IMP_APL_AFSR1_GL12, val);
            break;
    }
    sysop("isb");
    return 0;
}

static u64 sptm_read_gxf_from_hw_gl1(u64 reg, u64 fallback)
{
    u64 val = fallback;
    switch (reg) {
        case SYSREG_ISS(SYS_IMP_APL_SPSR_GL2):
            val = mrs(SYS_IMP_APL_SPSR_GL12);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ASPSR_GL2):
            val = mrs(SYS_IMP_APL_ASPSR_GL12);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ESR_GL2):
            val = mrs(SYS_IMP_APL_ESR_GL12);
            break;
        case SYSREG_ISS(SYS_IMP_APL_ELR_GL2):
            val = mrs(SYS_IMP_APL_ELR_GL12);
            break;
        case SYSREG_ISS(SYS_IMP_APL_FAR_GL2):
            val = mrs(SYS_IMP_APL_FAR_GL12);
            break;
        case SYSREG_ISS(SYS_IMP_APL_AFSR1_GL2):
            val = mrs(SYS_IMP_APL_AFSR1_GL12);
            break;
        default:
            break;
    }
    return val;
}

/*
 * Handle trapped Apple GXF/SPRR *_EL2 / *_GL2 / *_EL12 / *_GL12 accesses from
 * SPTM running in physical GL1 (vGL2).
 *
 * - *_EL12 / *_GL12 accesses target cL4's vGL1 bank (staged in vcpu->vgl1 and
 *   committed to hardware GL1 registers on vGL2 -> vGL1 transition).
 * - *_EL2 / *_GL2 accesses target SPTM's own vGL2 bank AND are forwarded to
 *   physical *_EL12 / *_GL12 hardware registers so SPTM executes natively in GL1.
 */
static bool sptm_handle_gxf_msr(struct hv_sptm_vcpu *vcpu, u64 reg, u64 *regs, u64 rt, bool is_read)
{
    u64 *slot = NULL;
    bool mirror_to_hw_gl1 = false;

    switch (reg) {
        /* SPTM configuring cL4 (vGL1) via *_EL12 / *_GL12 encodings */
        case SYSREG_ISS(SYS_IMP_APL_GXF_CONFIG_EL12):
            slot = &vcpu->vgl1.gxf_config;
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_ENTER_EL12):
            slot = &vcpu->vgl1.gxf_entry;
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_ABORT_EL12):
            slot = &vcpu->vgl1.gxf_pabentry;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_CONFIG_EL12):
            slot = &vcpu->vgl1.sprr_config;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_AMRANGE_EL12):
            slot = &vcpu->vgl1.sprr_amrange;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PERM_EL12):
            slot = &vcpu->vgl1.sprr_pperm;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PERM_EL02):
            slot = &vcpu->vgl1.sprr_uperm;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UMPRR_EL12):
            slot = &vcpu->vgl1.sprr_umprr;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PMPRR_EL12):
            slot = &vcpu->vgl1.sprr_pmprr;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH1_EL12):
            slot = &vcpu->vgl1.sprr_pperm_sh[0];
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH2_EL12):
            slot = &vcpu->vgl1.sprr_pperm_sh[1];
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH3_EL12):
            slot = &vcpu->vgl1.sprr_pperm_sh[2];
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH1_EL12):
            slot = &vcpu->vgl1.sprr_uperm_sh[0];
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH2_EL12):
            slot = &vcpu->vgl1.sprr_uperm_sh[1];
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH3_EL12):
            slot = &vcpu->vgl1.sprr_uperm_sh[2];
            break;
        case SYSREG_ISS(SYS_IMP_APL_VBAR_GL12):
            slot = &vcpu->vgl1.vbar_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPSR_GL12):
            slot = &vcpu->vgl1.spsr_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ASPSR_GL12):
            slot = &vcpu->vgl1.aspsr_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ESR_GL12):
            slot = &vcpu->vgl1.esr_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ELR_GL12):
            slot = &vcpu->vgl1.elr_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_FAR_GL12):
            slot = &vcpu->vgl1.far_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_AFSR1_GL12):
            slot = &vcpu->vgl1.afsr1_gl1;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SP_GL12):
            slot = &vcpu->vgl1.sp_gl1;
            break;

        /* SPTM configuring its own vGL2 via explicit *_EL2 / *_GL2 encodings */
        case SYSREG_ISS(SYS_IMP_APL_GXF_CONFIG_EL2):
            slot = &vcpu->vgl2.gxf_config;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_ENTRY_EL2):
            slot = &vcpu->vgl2.gxf_entry;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_GXF_PABENTRY_EL2):
            slot = &vcpu->vgl2.gxf_pabentry;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_CONFIG_EL2):
            slot = &vcpu->vgl2.sprr_config;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_AMRANGE_EL2):
            slot = &vcpu->vgl2.sprr_amrange;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PERM_EL2):
            slot = &vcpu->vgl2.sprr_pperm;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UMPRR_EL2):
            slot = &vcpu->vgl2.sprr_umprr;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PMPRR_EL2):
            slot = &vcpu->vgl2.sprr_pmprr;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH1_EL2):
            slot = &vcpu->vgl2.sprr_pperm_sh[0];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH2_EL2):
            slot = &vcpu->vgl2.sprr_pperm_sh[1];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_PPERM_SH3_EL2):
            slot = &vcpu->vgl2.sprr_pperm_sh[2];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH1_EL2):
            slot = &vcpu->vgl2.sprr_uperm_sh[0];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH2_EL2):
            slot = &vcpu->vgl2.sprr_uperm_sh[1];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPRR_UPERM_SH3_EL2):
            slot = &vcpu->vgl2.sprr_uperm_sh[2];
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_TPIDR_GL2):
            slot = &vcpu->tpidr_gl2;
            mirror_to_hw_gl1 = false;
            break;
        case SYSREG_ISS(SYS_IMP_APL_VBAR_GL2):
            slot = &vcpu->vgl2.vbar_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_SPSR_GL2):
            slot = &vcpu->vgl2.spsr_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ASPSR_GL2):
            slot = &vcpu->vgl2.aspsr_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ESR_GL2):
            slot = &vcpu->vgl2.esr_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_ELR_GL2):
            slot = &vcpu->vgl2.elr_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_FAR_GL2):
            slot = &vcpu->vgl2.far_gl1;
            mirror_to_hw_gl1 = true;
            break;
        case SYSREG_ISS(SYS_IMP_APL_AFSR1_GL2):
            slot = &vcpu->vgl2.afsr1_gl1;
            mirror_to_hw_gl1 = true;
            break;
        default:
            return false;
    }

    vcpu->stats.gxf_sysreg_traps++;
    if (is_read) {
        u64 rval = *slot;
        if (mirror_to_hw_gl1 && sptm_host_gxf_rw) {
            if (gxf_enabled() && !in_gl12())
                rval = gl2_call(sptm_read_gxf_from_hw_gl1, reg, rval, 0, 0);
            else
                rval = sptm_read_gxf_from_hw_gl1(reg, rval);
            *slot = rval;
        }
        if (rt < 31)
            regs[rt] = rval;
        return true;
    }

    u64 val = rt < 31 ? regs[rt] : 0;
    *slot = val;

    if (reg == SYSREG_ISS(SYS_IMP_APL_GXF_CONFIG_EL2) && (val & GXF_CONFIG_EN))
        vcpu->guest_gxf_live = true;

    /* Forward SPTM's explicit EL2/GL2 config directly to hardware GL1. */
    if (mirror_to_hw_gl1 && sptm_host_gxf_rw) {
        if (gxf_enabled() && !in_gl12())
            gl2_call(sptm_mirror_gxf_to_hw_gl1, reg, val, 0, 0);
        else
            sptm_mirror_gxf_to_hw_gl1(reg, val);
    }

    return true;
}

/*
 * Handle trapped architectural ARMv8.4 EL2/EL12 system registers (for registers
 * not redirected to VNCR_EL2 such as HACR_EL2, or FEAT_NV fallback when NV2=0).
 */
static bool sptm_handle_nv_arch_msr(struct hv_sptm_vcpu *vcpu, u64 reg, u64 *regs, u64 rt,
                                    bool is_read)
{
    u32 vncr_off = 0xffffffffU;

    switch (reg) {
        case SYSREG_ISS(SYS_HCR_EL2): {
            vcpu->stats.nv_sysreg_traps++;
            if (is_read) {
                if (rt < 31)
                    regs[rt] = vcpu->vhcr_el2;
                return true;
            }
            u64 val = rt < 31 ? regs[rt] : 0;
            vcpu->vhcr_el2 = val;
            sptm_vncr_write(vcpu, VNCR_OFF_HCR_EL2, val);
            bool new_vhe = (val & HCR_E2H) != 0;
            if (new_vhe != vcpu->guest_vhe) {
                vcpu->guest_vhe = new_vhe;
                hv_write_hcr(sptm_compute_hcr(vcpu));
                sysop("isb");
            }
            return true;
        }
        case SYSREG_ISS(SYS_HACR_EL2):
            vcpu->stats.nv_sysreg_traps++;
            if (is_read) {
                if (rt < 31)
                    regs[rt] = vcpu->hacr_el2_shadow;
            } else {
                vcpu->hacr_el2_shadow = rt < 31 ? regs[rt] : 0;
            }
            return true;
        case SYSREG_ISS(SYS_VTTBR_EL2):
            vncr_off = VNCR_OFF_VTTBR_EL2;
            break;
        case SYSREG_ISS(SYS_VTCR_EL2):
            vncr_off = VNCR_OFF_VTCR_EL2;
            break;
        case SYSREG_ISS(SYS_CPTR_EL2):
            vncr_off = VNCR_OFF_CPTR_EL2;
            break;
        case SYSREG_ISS(SYS_MDCR_EL2):
            vncr_off = VNCR_OFF_MDCR_EL2;
            break;
        case SYSREG_ISS(SYS_CNTHCTL_EL2):
            vncr_off = VNCR_OFF_CNTHCTL_EL2;
            break;
        case SYSREG_ISS(SYS_CNTVOFF_EL2):
            vncr_off = VNCR_OFF_CNTVOFF_EL2;
            break;
        case SYSREG_ISS(SYS_VMPIDR_EL2):
            vncr_off = VNCR_OFF_VMPIDR_EL2;
            break;
        case SYSREG_ISS(SYS_VPIDR_EL2):
            vncr_off = VNCR_OFF_VPIDR_EL2;
            break;
        case SYSREG_ISS(SYS_ACTLR_EL2):
            vncr_off = VNCR_OFF_ACTLR_EL2;
            break;
        case SYSREG_ISS(SYS_TPIDR_EL2):
            vncr_off = VNCR_OFF_TPIDR_EL2;
            break;
        case SYSREG_ISS(SYS_SCTLR_EL12):
            vncr_off = VNCR_OFF_SCTLR_EL1;
            break;
        case SYSREG_ISS(SYS_TTBR0_EL12):
            vncr_off = VNCR_OFF_TTBR0_EL1;
            break;
        case SYSREG_ISS(SYS_TTBR1_EL12):
            vncr_off = VNCR_OFF_TTBR1_EL1;
            break;
        case SYSREG_ISS(SYS_TCR_EL12):
            vncr_off = VNCR_OFF_TCR_EL1;
            break;
        case SYSREG_ISS(SYS_MAIR_EL12):
            vncr_off = VNCR_OFF_MAIR_EL1;
            break;
        case SYSREG_ISS(SYS_AMAIR_EL12):
            vncr_off = VNCR_OFF_AMAIR_EL1;
            break;
        case SYSREG_ISS(SYS_VBAR_EL12):
            vncr_off = VNCR_OFF_VBAR_EL1;
            break;
        case SYSREG_ISS(SYS_ELR_EL12):
            vncr_off = VNCR_OFF_ELR_EL1;
            break;
        case SYSREG_ISS(SYS_SPSR_EL12):
            vncr_off = VNCR_OFF_SPSR_EL1;
            break;
        case SYSREG_ISS(SYS_ESR_EL12):
            vncr_off = VNCR_OFF_ESR_EL1;
            break;
        case SYSREG_ISS(SYS_FAR_EL12):
            vncr_off = VNCR_OFF_FAR_EL1;
            break;
        case SYSREG_ISS(SYS_CONTEXTIDR_EL12):
            vncr_off = VNCR_OFF_CONTEXTIDR_EL1;
            break;
        case SYSREG_ISS(SYS_CPACR_EL12):
            vncr_off = VNCR_OFF_CPACR_EL1;
            break;
        case SYSREG_ISS(SYS_AFSR0_EL12):
            vncr_off = VNCR_OFF_AFSR0_EL1;
            break;
        case SYSREG_ISS(SYS_AFSR1_EL12):
            vncr_off = VNCR_OFF_AFSR1_EL1;
            break;
        default:
            return false;
    }

    vcpu->stats.nv_sysreg_traps++;
    if (is_read) {
        if (rt < 31)
            regs[rt] = sptm_vncr_read(vcpu, vncr_off);
    } else {
        sptm_vncr_write(vcpu, vncr_off, rt < 31 ? regs[rt] : 0);
    }
    return true;
}

static bool sptm_handle_msr(struct exc_info *ctx, u64 iss)
{
    struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
    u64 reg = iss & (ESR_ISS_MSR_OP0 | ESR_ISS_MSR_OP2 | ESR_ISS_MSR_OP1 | ESR_ISS_MSR_CRn |
                     ESR_ISS_MSR_CRm);
    u64 rt = FIELD_GET(ESR_ISS_MSR_Rt, iss);
    bool is_read = (iss & ESR_ISS_MSR_DIR) != 0;

    vcpu->stats.msr_traps++;
    ctx->regs[31] = 0;

    if (FIELD_GET(ESR_ISS_MSR_OP0, reg) == 1 &&
        (FIELD_GET(ESR_ISS_MSR_CRn, reg) == 8 || FIELD_GET(ESR_ISS_MSR_CRn, reg) == 9)) {
        /*
         * Under FEAT_NV, VA/ASID-scoped Stage-1 TLBIs execute natively without
         * trapping; only EL2-scoped invalidations (e.g. TLBI ALLE1OSNXS /
         * VMALLS12E1*) trap here.
         */
        sysop("dsb ishst");
        sysop("tlbi vmalls12e1is");
        sysop("dsb ish");
        sysop("isb");
        return true;
    }

    /*
     * Pass through EL2/GL2 impdef and GIC/PMU sysregs that trap under NV=1 or
     * HACR_TRAP_PM directly in C without a USB proxy round-trip.
     */
    switch (reg) {
        case SYSREG_ISS(SYS_IMP_APL_AMX_CTL_EL2): /* AMX_CTL_EL2 */
            if (is_read) {
                if (rt < 31)
                    ctx->regs[rt] = mrs(SYS_IMP_APL_AMX_CTL_EL2);
            } else {
                msr(SYS_IMP_APL_AMX_CTL_EL2, rt < 31 ? ctx->regs[rt] : 0);
            }
            return true;
        case SYSREG_ISS(sys_reg(3, 1, 15, 8, 2)): /* PMCR1_GL1 */
            if (is_read) {
                if (rt < 31)
                    ctx->regs[rt] = mrs(S3_1_C15_C8_2);
            } else {
                msr(S3_1_C15_C8_2, rt < 31 ? ctx->regs[rt] : 0);
            }
            return true;
        case SYSREG_ISS(SYS_IMP_APL_S3_1_C15_C13_4): /* Apple physical timer ctl */
            if (is_read) {
                if (rt < 31)
                    ctx->regs[rt] = mrs(SYS_IMP_APL_S3_1_C15_C13_4);
            } else {
                msr(SYS_IMP_APL_S3_1_C15_C13_4, rt < 31 ? ctx->regs[rt] : 0);
            }
            return true;
        case SYSREG_ISS(sys_reg(3, 6, 15, 8, 5)): /* s3_6_c15_c8_5 */
            if (is_read) {
                if (rt < 31)
                    ctx->regs[rt] = mrs(S3_6_C15_C8_5);
            } else {
                msr(S3_6_C15_C8_5, rt < 31 ? ctx->regs[rt] : 0);
            }
            return true;
        case SYSREG_ISS(sys_reg(3, 4, 12, 11, 1)): /* ICH_VTR_EL2 */
            if (is_read && rt < 31)
                ctx->regs[rt] = mrs(S3_4_C12_C11_1);
            return true;
        case SYSREG_ISS(sys_reg(3, 4, 15, 12, 6)): /* s3_4_c15_c12_6 */
            if (is_read && rt < 31)
                ctx->regs[rt] = mrs(S3_4_C15_C12_6);
            return true;
        default:
            break;
    }

    if (sptm_handle_ctrr_msr(vcpu, reg, ctx->regs, rt, is_read))
        return true;

    if (sptm_handle_gxf_msr(vcpu, reg, ctx->regs, rt, is_read))
        return true;

    if (sptm_handle_nv_arch_msr(vcpu, reg, ctx->regs, rt, is_read))
        return true;

    return false;
}

static bool sptm_elr_is_genter(u64 elr)
{
    u64 pa = hv_translate(elr, false, false, NULL);
    if (!pa)
        return false;
    return (read32(pa) & SPTM_GENTER_MASK) == SPTM_GENTER_MATCH;
}

static bool sptm_elr_is_gexit(u64 elr)
{
    u64 pa = hv_translate(elr, false, false, NULL);
    if (!pa)
        return false;
    return read32(pa) == SPTM_GEXIT_INSN;
}

bool hv_sptm_handle_sync(struct exc_info *ctx, u64 *aspsr_gl2)
{
    if (!sptm_enabled)
        return false;

    u32 ec = FIELD_GET(ESR_EC, ctx->esr);
    bool handled = false;
    bool advance = true;

    switch (ec) {
        case ESR_EC_ERET:
            handled = sptm_handle_eret_trap(ctx, aspsr_gl2, false);
            advance = false;
            break;
        case ESR_EC_MSR:
            handled = sptm_handle_msr(ctx, FIELD_GET(ESR_ISS, ctx->esr));
            break;
        case ESR_EC_IMPDEF: {
            u64 iss = FIELD_GET(ESR_ISS, ctx->esr);
            if (iss == ESR_ISS_IMPDEF_MSR) {
                handled = sptm_handle_msr(ctx, ctx->afsr1);
            } else if ((iss & ~0x1fULL) == 0x20000) {
                /*
                 * Apple custom EL2/GL2 instruction (0x00201340 | Rt) executed
                 * by SPTM on TTBR0 ASID generation transition. Pass through
                 * directly in Host GL2 and preserve any output in Rt.
                 */
                u32 rt = iss & 0x1f;
                u64 out_val = rt < 31 ? ctx->regs[rt] : 0;
                __asm__ volatile("mov x0, %0\n"
                                 ".long 0x00201340\n"
                                 "mov %0, x0\n"
                                 : "+r"(out_val)
                                 :
                                 : "x0", "memory");
                if (rt < 31)
                    ctx->regs[rt] = out_val;
                sysop("dsb ishst");
                sysop("tlbi vmalls12e1is");
                sysop("ic iallu");
                sysop("dsb ish");
                sysop("isb");
                handled = true;
            } else if (iss == 0x22 || sptm_elr_is_gexit(ctx->elr)) {
                handled = sptm_handle_eret_trap(ctx, aspsr_gl2, true);
                advance = false;
            } else if (sptm_elr_is_genter(ctx->elr)) {
                handled = sptm_handle_genter(ctx, aspsr_gl2, false);
                advance = false;
            }
            break;
        }
        case ESR_EC_HVC:
        case ESR_EC_SMC: {
            struct hv_sptm_vcpu *vcpu = sptm_cur_vcpu();
            vcpu->stats.hvc_traps++;
            if (vcpu->domain == HV_SPTM_DOM_VEL1_GUEST || vcpu->domain == HV_SPTM_DOM_VGL1_CL4) {
                u64 ret_elr = ctx->elr;
                u64 ret_spsr = ctx->spsr;
                u64 ret_aspsr = *aspsr_gl2;
                u64 ret_esr = ctx->esr;
                u64 ret_far = ctx->far;
                sptm_switch_domain(vcpu, HV_SPTM_DOM_VGL2_SPTM);
                u64 vec = vcpu->vgl2.vbar_gl1 + 0x400;
                if (sptm_trace_domains) {
                    printf("HV-SPTM[cpu%d]: inject EC=0x%x ISS=0x%lx from cL4 ELR=0x%lx -> SPTM "
                           "0x%lx x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx\n",
                           smp_id(), ec, FIELD_GET(ESR_ISS, ret_esr), ret_elr, vec, ctx->regs[0],
                           ctx->regs[1], ctx->regs[2], ctx->regs[3]);
                }
                vcpu->vgl2.elr_gl1 = ret_elr;
                vcpu->vgl2.spsr_gl1 = ret_spsr;
                vcpu->vgl2.aspsr_gl1 = ret_aspsr;
                vcpu->vgl2.esr_gl1 = ret_esr;
                vcpu->vgl2.far_gl1 = ret_far;
                if (in_gl12()) {
                    msr(SYS_IMP_APL_ELR_GL12, ret_elr);
                    msr(SYS_IMP_APL_SPSR_GL12, ret_spsr);
                    msr(SYS_IMP_APL_ASPSR_GL12, ret_aspsr);
                    msr(SYS_IMP_APL_ESR_GL12, ret_esr);
                    msr(SYS_IMP_APL_FAR_GL12, ret_far);
                }
                ctx->elr = vec;
                ctx->spsr = SPTM_PSTATE_EL1H_MASKED;
                *aspsr_gl2 |= GXF_STATUS_GUARDED;
                handled = true;
                advance = false;
            }
            break;
        }
    }

    if (handled && advance)
        ctx->elr += 4;

    return handled;
}

/*
 * Called from _hv_genter_entry when hardware routes a lower-EL genter
 * (e.g., cL4 in GL1 calling SPTM) directly to GXF_ENTRY_EL2.
 */
void hv_sptm_exc_genter(struct exc_info *ctx, u64 *aspsr_gl2)
{
    hv_get_context(ctx);

    if (sptm_handle_genter(ctx, aspsr_gl2, false)) {
        hv_set_spsr(ctx->spsr);
        hv_set_elr(ctx->elr);
        msr(SP_EL0, ctx->sp[0]);
        msr(SP_EL1, ctx->sp[1]);
        return;
    }

    hv_exc_proxy(ctx, START_EXCEPTION_LOWER, EXC_SYNC, NULL);
}

void hv_sptm_seed_ctrr(u64 op1, u64 crm, u64 op2, u64 val)
{
    if (op1 == 15) {
        for (int i = 0; i < MAX_CPUS; i++) {
            struct hv_sptm_ctrr_shadow *c = &sptm_vcpus[i].ctrr;
            if (crm == 2) {
                if (op2 == 2)
                    c->lock_el1 = val;
                else if (op2 == 3)
                    c->a_lwr_el1 = val;
                else if (op2 == 4)
                    c->a_upr_el1 = val;
                else if (op2 == 5)
                    c->ctl_el1 = val;
            } else if (crm == 11) {
                if (op2 == 0)
                    c->a_lwr_el2 = val;
                else if (op2 == 1)
                    c->a_upr_el2 = val;
                else if (op2 == 2)
                    c->b_lwr_el12 = val;
                else if (op2 == 3)
                    c->b_upr_el12 = val;
                else if (op2 == 4)
                    c->ctl_el2 = val;
                else if (op2 == 5)
                    c->lock_el2 = val;
            }
        }
        return;
    }
    if ((op1 != 0 && op1 != 4 && op1 != 6) || crm >= 16 || op2 >= 8)
        return;
    u32 bank = (op1 == 0) ? 0 : (op1 == 4 ? 1 : 2);
    for (int i = 0; i < MAX_CPUS; i++)
        sptm_vcpus[i].ctrr.c11[bank][crm][op2] = val;
}

void hv_sptm_dump_stats(int cpu)
{
    if (cpu < 0 || cpu >= MAX_CPUS)
        return;
    const struct hv_sptm_vcpu *vcpu = &sptm_vcpus[cpu];
    printf("HV-SPTM[cpu%d]: dom=%d vhe=%d gxf=%d | eret=%lu genter=%lu hvc=%lu msr=%lu "
           "(ctrr=%lu gxf=%lu nv=%lu) switches=%lu\n",
           cpu, vcpu->domain, vcpu->guest_vhe, vcpu->guest_gxf_live, vcpu->stats.eret_traps,
           vcpu->stats.genter_traps, vcpu->stats.hvc_traps, vcpu->stats.msr_traps,
           vcpu->stats.ctrr_traps, vcpu->stats.gxf_sysreg_traps, vcpu->stats.nv_sysreg_traps,
           vcpu->stats.domain_switches);
}

/*
 * Detached S2R mode: pure-C Stage-2 hooks and warm-wake resume for running
 * macOS guests across deep Suspend-to-RAM without a USB host proxy.
 *
 * Hooks installed:
 *   1. AMCC CTRR shadow across all planes (/chosen/lock-regs/amcc)
 *   2. Per-CPU RVBAR shadow (/cpus/cpu*) keeping hardware RVBAR on Graviton
 *   3. PMGR CPUSTART/CPUSTOP: passes CPU_STOP and CPU_WAKE straight through to
 *      hardware so macOS can power down secondary cores for S2R, while
 *      relaunching secondaries via smp_relaunch_secondary() + hv_start_secondary().
 *   4. AON_PST_COMMIT: cleans/invalidates EL2 caches to DRAM right before WFI
 *      (and optionally captures a pre-WFI register snapshot when drop-on-wake
 *      is requested).
 */
#define SPTM_AMCC_MAX_PLANES 16
#define SPTM_AMCC_REGS       20 /* 0x50 / 4 */

static u64 sptm_amcc_base;
static u64 sptm_amcc_stride;
static u32 sptm_amcc_planes;
static u32 sptm_amcc_ctrr[SPTM_AMCC_MAX_PLANES][SPTM_AMCC_REGS];

static u64 sptm_cpu_impl_reg[MAX_CPUS];
static u32 sptm_cpu_reg[MAX_CPUS];
static bool sptm_cpu_valid[MAX_CPUS];
static u64 sptm_guest_rvbars[MAX_CPUS];
static u64 sptm_cpustart_base;
static u64 sptm_aon_commit_addr;
static u64 sptm_wdt0_base;
static u64 sptm_wdt2_reg;

/* Generic EL2 MMIO ring-buffer tracer + resume trace-stop timer state */
static struct hv_sptm_trace_evt *sptm_trace_buf;
static u64 sptm_trace_cap;
static volatile u64 sptm_trace_count;
static volatile u32 sptm_trace_phase;
static volatile bool sptm_trace_active;
static u64 sptm_trace_flags;
static u64 sptm_trace_stop_secs;
static u64 sptm_smc_mbox_send1;
static u64 sptm_smc_shmem_pa;
static volatile bool sptm_trace_stop_armed;

u64 hv_sptm_get_mailbox(void)
{
    return SPTM_WAKE_MAILBOX;
}

static inline void sptm_trace_push(u64 ipa, u64 val, bool write, int width, u32 kind, u32 pc_lo)
{
    if (!sptm_trace_buf || !sptm_trace_cap)
        return;
    u64 idx = __atomic_fetch_add(&sptm_trace_count, 1ULL, __ATOMIC_RELAXED);
    struct hv_sptm_trace_evt *e = &sptm_trace_buf[idx % sptm_trace_cap];
    e->cntpct = mrs(CNTPCT_EL0);
    e->ipa = ipa;
    e->val = val;
    e->flags = (write ? HV_SPTM_EVT_WRITE : 0U) |
               (((u32)width & 7U) << HV_SPTM_EVT_WIDTH_SHIFT) |
               (((u32)smp_id() & 0xffU) << HV_SPTM_EVT_CPU_SHIFT) |
               (((u32)sptm_trace_phase & 0xfffU) << HV_SPTM_EVT_PHASE_SHIFT) |
               ((kind & 0xfU) << HV_SPTM_EVT_KIND_SHIFT);
    e->pc_lo = pc_lo;
}

static inline void sptm_trace_record(u64 ipa, u64 val, bool write, int width, u32 kind, u32 pc_lo)
{
    if (!sptm_trace_active)
        return;
    sptm_trace_push(ipa, val, write, width, kind, pc_lo);
}

static void sptm_trace_flush_to_mbox(void)
{
    if (!sptm_trace_buf || !sptm_trace_cap)
        return;
    u64 cnt = __atomic_load_n(&sptm_trace_count, __ATOMIC_ACQUIRE);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_COUNT, cnt);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_PHASE, sptm_trace_phase);
    dc_civac_range((void *)SPTM_WAKE_MAILBOX, 0x100);
    u64 n = cnt < sptm_trace_cap ? cnt : sptm_trace_cap;
    if (n > 0)
        dc_civac_range(sptm_trace_buf, (size_t)(n * sizeof(struct hv_sptm_trace_evt)));
    sysop("dsb sy");
}

static bool sptm_trace_hook_impl(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width,
                                 bool log_reads)
{
    u32 pc_lo = ctx ? (u32)ctx->elr : 0;

    /* Capture SMC shared-memory header before doorbell write lets SMC overwrite it */
    if (write && sptm_trace_active && sptm_smc_mbox_send1 && ipa == sptm_smc_mbox_send1 &&
        sptm_smc_shmem_pa) {
        sptm_trace_record(sptm_smc_shmem_pa, read64(sptm_smc_shmem_pa), true, 3, 1, pc_lo);
        sptm_trace_record(sptm_smc_shmem_pa + 8ULL, read64(sptm_smc_shmem_pa + 8ULL), true, 3, 1,
                          pc_lo);
    }

    bool ok = hv_pa_rw(ctx, ipa, val, write, width);
    if (ok && sptm_trace_active && (write || log_reads))
        sptm_trace_record(ipa, *val, write, width, 0, pc_lo);
    return ok;
}

static bool sptm_trace_rw_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    return sptm_trace_hook_impl(ctx, ipa, val, write, width, true);
}

static bool sptm_trace_wo_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    return sptm_trace_hook_impl(ctx, ipa, val, write, width, false);
}

static void sptm_disarm_wdt(void)
{
    if (sptm_wdt0_base) {
        write32(sptm_wdt0_base + 0x0cULL, 0);
        write32(sptm_wdt0_base + 0x1cULL, 0);
        write32(sptm_wdt0_base + 0x2cULL, 0);
    }
    if (sptm_wdt2_reg) {
        write32(sptm_wdt2_reg, 0);
        write32((sptm_wdt2_reg & ~0xfffULL) + 0x2cULL, 0);
    }
    sysop("dsb sy");
}

static bool sptm_amcc_ctrr_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    (void)ctx;
    if (!sptm_amcc_stride || ipa < sptm_amcc_base + 0xaa0)
        return false;

    u64 rel = ipa - sptm_amcc_base;
    u32 pl = (u32)(rel / sptm_amcc_stride);
    u64 off = (rel % sptm_amcc_stride) - 0xaa0;
    if (pl >= sptm_amcc_planes || off >= 0x50 || (off & 3))
        return false;

    u32 idx = (u32)(off >> 2);
    if (write) {
        sptm_amcc_ctrr[pl][idx] = (u32)(*val);
        if (width == 3 && idx + 1 < SPTM_AMCC_REGS)
            sptm_amcc_ctrr[pl][idx + 1] = (u32)(*val >> 32);
    } else {
        u64 v = sptm_amcc_ctrr[pl][idx];
        if (width == 3 && idx + 1 < SPTM_AMCC_REGS)
            v |= ((u64)sptm_amcc_ctrr[pl][idx + 1]) << 32;
        *val = v;
    }
    return true;
}

static bool sptm_rvbar_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    (void)ctx;
    (void)width;
    u64 base = ipa & ~7ULL;
    for (int cid = 0; cid < MAX_CPUS; cid++) {
        if (!sptm_cpu_valid[cid] || sptm_cpu_impl_reg[cid] != base)
            continue;
        if (write)
            sptm_guest_rvbars[cid] = (*val) & ~0xfffULL;
        else
            *val = sptm_guest_rvbars[cid] | 1ULL;
        return true;
    }
    return false;
}

static bool sptm_cpustart_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    if (!write)
        return hv_pa_rw(ctx, ipa, val, false, width);

    u64 off = ipa - sptm_cpustart_base;
    u32 data = (u32)(*val);
    sptm_trace_record(ipa, data, true, width, 0, ctx ? (u32)ctx->elr : 0);

    if (off == 0x00) {
        /* CPU_STOP: pass through to hardware so secondary cores power down for S2R */
        write32(ipa, data);
        for (int cid = 0; cid < MAX_CPUS; cid++) {
            if (data & BIT(cid)) {
                hv_started_cpus[cid] = false;
                __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(cid), __ATOMIC_ACQUIRE);
                smp_mark_dead(cid);
            }
        }
        return true;
    }

    if (off == 0x04) {
        /* CPU_WAKE: pass through to hardware */
        write32(ipa, data);
        return true;
    }

    if (off >= 0x08) {
        u32 cluster = (u32)((off - 8) / 4);
        u64 zero_regs[4] = {0, 0, 0, 0};
        for (u32 core = 0; core < 32; core++) {
            if (!(data & BIT(core)))
                continue;
            u32 target_reg = (cluster << 8) | core;
            for (int cid = 0; cid < MAX_CPUS; cid++) {
                if (!sptm_cpu_valid[cid] || sptm_cpu_reg[cid] != target_reg)
                    continue;
                if (!hv_started_cpus[cid]) {
                    if (!smp_is_alive(cid))
                        smp_relaunch_secondary(cid);
                    if (smp_is_alive(cid))
                        hv_start_secondary(cid, (void *)sptm_guest_rvbars[cid], zero_regs);
                }
                break;
            }
        }
        return true;
    }

    return true;
}

static void sptm_capture_pre_wfi_snapshot(void)
{
    u64 *sys = (u64 *)(SPTM_WAKE_MAILBOX + 0x100ULL);
    memset(sys, 0, 0x100);
    sys[0] = mrs(SCTLR_EL12);
    sys[1] = mrs(CNTP_CTL_EL02);
    sys[2] = mrs(CNTV_CTL_EL02);
    sys[3] = mrs(HCR_EL2);
    sys[4] = mrs(HACR_EL2);
    sys[5] = mrs(ISR_EL1);
    sys[6] = mrs(DAIF);
    sys[7] = mrs(CNTPCT_EL0);
    sys[8] = mrs(s3_5_c15_c1_6);
    sys[9] = mrs(s3_5_c15_c6_2);
    sys[11] = mrs(SYS_IMP_APL_PMCR0);
    sys[12] = mrs(MDSCR_EL1);
    if (sptm_amcc_base && sptm_amcc_planes >= 4) {
        sys[13] = read64(sptm_amcc_base + 0 * sptm_amcc_stride + 0x28000ULL);
        sys[14] = read64(sptm_amcc_base + 1 * sptm_amcc_stride + 0x28000ULL);
        sys[15] = read64(sptm_amcc_base + 2 * sptm_amcc_stride + 0x28000ULL);
        sys[16] = read64(sptm_amcc_base + 3 * sptm_amcc_stride + 0x28000ULL);
    }
    sys[17] = mrs(CNTP_CTL_EL0);
    sys[18] = mrs(CNTV_CTL_EL0);
    sys[19] = mrs(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2);

    u64 count = read64(SPTM_WAKE_MAILBOX + 0xA000ULL);
    if (count > 2048)
        count = 2048;
    const u64 *addrs = (const u64 *)(SPTM_WAKE_MAILBOX + 0xA008ULL);
    u32 *vals = (u32 *)(SPTM_WAKE_MAILBOX + 0x0200ULL);
    for (u64 i = 0; i < count; i++)
        vals[i] = read32(addrs[i]);

    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_MAGIC, 0x53325244554D5021ULL); /* "S2RDUMP!" */
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_CNTPCT, mrs(CNTPCT_EL0));
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_COUNT, count);
    dc_civac_range((void *)SPTM_WAKE_MAILBOX, 0x0200ULL + count * 4ULL);
    sysop("dsb sy");
}

static bool sptm_aon_commit_hook(struct exc_info *ctx, u64 ipa, u64 *val, bool write, int width)
{
    if (!write)
        return hv_pa_rw(ctx, ipa, val, false, width);

    u32 v = (u32)(*val);
    if (v & 1U) {
        u64 wc = read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WAKE_COUNT);
        if (wc == 0ULL || sptm_trace_active)
            sptm_trace_push(SPTM_TRACE_IPA_COMMIT, v, true, width, 2, ctx ? (u32)ctx->elr : 0);
        if (wc == 0ULL && (read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DROP_ON_WAKE) > 0ULL ||
                           read64(SPTM_WAKE_MAILBOX + 0xA000ULL) != 0ULL)) {
            sptm_capture_pre_wfi_snapshot();
        }
        sptm_trace_flush_to_mbox();
        /* Flush all EL2 hypervisor state & page tables to DRAM before S2R power-cut */
        _reset_stack = _stack_bot;
        dcsw_op_all(DCSW_OP_DCCISW);
        sysop("dsb sy");
    } else {
        sptm_trace_record(ipa, v, true, width, 0, ctx ? (u32)ctx->elr : 0);
    }

    write32(ipa, v);
    sysop("dsb sy");
    return true;
}

static bool sptm_adt_get_u64_flex(int node, const char *prop, u64 *out)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, prop, &len);
    if (!p)
        return false;
    if (len == 8) {
        memcpy(out, p, 8);
        return true;
    }
    if (len == 4) {
        u32 v = 0;
        memcpy(&v, p, 4);
        *out = v;
        return true;
    }
    return false;
}

static void sptm_install_critical_hooks(void)
{
    if (sptm_amcc_base && sptm_amcc_stride && sptm_amcc_planes) {
        for (u32 pl = 0; pl < sptm_amcc_planes; pl++)
            hv_map_hook(sptm_amcc_base + pl * sptm_amcc_stride + 0xaa0, sptm_amcc_ctrr_hook, 0x50);
    }
    for (int cid = 0; cid < MAX_CPUS; cid++) {
        if (sptm_cpu_valid[cid])
            hv_map_hook(sptm_cpu_impl_reg[cid], sptm_rvbar_hook, 8);
    }
    if (sptm_cpustart_base)
        hv_map_hook(sptm_cpustart_base, sptm_cpustart_hook, 0x20);
    if (sptm_aon_commit_addr)
        hv_map_hook(sptm_aon_commit_addr, sptm_aon_commit_hook, 4);
}

int hv_sptm_trace_setup(u64 buf_pa, u64 cap, u64 trace_stop_secs, u64 flags, u64 smc_mbox_send1,
                        u64 smc_shmem_pa)
{
    sptm_trace_stop_secs = trace_stop_secs;
    sptm_trace_flags = flags;
    sptm_smc_mbox_send1 = smc_mbox_send1;
    sptm_smc_shmem_pa = smc_shmem_pa;
    sptm_trace_stop_armed = false;

    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_STOP_SECS, trace_stop_secs);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_FLAGS, flags);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_FREQ, mrs(CNTFRQ_EL0));
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_WAKE_T, 0ULL);

    if (buf_pa && cap) {
        u64 bytes = cap * sizeof(struct hv_sptm_trace_evt);
        sptm_trace_buf = (struct hv_sptm_trace_evt *)buf_pa;
        sptm_trace_cap = cap;
        sptm_trace_count = 0;
        sptm_trace_phase = 0;
        sptm_trace_active = false;
        memset(sptm_trace_buf, 0, bytes);
        hv_unmap(buf_pa, ALIGN_UP(bytes, SZ_16K));

        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_MAGIC, SPTM_TRACE_MAGIC_VAL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_BUF, buf_pa);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_CAP, cap);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_COUNT, 0ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_PHASE, 0ULL);
        printf("HV-SPTM: S2R ring buffer @ 0x%lx (%lu entries, %lu KiB, resume_stop=%lus, "
               "flags=0x%lx)\n",
               buf_pa, cap, bytes >> 10, trace_stop_secs, flags);
    } else {
        sptm_trace_buf = NULL;
        sptm_trace_cap = 0;
        sptm_trace_count = 0;
        sptm_trace_phase = 0;
        sptm_trace_active = false;
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_MAGIC, 0ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_BUF, 0ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_CAP, 0ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_COUNT, 0ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_PHASE, 0ULL);
    }

    dc_civac_range((void *)SPTM_WAKE_MAILBOX, 0x100);
    sysop("dsb sy");
    return 0;
}

int hv_sptm_trace_add_range(u64 ipa, u64 size, u64 flags)
{
    if (!size)
        return -1;

    hv_hook_t *hook = (flags & HV_SPTM_TRACE_WRITE_ONLY) ? sptm_trace_wo_hook : sptm_trace_rw_hook;
    int ret = hv_map_hook(ipa, hook, size);
    if (ret < 0)
        return ret;

    /* Never allow a user trace range to shadow critical detached S2R hooks */
    if (sptm_detached)
        sptm_install_critical_hooks();

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
    printf("HV-SPTM: S2R trace range 0x%lx..0x%lx (%s)\n", ipa, ipa + size,
           (flags & HV_SPTM_TRACE_WRITE_ONLY) ? "W" : "RW");
    return 0;
}

void hv_sptm_on_detached_timer(void)
{
    if (!sptm_trace_stop_armed || smp_id() != boot_cpu_idx)
        return;

    sptm_trace_stop_armed = false;
    sptm_trace_active = false;
    sptm_trace_push(SPTM_TRACE_IPA_TRACE_STOP, mrs(CNTPCT_EL0), true, 3, 2, 0);
    sptm_trace_flush_to_mbox();
}

u64 hv_sptm_setup_detached(u64 ctrr_a_lo, u64 ctrr_a_hi, u64 ctrr_c_lo, u64 ctrr_c_hi,
                           u64 default_rvbar, u64 flags)
{
    sptm_detached = true;
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DROP_ON_WAKE, flags & HV_SPTM_DETACHED_DROP_MASK);

    /* 0. Discover WDT control registers from ADT for emergency/drop-on-wake disarm */
    sptm_wdt0_base = 0;
    sptm_wdt2_reg = 0;
    int wdt_path[8];
    int wdt_node = adt_path_offset_trace(adt, "/arm-io/wdt", wdt_path);
    if (wdt_node >= 0) {
        u64 wdt_base = 0;
        if (adt_get_reg(adt, wdt_path, "reg", 0, &wdt_base, NULL) == 0 && wdt_base)
            sptm_wdt0_base = wdt_base;
        u32 wdt_ver = 0;
        if (ADT_GETPROP(adt, wdt_node, "wdt-version", &wdt_ver) >= 0 &&
            (wdt_ver == 2 || wdt_ver == 3)) {
            u64 wdt2 = 0;
            if (adt_get_reg(adt, wdt_path, "reg", 2, &wdt2, NULL) == 0 && wdt2)
                sptm_wdt2_reg = wdt2;
        }
    }

    /* 1. AMCC CTRR shadow across all planes */
    int amcc = adt_path_offset(adt, "/chosen/lock-regs/amcc");
    if (amcc >= 0) {
        u64 ap_base = 0, plane_count = 0, plane_stride = 0;
        if (sptm_adt_get_u64_flex(amcc, "aperture-phys-addr", &ap_base) &&
            sptm_adt_get_u64_flex(amcc, "plane-count", &plane_count) &&
            sptm_adt_get_u64_flex(amcc, "plane-stride", &plane_stride) && plane_count > 0 &&
            plane_count <= SPTM_AMCC_MAX_PLANES) {
            sptm_amcc_base = ap_base;
            sptm_amcc_stride = plane_stride;
            sptm_amcc_planes = (u32)plane_count;
            memset(sptm_amcc_ctrr, 0, sizeof(sptm_amcc_ctrr));
            for (u32 pl = 0; pl < sptm_amcc_planes; pl++) {
                sptm_amcc_ctrr[pl][0] = (u32)ctrr_a_lo;
                sptm_amcc_ctrr[pl][4] = (u32)ctrr_a_hi;
                sptm_amcc_ctrr[pl][8] = 1;
                sptm_amcc_ctrr[pl][12] = 1;
                sptm_amcc_ctrr[pl][16] = 1;

                sptm_amcc_ctrr[pl][1] = (u32)ctrr_a_lo;
                sptm_amcc_ctrr[pl][5] = (u32)ctrr_a_hi;
                sptm_amcc_ctrr[pl][9] = 1;
                sptm_amcc_ctrr[pl][13] = 1;
                sptm_amcc_ctrr[pl][17] = 1;

                sptm_amcc_ctrr[pl][2] = (u32)ctrr_c_lo;
                sptm_amcc_ctrr[pl][6] = (u32)ctrr_c_hi;

                hv_map_hook(ap_base + pl * plane_stride + 0xaa0, sptm_amcc_ctrr_hook, 0x50);
            }
            printf("HV-SPTM: detached AMCC CTRR hooks installed (%u planes @ 0x%lx)\n",
                   sptm_amcc_planes, sptm_amcc_base);
        }
    }

    /* 2. Per-CPU RVBAR hooks */
    memset(sptm_cpu_valid, 0, sizeof(sptm_cpu_valid));
    int cpus = adt_path_offset(adt, "/cpus");
    if (cpus >= 0) {
        int node = cpus;
        ADT_FOREACH_CHILD(adt, node)
        {
            u32 cid = 0, reg = 0;
            u64 impl_reg[2] = {0, 0};
            if (ADT_GETPROP(adt, node, "cpu-id", &cid) < 0 ||
                ADT_GETPROP(adt, node, "reg", &reg) < 0 ||
                ADT_GETPROP_ARRAY(adt, node, "cpu-impl-reg", impl_reg) < 0)
                continue;
            if (cid >= MAX_CPUS)
                continue;
            sptm_cpu_impl_reg[cid] = impl_reg[0];
            sptm_cpu_reg[cid] = reg;
            sptm_cpu_valid[cid] = true;
            sptm_guest_rvbars[cid] = default_rvbar & ~0xfffULL;
            if ((int)cid != boot_cpu_idx)
                hv_sptm_prepare_secondary((int)cid);
            hv_map_hook(impl_reg[0], sptm_rvbar_hook, 8);
        }
        printf("HV-SPTM: detached RVBAR hooks installed (default=0x%lx)\n",
               (u64)(default_rvbar & ~0xfffULL));
    }

    /* 3. PMGR CPUSTART/CPUSTOP hook + AON_PST_COMMIT flush/snapshot hook */
    int pmgr_path[8];
    int pmgr = adt_path_offset_trace(adt, "/arm-io/pmgr", pmgr_path);
    if (pmgr >= 0) {
        u64 pmgr_base = 0;
        if (adt_get_reg(adt, pmgr_path, "reg", 0, &pmgr_base, NULL) == 0) {
            u64 off = 0x34000;
            switch (chip_id) {
                case T8103:
                case T6000:
                case T6001:
                case T6002:
                    off = 0x54000;
                    break;
                case T6020:
                case T6021:
                case T6022:
                    off = 0x28000;
                    break;
                case T6031:
                case T6034:
                case T6040:
                case T6041:
                case T6050:
                    off = 0x88000;
                    break;
                default:
                    off = 0x34000;
                    break;
            }
            sptm_cpustart_base = pmgr_base + off;
            hv_map_hook(sptm_cpustart_base, sptm_cpustart_hook, 0x20);
            printf("HV-SPTM: detached CPUSTART/CPUSTOP hook installed @ 0x%lx\n",
                   sptm_cpustart_base);
        }

        u64 pmgr_aon_base = 0, pmgr_aon_size = 0;
        sptm_aon_commit_addr = 0;
        if (adt_get_reg(adt, pmgr_path, "reg", 1, &pmgr_aon_base, &pmgr_aon_size) == 0 &&
            pmgr_aon_base && pmgr_aon_size >= 0x58000ULL) {
            sptm_aon_commit_addr = pmgr_aon_base + 0x54000ULL;
            hv_map_hook(sptm_aon_commit_addr, sptm_aon_commit_hook, 4);
            printf("HV-SPTM: detached AON_PST_COMMIT hook installed @ 0x%lx\n",
                   sptm_aon_commit_addr);
        }
    }

    sptm_install_critical_hooks();

    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
    return SPTM_WAKE_MAILBOX;
}

void hv_sptm_prepare_detached_entry(void)
{
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MAGIC, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CURRENTEL, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CNTPCT, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_BOOTARGS, boot_args_addr);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WARM_WAKE, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_MAGIC, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_CNTPCT, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DUMP_COUNT, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MPIDR, 0ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WAKE_COUNT, 0ULL);
    dc_civac_range((void *)SPTM_WAKE_MAILBOX, 0x100);
    printf("HV-SPTM: entering detached S2R mode (mailbox @ 0x%lx, drop_on_wake=%lu)\n",
           SPTM_WAKE_MAILBOX, read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DROP_ON_WAKE));

    sptm_park_secondaries = false;
    sptm_trace_stop_armed = false;
    sptm_trace_phase = 0;
    sptm_trace_active = (sptm_trace_buf && sptm_trace_cap &&
                         !(sptm_trace_flags & HV_SPTM_TRACE_ON_WAKE_ONLY));
    _reset_stack = _stack_bot;
    dc_civac_range(&_reset_stack, sizeof(_reset_stack));
    dc_civac_range(&boot_cpu_mpidr, sizeof(boot_cpu_mpidr));
    dc_civac_range(&boot_cpu_idx, sizeof(boot_cpu_idx));
    dc_civac_range(&sptm_enabled, sizeof(sptm_enabled));
    dc_civac_range(&sptm_detached, sizeof(sptm_detached));
    dc_civac_range(&sptm_wdt0_base, sizeof(sptm_wdt0_base));
    dc_civac_range(&sptm_wdt2_reg, sizeof(sptm_wdt2_reg));
    dc_civac_range(&sptm_trace_buf, sizeof(sptm_trace_buf));
    dc_civac_range(&sptm_trace_cap, sizeof(sptm_trace_cap));
    dc_civac_range(&sptm_trace_flags, sizeof(sptm_trace_flags));
    dc_civac_range(&sptm_trace_stop_secs, sizeof(sptm_trace_stop_secs));
    dc_civac_range(&sptm_smc_mbox_send1, sizeof(sptm_smc_mbox_send1));
    dc_civac_range(&sptm_smc_shmem_pa, sizeof(sptm_smc_shmem_pa));
    sysop("dsb sy");

    /* Relinquish USB proxy and debug UART so the guest owns all USB/ATC hardware for S2R */
    for (int i = 0; i < IODEV_MAX; i++)
        iodev_set_usage(i, 0);
    usb_iodev_shutdown_unused();
    uart_disable();
    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    sysop("isb");
}

void hv_sptm_wake_hpms_s0(void)
{
    int spmi_node = adt_path_offset(adt, "/arm-io/nub-spmi-a0");
    if (spmi_node < 0)
        return;

    s32 gen = 0;
    (void)ADT_GETPROP(adt, spmi_node, "gen", &gen);
    bool is_ace3 = (gen >= 4);

    spmi_dev_t *spmi = spmi_init("/arm-io/nub-spmi-a0");
    if (!spmi)
        return;

    int child = spmi_node;
    ADT_FOREACH_CHILD(adt, child)
    {
        const char *name = adt_get_name(adt, child);
        if (!name || memcmp(name, "hpm", 3) != 0 || name[3] < '0' || name[3] > '3' ||
            name[4] != '\0')
            continue;

        u32 len = 0;
        const u8 *reg = adt_getprop(adt, child, "reg", &len);
        if (!reg || len < 1)
            continue;
        u8 usid = reg[0] & 0x0fU;
        bool dev_ace3 = is_ace3 || adt_is_compatible(adt, child, "usb-pd,ace3");
        u8 data_reg = dev_ace3 ? 0xa0U : 0x20U;

        /* Cold-reset USB-C HPM back to USB2 device mode before forcing S0 */
        tps6598x_spmi_reset(spmi, usid);

        spmi_send_wakeup(spmi, usid);
        mdelay(15);

        /* DATA1 (page 0x09) <- 0 (S0) */
        if (spmi_reg0_write(spmi, usid, 0x09) == 0) {
            for (int t = 0; t < 50; t++) {
                u8 st = 0;
                if (spmi_ext_read(spmi, usid, 0x00, &st, 1) == 0 && st == 0x09)
                    break;
                mdelay(1);
            }
            u8 zero = 0;
            spmi_ext_write(spmi, usid, data_reg, &zero, 1);
            if (dev_ace3)
                spmi_reg0_write(spmi, usid, 0x09);
        }

        /* CMD1 (page 0x08) <- "SSPS" */
        if (spmi_reg0_write(spmi, usid, 0x08) == 0) {
            for (int t = 0; t < 50; t++) {
                u8 st = 0;
                if (spmi_ext_read(spmi, usid, 0x00, &st, 1) == 0 && st == 0x08)
                    break;
                mdelay(1);
            }
            spmi_ext_write(spmi, usid, data_reg, (const u8 *)"SSPS", 4);
            if (dev_ace3)
                spmi_reg0_write(spmi, usid, 0x08);
        }
        mdelay(20);
    }

    spmi_shutdown(spmi);
}

void hv_sptm_warm_resume_primary(void)
{
    u64 drop_n = read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_DROP_ON_WAKE);
    u64 wc_next = read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WAKE_COUNT) + 1ULL;

    if (drop_n > 0ULL && wc_next >= drop_n) {
        sptm_disarm_wdt();
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MAGIC, 0x57414b455f485621ULL); /* "WAKE_HV!" */
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CURRENTEL, mrs(CurrentEL));
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CNTPCT, mrs(CNTPCT_EL0));
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WARM_WAKE, 1ULL);
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MPIDR, mrs(MPIDR_EL1));
        sysop("dsb sy");

        u64 saved_ba = read64(SPTM_WAKE_MAILBOX + SPTM_MBOX_BOOTARGS);
        _start(saved_ba);
    }

    msr(DAIF, 7ULL << 6);
    msr(TPIDR_EL2, boot_cpu_idx);
    init_cpu();

    /* Enable VHE (E2H=1) before re-enabling EL2 MMU via preserved mmu_pt_L0 */
    msr(HCR_EL2, HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO |
                     HCR_FMO);
    sysop("isb");

    mmu_resume_primary();
    msr(VBAR_EL1, (u64)_vectors_start);
    sysop("isb");

    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    msr(CNTP_CTL_EL02, 0);
    msr(CNTV_CTL_EL02, 0);
    if (cpu_features->fast_ipi) {
        reg_clr(SYS_IMP_APL_PMCR0, PMCR0_IACT | PMCR0_IMODE_MASK);
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }

    hv_reset_runtime_state();
    smp_reset_secondaries();
    hv_resume_primary_hw();
    sptm_park_secondaries = false;

    struct hv_sptm_vcpu *vcpu = &sptm_vcpus[boot_cpu_idx];
    /* Preserve vncr_page, avncr_page, vgl1 (cL4 state), and ctrr across S2R */
    memset(&vcpu->vgl2, 0, sizeof(vcpu->vgl2));
    memset(&vcpu->stats, 0, sizeof(vcpu->stats));
    vcpu->vhcr_el2 = 0;
    vcpu->hacr_el2_shadow = 0;
    vcpu->tpidr_gl2 = 0;
    vcpu->guest_gxf_live = false;
    vcpu->domain = HV_SPTM_DOM_VGL2_SPTM;
    vcpu->guest_vhe = true;

    sptm_apply_cpu_config(vcpu);
    hv_sptm_enter_prep();

    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WAKE_COUNT, wc_next);

    u64 entry = sptm_guest_rvbars[boot_cpu_idx];
    sptm_trace_phase = (u32)wc_next;
    if (wc_next == 1ULL)
        write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_TRACE_WAKE_T, mrs(CNTPCT_EL0));
    if (sptm_trace_buf && sptm_trace_cap && wc_next == 1ULL) {
        sptm_trace_active = true;
        sptm_trace_push(SPTM_TRACE_IPA_WAKE, entry, true, 3, 2, 0);
    }

    hv_apply_time_stealing_offset();

    if (sptm_trace_buf && sptm_trace_cap && sptm_trace_stop_secs > 0 && wc_next == 1ULL) {
        u64 freq = mrs(CNTFRQ_EL0);
        sptm_trace_stop_armed = true;
        msr(CNTP_CVAL_EL0, mrs(CNTPCT_EL0) + sptm_trace_stop_secs * freq);
        msr(CNTP_CTL_EL0, CNTx_CTL_ENABLE);
        sysop("isb");
    }

    hv_enter_guest(0, 0, 0, 0, (void *)entry);

    hv_sptm_detached_panic(NULL, 0xff, 0);
}

void hv_sptm_detached_panic(struct exc_info *ctx, u32 reason, u32 type)
{
    static volatile bool in_panic = false;
    if (in_panic)
        wdt_reboot();
    in_panic = true;

    msr(DAIF, 7ULL << 6);
    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    msr(CNTP_CTL_EL02, 0);
    msr(CNTV_CTL_EL02, 0);
    msr(SYS_IMP_APL_VM_TMR_FIQ_ENA_EL2, 0);
    sptm_trace_active = false;
    sptm_trace_stop_armed = false;
    sysop("isb");

    /* Park secondary CPUs before touching SPMI/SAPT/USB */
    sptm_park_secondaries = true;
    sysop("dsb sy");
    for (int t = 0; t < 200; t++) {
        u64 others = __atomic_load_n(&hv_cpus_in_guest, __ATOMIC_ACQUIRE) & ~BIT(smp_id());
        if (!others)
            break;
        for (int cid = 0; cid < MAX_CPUS; cid++) {
            if (others & BIT(cid))
                smp_send_ipi(cid);
        }
        udelay(500);
    }

    sptm_trace_flush_to_mbox();

    u64 *exc = (u64 *)(SPTM_WAKE_MAILBOX + 0x180ULL);
    exc[0] = 0x45584344554d5021ULL; /* "EXCDUMP!" */
    exc[1] = ((u64)reason << 32) | type;
    exc[2] = smp_id();
    exc[3] = mrs(CNTPCT_EL0);
    if (ctx) {
        exc[4] = ctx->elr;
        exc[5] = ctx->esr;
        exc[6] = ctx->far;
        exc[7] = ctx->spsr;
        exc[8] = ctx->afsr1;
        exc[9] = ctx->regs[0];
        exc[10] = ctx->regs[1];
        exc[11] = ctx->regs[2];
        exc[12] = ctx->regs[3];
    }

    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MAGIC, 0x57414b455f485621ULL); /* "WAKE_HV!" */
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CURRENTEL, mrs(CurrentEL));
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_CNTPCT, mrs(CNTPCT_EL0));
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_WARM_WAKE, 1ULL);
    write64(SPTM_WAKE_MAILBOX + SPTM_MBOX_MPIDR, mrs(MPIDR_EL1));
    sptm_disarm_wdt();

    /* Tear down GL2/HV while keeping EL2 MMU, SPRR, & heap live */
    if (in_gl12()) {
        sptm_teardown_gl2_cb();
        hv_leave_gl2();
    } else if (gxf_enabled()) {
        gl2_call(sptm_teardown_gl2_cb, 0, 0, 0, 0);
    } else {
        msr(VBAR_EL1, (u64)_vectors_start);
        msr(HCR_EL2,
            HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO | HCR_FMO);
        sysop("isb");
    }

    sptm_enabled = false;
    sptm_detached = false;
    sapt_disable();
    wdt_disable();
    sptm_disarm_wdt();

    /* Reset guest USB-DRD, wake HPMs to S0, and drop into USB proxy for debugging */
    usb_iodev_shutdown_unused();
    hv_sptm_wake_hpms_s0();
    usb_reset_init();
    usb_init();
    usb_iodev_init();

    uartproxy_run(NULL);
    while (1)
        wdt_reboot();
}
