/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Native EL2 ARM PSCI 1.0 / SMCCC 1.1 runtime handler for Graviton.
 *
 * Invoked by Linux via the 1:1 identity-mapped EFI Runtime Services PSCI
 * conduit (efi=novamap).
 */

#include "psci.h"
#include "adt.h"
#include "aic.h"
#include "chickens.h"
#include "cpu_regs.h"
#include "dapf.h"
#include "exception.h"
#include "memory.h"
#include "pcie.h"
#include "s2r.h"
#include "sapt.h"
#include "smp.h"
#include "string.h"
#include "utils.h"
#include "wdt.h"

#define PSCI_S2R_MAGIC 0x5053434953325221ULL /* "PSCIS2R!" */

struct psci_s2r_state {
    u64 magic;
    u64 entry_pa;
    u64 context_id;
};

static struct psci_s2r_state psci_s2r __attribute__((aligned(64)));

struct psci_cpu_state {
    volatile u64 online;
    volatile u64 parked;
    volatile u64 entry_pa;
    volatile u64 context_id;
} __attribute__((aligned(64)));

static struct psci_cpu_state psci_cpus[MAX_CPUS];

static bool psci_mpidr_inited = false;
static bool psci_cpu_valid[MAX_CPUS];
static u64 psci_cpu_mpidr[MAX_CPUS];

extern char _base[];
extern char _stack_top[];
extern char _stack_bot[];
extern void *_reset_stack;
extern u64 boot_cpu_mpidr;
extern int boot_cpu_idx;

void psci_init(void)
{
    if (!psci_mpidr_inited) {
        memset(psci_cpu_valid, 0, sizeof(psci_cpu_valid));
        memset((void *)psci_cpus, 0, sizeof(psci_cpus));
        memset(psci_cpu_mpidr, 0, sizeof(psci_cpu_mpidr));
    }

    u32 ncpus = smp_get_cpu_count();
    for (u32 cid = 0; cid < ncpus; cid++) {
        int node = smp_get_cpu_node((int)cid);
        u32 reg = 0;
        if (node < 0 || ADT_GETPROP(adt, node, "reg", &reg) < 0)
            continue;
        psci_cpu_valid[cid] = true;
        u64 live = smp_get_mpidr((int)cid) & 0xff00ffffffULL;
        if (live || smp_is_alive((int)cid))
            psci_cpu_mpidr[cid] = live;
        else if (!psci_mpidr_inited)
            psci_cpu_mpidr[cid] = reg & 0xff00ffffffULL;
    }

    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS) {
        psci_cpu_valid[boot_cpu_idx] = true;
        psci_cpus[boot_cpu_idx].online = 1;
        psci_cpu_mpidr[boot_cpu_idx] = boot_cpu_mpidr & 0xff00ffffffULL;
    }

    psci_mpidr_inited = true;
    dc_civac_range((void *)psci_cpus, sizeof(psci_cpus));
    dc_civac_range(psci_cpu_mpidr, sizeof(psci_cpu_mpidr));
    dc_civac_range(psci_cpu_valid, sizeof(psci_cpu_valid));
    dc_civac_range(&psci_mpidr_inited, sizeof(psci_mpidr_inited));
    sysop("dsb sy");
}

static int psci_mpidr_to_cpu(u64 target_mpidr)
{
    if (!psci_mpidr_inited)
        psci_init();

    u64 aff = target_mpidr & 0xff00ffffffULL;
    for (int i = 0; i < MAX_CPUS; i++) {
        if (!psci_cpu_valid[i])
            continue;
        if (psci_cpu_mpidr[i] == aff)
            return i;
        u64 live = smp_get_mpidr(i) & 0xff00ffffffULL;
        if (live && live == aff) {
            psci_cpu_mpidr[i] = live;
            return i;
        }
    }
    return -1;
}

s64 psci_features(u32 fid)
{
    switch (fid) {
        case SMCCC_VERSION:
        case PSCI_0_2_FN_PSCI_VERSION:
        case PSCI_0_2_FN_CPU_OFF:
        case PSCI_0_2_FN_CPU_ON:
        case PSCI_0_2_FN64_CPU_ON:
        case PSCI_0_2_FN_AFFINITY_INFO:
        case PSCI_0_2_FN64_AFFINITY_INFO:
        case PSCI_0_2_FN_MIGRATE_INFO_TYPE:
        case PSCI_0_2_FN_SYSTEM_OFF:
        case PSCI_0_2_FN_SYSTEM_RESET:
        case PSCI_1_0_FN_PSCI_FEATURES:
            return PSCI_RET_SUCCESS;
        case PSCI_1_0_FN_SYSTEM_SUSPEND:
        case PSCI_1_0_FN64_SYSTEM_SUSPEND:
            return s2r_supported() ? PSCI_RET_SUCCESS : PSCI_RET_NOT_SUPPORTED;
        default:
            return PSCI_RET_NOT_SUPPORTED;
    }
}

/* Native EL2 secondary entry point per ARM PSCI 1.0 Section 5.1.4 (MMU off, DAIF masked) */
static void __attribute__((noreturn)) psci_secondary_entry_el2(u64 entry_pa, u64 context_id)
{
    msr(DAIF, 7ULL << 6);
    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    msr(CNTHP_CTL_EL2, 0);
    if (cpu_features->fast_ipi) {
        reg_clr(SYS_IMP_APL_PMCR0, PMCR0_IACT | PMCR0_IMODE_MASK);
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }
    sysop("dsb sy");
    sysop("isb");

    ((void (*)(u64, u64, u64, u64))entry_pa)(context_id, 0, 0, 0);
    __builtin_unreachable();
}

static bool psci_cpu_is_online(int cid)
{
    if (cid == boot_cpu_idx)
        return true;
    dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
    sysop("dsb sy");
    return psci_cpus[cid].online != 0;
}

static void __attribute__((used, noinline, noreturn)) psci_park_secondary_el2(int cid)
{
    psci_cpus[cid].parked = 1;
    sysop("dsb sy");
    psci_cpus[cid].online = 0;
    sysop("dsb sy");
    sysop("sev");

    u64 entry;
    while (!(entry = psci_cpus[cid].entry_pa))
        sysop("wfe");

    sysop("dmb ld");
    u64 ctx = psci_cpus[cid].context_id;
    psci_cpus[cid].entry_pa = 0;
    psci_cpus[cid].parked = 0;
    sysop("dsb sy");

    psci_secondary_entry_el2(entry, ctx);
}

static int psci_current_cpu(void)
{
    /*
     * When invoked from native EL2 Linux via EFI, Linux owns TPIDR_EL2 for its
     * per-CPU offset, so identify the calling core from MPIDR_EL1 instead.
     */
    return psci_mpidr_to_cpu(mrs(MPIDR_EL1));
}

static s64 psci_cpu_on(u64 target_cpu, u64 entry_pa, u64 context_id)
{
    int cid = psci_mpidr_to_cpu(target_cpu);
    if (cid < 0)
        return PSCI_RET_INVALID_PARAMETERS;

    if (psci_cpu_is_online(cid))
        return PSCI_RET_ALREADY_ON;

    if (!s2r_supported() && psci_cpus[cid].parked) {
        psci_cpus[cid].online = 1;
        psci_cpus[cid].context_id = context_id;
        sysop("dmb sy");
        psci_cpus[cid].entry_pa = entry_pa;
        dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
        sysop("dsb sy");
        sysop("sev");

        for (u64 spins = 0; spins < 2000000ULL; spins++) {
            dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
            sysop("dsb sy");
            if (!psci_cpus[cid].parked)
                return PSCI_RET_SUCCESS;
            if ((spins & 0xfff) == 0)
                sysop("sev");
        }
        return PSCI_RET_INTERNAL_FAILURE;
    }

    if (s2r_supported()) {
        s2r_prep_cpu_on(cid);
        if (s2r_cpu_is_phys_off(cid))
            smp_mark_dead(cid);
    }

    if (!smp_start_cpu_id(cid))
        return PSCI_RET_INTERNAL_FAILURE;

    psci_cpus[cid].online = 1;
    dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
    sysop("dsb sy");
    smp_call4(cid, psci_secondary_entry_el2, entry_pa, context_id, 0, 0);
    return PSCI_RET_SUCCESS;
}

static s64 psci_cpu_off(void)
{
    int cid = psci_current_cpu();
    if (cid < 0 || cid == boot_cpu_idx)
        return PSCI_RET_DENIED;

    if (!s2r_supported()) {
        /*
         * Raw-boot / non-S2R path: avoid Apple-private S2R sysregs and PMGR
         * core power-gating. Disable timers/IRQs, switch off Linux's stack and
         * efi_mm onto our physical secondary stack with MMU/caches disabled,
         * then park in WFE until psci_cpu_on() supplies a new entry_pa.
         */
        msr(DAIF, 7ULL << 6);
        msr(CNTP_CTL_EL0, 0);
        msr(CNTV_CTL_EL0, 0);
        msr(CNTHP_CTL_EL2, 0);
        msr(CNTP_CTL_EL02, 0);
        msr(CNTV_CTL_EL02, 0);
        if (cpu_features->fast_ipi)
            msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);

        psci_cpus[cid].entry_pa = 0;
        psci_cpus[cid].context_id = 0;
        dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
        sysop("dsb sy");

        u64 sctlr = mrs(SCTLR_EL1) & ~(SCTLR_I | SCTLR_C | SCTLR_M);
        u64 sp_phys = (u64)secondary_stacks[cid] + SECONDARY_STACK_SIZE;
        register u64 r0 __asm__("x0") = (u64)cid;
        register u64 r1 __asm__("x1") = sp_phys;
        register u64 r2 __asm__("x2") = sctlr;
        __asm__ volatile("mov sp, %1\n"
                         "msr sctlr_el1, %2\n"
                         "isb\n"
                         "b psci_park_secondary_el2\n" ::"r"(r0),
                         "r"(r1), "r"(r2)
                         : "memory");
        __builtin_unreachable();
    }

    psci_cpus[cid].online = 0;
    dc_civac_range((void *)&psci_cpus[cid], sizeof(psci_cpus[cid]));
    sysop("dsb sy");
    smp_mark_dead(cid);

    s2r_arm_core_pwrgate(cid);
    smp_request_cpu_stop(cid);
    s2r_core_sleep_prep();

    u64 one = 1ULL;
    for (;;) {
        if (cpu_features->fast_ipi)
            msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
        __asm__ volatile("dsb sy\nisb\nwfi\n" ::: "memory");
        /*
         * If cpu_start wakes a core from WFI retention (without resetting
         * to RVBAR), s2r_prep_cpu_on() has cleared BIT(31) on the core's
         * power-gate register. Drop MMU/caches locally (without touching
         * shared L2 via set/way ops) and re-enter _vectors_start so
         * smp_start_cpu_id() succeeds identically to cold reset.
         */
        if (!s2r_core_pwrgate_armed(cid)) {
            u64 sctlr = mrs(SCTLR_EL1) & ~(SCTLR_I | SCTLR_C | SCTLR_M);
            u64 sp_phys = (u64)secondary_stacks[cid] + SECONDARY_STACK_SIZE;
            __asm__ volatile("mov sp, %0\n"
                             "msr sctlr_el1, %1\n"
                             "isb\n"
                             "b _vectors_start\n" ::"r"(sp_phys),
                             "r"(sctlr)
                             : "memory");
            __builtin_unreachable();
        }
        (void)aic_ack();
        if (cpu_features->fast_ipi)
            __asm__ volatile("msr s3_5_c15_c1_1, %0\n" ::"r"(one) : "memory");
    }
}

static s64 psci_affinity_info(u64 target_affinity)
{
    int cid = psci_mpidr_to_cpu(target_affinity);
    if (cid < 0)
        return PSCI_RET_INVALID_PARAMETERS;

    if (psci_cpu_is_online(cid))
        return PSCI_AFFINITY_ON;

    if (s2r_supported() && !s2r_cpu_is_phys_off(cid))
        return PSCI_AFFINITY_ON;

    return PSCI_AFFINITY_OFF;
}

static s64 psci_system_suspend(u64 entry_pa, u64 context_id)
{
    if (!s2r_supported())
        return PSCI_RET_NOT_SUPPORTED;

    if (psci_current_cpu() != boot_cpu_idx)
        return PSCI_RET_DENIED;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (i != boot_cpu_idx && psci_cpu_is_online(i))
            return PSCI_RET_DENIED;
    }

    s2r_prepare_system_suspend();

    psci_s2r.magic = PSCI_S2R_MAGIC;
    psci_s2r.entry_pa = entry_pa;
    psci_s2r.context_id = context_id;

    pcie_mark_uninitialized();

    _reset_stack = _stack_bot;
    /*
     * Clean+invalidate Graviton image (.init/.text/.rodata/.data/.bss, skipping
     * the 16 KiB unmapped stack guard at _stack_top) to PoC (DRAM) so warm wake
     * preserves our code, runtime tables, and resume state across SLC/L2 power cut.
     */
    dc_civac_range(_base, (size_t)(_stack_top - _base));
    dc_civac_range(_stack_top + 0x4000, (size_t)(_stack_bot - (_stack_top + 0x4000)));
    u64 pt_start = 0, pt_size = 0;
    if (mmu_get_pagetable_range(&pt_start, &pt_size))
        dc_civac_range((void *)pt_start, pt_size);
    sysop("dsb sy");

    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    sysop("isb");

    u64 sp_phys = (u64)_stack_bot;
    __asm__ volatile("msr daifset, #0xf\n"
                     "mov sp, %0\n"
                     "b s2r_enter\n" ::"r"(sp_phys)
                     : "memory");
    __builtin_unreachable();
}

static s64 psci_dispatch(u32 fid, u64 arg0, u64 arg1, u64 arg2)
{
    switch (fid) {
        case SMCCC_VERSION:
            return 0x00010001LL; /* SMCCC v1.1 */
        case SMCCC_ARCH_FEATURES:
            return (arg0 == SMCCC_VERSION) ? 0LL : PSCI_RET_NOT_SUPPORTED;
        case PSCI_0_2_FN_PSCI_VERSION:
            return 0x00010000LL; /* PSCI v1.0 */
        case PSCI_1_0_FN_PSCI_FEATURES:
            return psci_features((u32)arg0);
        case PSCI_0_2_FN_CPU_ON:
        case PSCI_0_2_FN64_CPU_ON:
            return psci_cpu_on(arg0, arg1, arg2);
        case PSCI_0_2_FN_CPU_OFF:
            return psci_cpu_off();
        case PSCI_0_2_FN_AFFINITY_INFO:
        case PSCI_0_2_FN64_AFFINITY_INFO:
            return psci_affinity_info(arg0);
        case PSCI_0_2_FN_MIGRATE_INFO_TYPE:
            return 2LL; /* TOS not present */
        case PSCI_0_2_FN_SYSTEM_OFF:
        case PSCI_0_2_FN_SYSTEM_RESET:
            wdt_reboot();
            while (1)
                sysop("wfi");
        case PSCI_1_0_FN_SYSTEM_SUSPEND:
        case PSCI_1_0_FN64_SYSTEM_SUSPEND:
            return psci_system_suspend(arg0, arg1);
        case PSCI_0_2_FN_CPU_SUSPEND:
        case PSCI_0_2_FN64_CPU_SUSPEND:
        default:
            return PSCI_RET_NOT_SUPPORTED;
    }
}

u64 psci_efi_call(u64 fid, u64 arg0, u64 arg1, u64 arg2)
{
    return (u64)psci_dispatch((u32)fid, arg0, arg1, arg2);
}

bool psci_is_s2r_armed(void)
{
    return psci_s2r.magic == PSCI_S2R_MAGIC;
}

void psci_warm_resume_primary(void)
{
    /* Disarm watchdogs and restore PMU awake boot stage */
    s2r_wake_early();

    /* Clear armed flag immediately so any subsequent crash will not loop */
    psci_s2r.magic = 0;
    dc_civac_range(&psci_s2r, sizeof(psci_s2r));
    sysop("dsb sy");

    msr(DAIF, 7ULL << 6);
    msr(TPIDR_EL2, boot_cpu_idx);

    /*
     * Enable VHE (E2H=1) before init_cpu() so probe_macho_unlocked()'s
     * VBAR_EL1 write aliases to VBAR_EL2 (otherwise any trapped sysreg probe
     * on raw-boot chips vectors to VBAR_EL2 == 0).
     */
    msr(HCR_EL2, HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO |
                     HCR_FMO);
    sysop("isb");

    init_cpu();

    mmu_resume_primary();

    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    msr(CNTP_CTL_EL02, 0);
    msr(CNTV_CTL_EL02, 0);
    if (cpu_features->fast_ipi) {
        reg_clr(SYS_IMP_APL_PMCR0, PMCR0_IACT | PMCR0_IMODE_MASK);
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }

    sapt_disable();
    aic_init();

    s2r_wake_restore();
    (void)pcie_init();
    dapf_init_all(false);

    memset((void *)psci_cpus, 0, sizeof(psci_cpus));
    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS)
        psci_cpus[boot_cpu_idx].online = 1;
    dc_civac_range((void *)psci_cpus, sizeof(psci_cpus));
    smp_reset_secondaries();

    /*
     * Return directly to Linux's cpu_resume at EL2 with MMU/caches off and
     * DAIF masked per ARM PSCI 1.0 Section 5.14.3.
     */
    u64 entry = psci_s2r.entry_pa;
    u64 ctx_id = psci_s2r.context_id;
    exception_shutdown();
    mmu_disable();
    msr(DAIF, 7ULL << 6);
    sysop("isb");
    ((void (*)(u64, u64, u64, u64))entry)(ctx_id, 0, 0, 0);
    __builtin_unreachable();
}
