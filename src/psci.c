/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Unified ARM PSCI 1.0 / SMCCC 1.1 runtime handler for Graviton.
 *
 * Serves both conduits through a single dispatcher (psci_dispatch):
 *   - HVC conduit (psci_handle_hvc): EL1 guest under Graviton HV (debug mode).
 *   - EFI conduit (psci_efi_call): native EL2 Linux calling via 1:1 EFI Runtime
 *     Services table (efi=novamap, production mode).
 */

#include "psci.h"
#include "adt.h"
#include "aic.h"
#include "chickens.h"
#include "clk.h"
#include "cpu_regs.h"
#include "dapf.h"
#include "exception.h"
#include "gapf.h"
#include "hv.h"
#include "iodev.h"
#include "mcc.h"
#include "memory.h"
#include "pcie.h"
#include "s2r.h"
#include "sapt.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "utils.h"
#include "wdt.h"

#define PSCI_S2R_MAGIC 0x5053434953325221ULL /* "PSCIS2R!" */

struct psci_s2r_state {
    u64 magic;
    u64 entry_pa;
    u64 context_id;
    u64 suspend_count;
    u32 from_efi;
    u32 reinit_usb;
    u32 do_smc;
    u32 last_aon_wake[9];
};

static struct psci_s2r_state psci_s2r __attribute__((aligned(64)));
u32 psci_fallback_wake_secs = 0;

static bool psci_mpidr_inited = false;
static bool psci_cpu_valid[MAX_CPUS];
static bool psci_online_cpus[MAX_CPUS];
static u64 psci_cpu_mpidr[MAX_CPUS];

extern void hv_enter_guest(u64 x0, u64 x1, u64 x2, u64 x3, void *entry);
extern char _vectors_start[0];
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
        memset(psci_online_cpus, 0, sizeof(psci_online_cpus));
        memset(psci_cpu_mpidr, 0, sizeof(psci_cpu_mpidr));
    }

    int cpus = adt_path_offset(adt, "/cpus");
    if (cpus >= 0) {
        int node = cpus;
        ADT_FOREACH_CHILD(adt, node)
        {
            u32 cid = 0, reg = 0;
            if (ADT_GETPROP(adt, node, "cpu-id", &cid) < 0 ||
                ADT_GETPROP(adt, node, "reg", &reg) < 0)
                continue;
            if (cid >= MAX_CPUS)
                continue;
            psci_cpu_valid[cid] = true;
            u64 live = smp_get_mpidr(cid) & 0xff00ffffffULL;
            if (live || smp_is_alive(cid)) {
                psci_cpu_mpidr[cid] = live;
            } else if (!psci_mpidr_inited) {
                u64 mpidr = reg & 0xff00ffffffULL;
                if ((chip_id == T8140 || chip_id == T8142) && ((reg >> 8) & 0xffU) >= 1U)
                    mpidr |= BIT(16);
                psci_cpu_mpidr[cid] = mpidr;
            }
        }
    }

    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS) {
        psci_cpu_valid[boot_cpu_idx] = true;
        psci_online_cpus[boot_cpu_idx] = true;
        psci_cpu_mpidr[boot_cpu_idx] = boot_cpu_mpidr & 0xff00ffffffULL;
    }

    psci_mpidr_inited = true;
    s2r_save_cold();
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

static bool psci_cpu_is_online(int cid, bool from_efi)
{
    if (cid == boot_cpu_idx)
        return true;
    return from_efi ? psci_online_cpus[cid] : hv_started_cpus[cid];
}

static s64 psci_cpu_on(u64 target_cpu, u64 entry_pa, u64 context_id, bool from_efi)
{
    int cid = psci_mpidr_to_cpu(target_cpu);
    if (cid < 0)
        return PSCI_RET_INVALID_PARAMETERS;

    if (psci_cpu_is_online(cid, from_efi))
        return PSCI_RET_ALREADY_ON;

    if (s2r_supported()) {
        s2r_prep_cpu_on(cid);
        if (s2r_cpu_is_phys_off(cid))
            smp_mark_dead(cid);
    }

    if (!smp_relaunch_secondary(cid))
        return PSCI_RET_INTERNAL_FAILURE;

    psci_online_cpus[cid] = true;
    if (from_efi) {
        smp_call4(cid, psci_secondary_entry_el2, entry_pa, context_id, 0, 0);
    } else {
        u64 regs[4] = {context_id, 0, 0, 0};
        hv_start_secondary_raw(cid, (void *)entry_pa, regs);
    }
    return PSCI_RET_SUCCESS;
}

static s64 psci_cpu_off(bool from_efi)
{
    int cid = smp_id();
    if (cid == boot_cpu_idx)
        return PSCI_RET_DENIED;

    psci_online_cpus[cid] = false;
    if (!from_efi) {
        hv_started_cpus[cid] = false;
        __atomic_and_fetch(&hv_cpus_in_guest, ~BIT(cid), __ATOMIC_ACQUIRE);
    }
    smp_mark_dead(cid);

    if (s2r_supported())
        s2r_arm_core_pwrgate(cid);

    smp_request_cpu_stop(cid);
    if (!from_efi)
        hv_unlock_bhl();

    s2r_core_sleep();
}

static s64 psci_affinity_info(u64 target_affinity, bool from_efi)
{
    int cid = psci_mpidr_to_cpu(target_affinity);
    if (cid < 0)
        return PSCI_RET_INVALID_PARAMETERS;

    if (psci_cpu_is_online(cid, from_efi))
        return PSCI_AFFINITY_ON;

    if (s2r_supported() && !s2r_cpu_is_phys_off(cid))
        return PSCI_AFFINITY_ON;

    return PSCI_AFFINITY_OFF;
}

static s64 psci_system_suspend(u64 entry_pa, u64 context_id, bool from_efi)
{
    if (!s2r_supported())
        return PSCI_RET_NOT_SUPPORTED;

    if (smp_id() != boot_cpu_idx)
        return PSCI_RET_DENIED;

    for (int i = 0; i < MAX_CPUS; i++) {
        if (i != boot_cpu_idx && psci_cpu_is_online(i, from_efi))
            return PSCI_RET_DENIED;
    }

    s2r_prepare_system_suspend(psci_fallback_wake_secs);

    psci_s2r.magic = PSCI_S2R_MAGIC;
    psci_s2r.entry_pa = entry_pa;
    psci_s2r.context_id = context_id;
    psci_s2r.suspend_count++;
    psci_s2r.from_efi = from_efi ? 1U : 0U;
    psci_s2r.reinit_usb =
        (!from_efi && (iodev_get_usage(IODEV_USB0) != 0 || iodev_get_usage(IODEV_USB0 + 1) != 0))
            ? 1U
            : 0U;
    psci_s2r.do_smc = 1U;

    pcie_mark_uninitialized();

    _reset_stack = _stack_bot;
    /*
     * Clean+invalidate Graviton image (.init/.text/.rodata/.data/.bss, skipping
     * the 16 KiB unmapped stack guard at _stack_top) to PoC (DRAM) so warm wake
     * preserves our code, runtime tables, and resume state across SLC/L2 power cut.
     */
    dc_civac_range(_base, (size_t)(_stack_top - _base));
    dc_civac_range(_stack_top + 0x4000, (size_t)(_stack_bot - (_stack_top + 0x4000)));
    dc_civac_range(&psci_s2r, sizeof(psci_s2r));
    dc_civac_range(&_reset_stack, sizeof(_reset_stack));
    dc_civac_range(&boot_cpu_mpidr, sizeof(boot_cpu_mpidr));
    dc_civac_range(&boot_cpu_idx, sizeof(boot_cpu_idx));
    sysop("dsb sy");

    if (!from_efi)
        uart_disable();
    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    sysop("isb");

    if (!from_efi)
        hv_unlock_bhl();

    s2r_enter(true, psci_s2r.do_smc != 0U, 0U);
}

static bool psci_dispatch(u32 fid, u64 arg0, u64 arg1, u64 arg2, bool from_efi, s64 *ret)
{
    switch (fid) {
        case SMCCC_VERSION:
            *ret = 0x00010001LL; /* SMCCC v1.1 */
            return true;
        case SMCCC_ARCH_FEATURES:
            *ret = (arg0 == SMCCC_VERSION) ? 0LL : PSCI_RET_NOT_SUPPORTED;
            return true;
        case PSCI_0_2_FN_PSCI_VERSION:
            *ret = 0x00010000LL; /* PSCI v1.0 */
            return true;
        case PSCI_1_0_FN_PSCI_FEATURES:
            *ret = psci_features((u32)arg0);
            return true;
        case PSCI_0_2_FN_CPU_ON:
        case PSCI_0_2_FN64_CPU_ON:
            *ret = psci_cpu_on(arg0, arg1, arg2, from_efi);
            return true;
        case PSCI_0_2_FN_CPU_OFF:
            *ret = psci_cpu_off(from_efi);
            return true;
        case PSCI_0_2_FN_AFFINITY_INFO:
        case PSCI_0_2_FN64_AFFINITY_INFO:
            *ret = psci_affinity_info(arg0, from_efi);
            return true;
        case PSCI_0_2_FN_MIGRATE_INFO_TYPE:
            *ret = 2LL; /* TOS not present */
            return true;
        case PSCI_0_2_FN_SYSTEM_OFF:
        case PSCI_0_2_FN_SYSTEM_RESET:
            if (!from_efi) {
                hv_unlock_bhl();
                flush_and_reboot();
            }
            wdt_reboot();
            while (1)
                sysop("wfi");
        case PSCI_1_0_FN_SYSTEM_SUSPEND:
        case PSCI_1_0_FN64_SYSTEM_SUSPEND:
            *ret = psci_system_suspend(arg0, arg1, from_efi);
            return true;
        case PSCI_0_2_FN_CPU_SUSPEND:
        case PSCI_0_2_FN64_CPU_SUSPEND:
            *ret = PSCI_RET_NOT_SUPPORTED;
            return true;
        default:
            if (fid & BIT(31)) {
                *ret = PSCI_RET_NOT_SUPPORTED;
                return true;
            }
            return false;
    }
}

bool psci_handle_hvc(struct exc_info *ctx)
{
    s64 ret = PSCI_RET_NOT_SUPPORTED;
    if (!psci_dispatch((u32)ctx->regs[0], ctx->regs[1], ctx->regs[2], ctx->regs[3], false, &ret))
        return false;
    ctx->regs[0] = (u64)ret;
    return true;
}

u64 psci_efi_call(u64 fid, u64 arg0, u64 arg1, u64 arg2)
{
    s64 ret = PSCI_RET_NOT_SUPPORTED;
    (void)psci_dispatch((u32)fid, arg0, arg1, arg2, true, &ret);
    return (u64)ret;
}

bool psci_is_s2r_armed(void)
{
    return psci_s2r.magic == PSCI_S2R_MAGIC;
}

bool psci_has_resumed(void)
{
    return psci_s2r.suspend_count > 0;
}

void psci_warm_resume_primary(void)
{
    /* Disarm WDT0/WD2, snapshot AON_WAKE, and restore PMU awake boot stage */
    s2r_wake_early(psci_s2r.last_aon_wake, ARRAY_SIZE(psci_s2r.last_aon_wake));

    /* Clear armed flag immediately so any subsequent crash will not loop */
    psci_s2r.magic = 0;
    dc_civac_range(&psci_s2r, sizeof(psci_s2r));
    sysop("dsb sy");

    msr(DAIF, 7ULL << 6);
    msr(TPIDR_EL2, boot_cpu_idx);
    init_cpu();

    /* Enable VHE (E2H=1) before re-enabling EL2 MMU via preserved mmu_pt_L0 */
    msr(HCR_EL2, HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO |
                     HCR_FMO);
    sysop("isb");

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

    s2r_wake_restore(psci_s2r.do_smc != 0U);
    (void)pcie_init();
    dapf_init_non_aon();
    mcc_enable_cache();
    clk_init();
    gapf_disable_all();

    memset(psci_online_cpus, 0, sizeof(psci_online_cpus));
    if (boot_cpu_idx >= 0 && boot_cpu_idx < MAX_CPUS)
        psci_online_cpus[boot_cpu_idx] = true;
    smp_reset_secondaries();

    if (psci_s2r.from_efi) {
        /*
         * Production EFI conduit: return directly to Linux's cpu_resume at EL2
         * with MMU/caches off and DAIF masked per ARM PSCI 1.0 Section 5.14.3.
         */
        u64 entry = psci_s2r.entry_pa;
        u64 ctx_id = psci_s2r.context_id;
        exception_shutdown();
        mmu_shutdown();
        msr(DAIF, 7ULL << 6);
        sysop("isb");
        ((void (*)(u64, u64, u64, u64))entry)(ctx_id, 0, 0, 0);
        __builtin_unreachable();
    }

    /* Debug HVC/HV conduit: restore HV state & re-enter guest at EL1 */
    hv_reset_runtime_state();
    hv_resume_primary_hw();

    if (psci_s2r.reinit_usb) {
        usb_reset_init();
        usb_iodev_init_port(0);
        usb_iodev_vuart_setup(IODEV_USB0);
        iodev_handle_events(IODEV_USB0);
    }

    hv_restore_primary_vectors();

    /* Reset EL1 architectural state per ARM PSCI 1.0 Section 5.14.3 */
    msr(SCTLR_EL12, 0x30d00800ULL);
    msr(VBAR_EL12, 0);
    msr(TTBR0_EL12, 0);
    msr(TTBR1_EL12, 0);
    msr(TCR_EL12, 0);
    msr(CPACR_EL12, 0);
    sysop("isb");

    if (psci_s2r.reinit_usb)
        hv_arm_tick(false);

    hv_apply_time_stealing_offset();
    hv_enter_guest(psci_s2r.context_id, 0, 0, 0, (void *)psci_s2r.entry_pa);

    /* Guest exited HV cleanly after warm resume: restore EL2 proxy state */
    msr(DAIF, 7ULL << 6);
    msr(CNTP_CTL_EL0, 0);
    msr(CNTV_CTL_EL0, 0);
    msr(VBAR_EL1, (u64)_vectors_start);
    msr(HCR_EL2, HCR_API | HCR_APK | HCR_TEA | HCR_E2H | HCR_RW | HCR_TGE | HCR_AMO | HCR_IMO |
                     HCR_FMO);
    sysop("isb");

    for (int i = 0; i < IODEV_MAX; i++)
        iodev_set_usage(i, 0);
    usb_iodev_shutdown_unused();
    s2r_wake_hpm_s0();
    usb_reset_init();
    usb_init();
    usb_iodev_init();
    uartproxy_run(NULL);
    while (1)
        wdt_reboot();
}
