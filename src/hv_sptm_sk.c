/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "hv_sptm_internal.h"
#include "cpu_regs.h"
#include "xnuboot.h"

#define SPTM_CL4_TCR   0x310800336511a511ULL
#define SPTM_CL4_MAIR  0x0c0d00f001a040ffULL
/* Clear EnIA/EnIB/EnDA/EnDB at cold entry; cL4 enables PAC after programming its keys. */
#define SPTM_CL4_SCTLR (0x12001d50fc14793dULL & ~0xc8002000ULL)

#define SPTM_XNU_TCR_27   0x310800736511a511ULL
#define SPTM_XNU_MAIR_27  0x0c0d00f001a040ffULL
#define SPTM_XNU_SCTLR_27 0x10001c103414593dULL

#define SPTM_CTRL_RETURN_TO_CALLER 1
#define SPTM_CTRL_PANIC            2

#define SPTM_PSTATE_EL1H_MASKED 0x3c5ULL

static inline void sptm_save_dregs(u64 dregs[8])
{
    __asm__ volatile(
        ".arch_extension fp\n"
        "stp d8,  d9,  [%0, #0]\n"
        "stp d10, d11, [%0, #16]\n"
        "stp d12, d13, [%0, #32]\n"
        "stp d14, d15, [%0, #48]\n"
        :
        : "r"(dregs)
        : "memory");
}

static inline void sptm_load_dregs(const u64 dregs[8])
{
    __asm__ volatile(
        ".arch_extension fp\n"
        "ldp d8,  d9,  [%0, #0]\n"
        "ldp d10, d11, [%0, #16]\n"
        "ldp d12, d13, [%0, #32]\n"
        "ldp d14, d15, [%0, #48]\n"
        :
        : "r"(dregs)
        : "memory");
}

static void sptm_save_el1_sysregs(struct sptm_el1_ctx *dst)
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
    dst->tpidr_el0 = mrs(TPIDR_EL0);
    dst->tpidrro_el0 = mrs(TPIDRRO_EL0);
    dst->tpidr_el1 = mrs(TPIDR_EL1);
    dst->cntkctl_el1 = mrs(SYS_CNTKCTL_EL12);
    dst->par_el1 = mrs(PAR_EL1);
    dst->mdscr_el1 = mrs(MDSCR_EL1);
}

static void sptm_load_el1_sysregs(const struct sptm_el1_ctx *src)
{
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
    msr(TPIDR_EL0, src->tpidr_el0);
    msr(TPIDRRO_EL0, src->tpidrro_el0);
    msr(TPIDR_EL1, src->tpidr_el1);
    msr(SYS_CNTKCTL_EL12, src->cntkctl_el1);
    msr(PAR_EL1, src->par_el1);
    msr(MDSCR_EL1, src->mdscr_el1);
    sysop("isb");
    msr(SCTLR_EL12, src->sctlr_el1);
    sysop("isb");
    sysop("dsb ishst");
    sysop("tlbi vmalle1");
    sysop("dsb ish");
    sysop("isb");
}

static void sptm_save_full_ctx(struct sptm_el1_ctx *dst, const struct exc_info *ctx)
{
    memcpy(dst->regs, ctx->regs, sizeof(dst->regs));
    sptm_save_dregs(dst->dregs);
    dst->sp_el0 = ctx->sp[0];
    dst->sp_el1 = ctx->sp[1];
    dst->elr_el2 = ctx->elr;
    dst->spsr_el2 = ctx->spsr;
    sptm_save_el1_sysregs(dst);
}

static void sptm_load_full_ctx(const struct sptm_el1_ctx *src, struct exc_info *ctx)
{
    memcpy(ctx->regs, src->regs, sizeof(src->regs));
    sptm_load_dregs(src->dregs);
    ctx->sp[0] = src->sp_el0;
    ctx->sp[1] = src->sp_el1;
    ctx->elr = src->elr_el2;
    ctx->spsr = src->spsr_el2;
    sptm_load_el1_sysregs(src);
}

void sptm_sk_init_cpu_boot(u32 cpu_id, bool secondary, u64 xnu_entry, u64 bootargs_va,
                           u64 bootstrap_va)
{
    if (cpu_id >= MAX_CPUS)
        return;

    struct sptm_rg_cpu *rg = &sptm.rg_cpus[cpu_id];
    memset(rg, 0, sizeof(*rg));

    /* Prepare the XNU cold-entry context this CPU will enter once cL4 finishes boot. */
    rg->xnu_ctx.regs[0] = secondary ? 1 : 0;
    rg->xnu_ctx.regs[1] = bootargs_va;
    rg->xnu_ctx.regs[2] = bootstrap_va;
    rg->xnu_ctx.regs[3] = 0;
    rg->xnu_ctx.elr_el2 = xnu_entry;
    rg->xnu_ctx.spsr_el2 = SPTM_PSTATE_EL1H_MASKED;
    if (secondary) {
        /* Capture live XNU EL1 state from CPU 0 (including VBAR_EL1), just like hv_start_secondary. */
        rg->xnu_ctx.ttbr0_el1 = sptm.empty_ttbr0_pa;
        rg->xnu_ctx.ttbr1_el1 = mrs(TTBR1_EL12);
        rg->xnu_ctx.tcr_el1 = mrs(TCR_EL12);
        rg->xnu_ctx.mair_el1 = mrs(MAIR_EL12);
        rg->xnu_ctx.amair_el1 = mrs(AMAIR_EL12);
        rg->xnu_ctx.contextidr_el1 = mrs(CONTEXTIDR_EL12);
        rg->xnu_ctx.cpacr_el1 = mrs(CPACR_EL12);
        rg->xnu_ctx.vbar_el1 = mrs(VBAR_EL12);
        rg->xnu_ctx.sctlr_el1 = mrs(SCTLR_EL12);
    } else {
        rg->xnu_ctx.ttbr0_el1 = sptm.empty_ttbr0_pa;
        rg->xnu_ctx.ttbr1_el1 = sptm.kernel_root;
        rg->xnu_ctx.tcr_el1 = SPTM_XNU_TCR_27;
        rg->xnu_ctx.mair_el1 = SPTM_XNU_MAIR_27;
        rg->xnu_ctx.amair_el1 = 0;
        rg->xnu_ctx.sctlr_el1 = SPTM_XNU_SCTLR_27;
        rg->xnu_ctx.vbar_el1 = 0;
        rg->xnu_ctx.cpacr_el1 = 0x300000; /* FPEN = 3 */
    }

    /* Prepare the cL4 cold-entry context. */
    rg->cl4_ctx.regs[0] = sptm.cl4_handoff_pa;
    rg->cl4_ctx.elr_el2 = sptm.cl4_entry;
    rg->cl4_ctx.spsr_el2 = SPTM_PSTATE_EL1H_MASKED;
    rg->cl4_ctx.ttbr0_el1 = sptm.cl4_ttbr0_pa;
    rg->cl4_ctx.ttbr1_el1 = sptm.cl4_ttbr1_pa;
    rg->cl4_ctx.tcr_el1 = SPTM_CL4_TCR;
    rg->cl4_ctx.mair_el1 = SPTM_CL4_MAIR;
    rg->cl4_ctx.amair_el1 = 0;
    rg->cl4_ctx.sctlr_el1 = SPTM_CL4_SCTLR;
    rg->cl4_ctx.vbar_el1 = 0;
    rg->cl4_ctx.cpacr_el1 = 0x300000;

    rg->domain = SPTM_DOMAIN_CL4;
    rg->cl4_bootstrapping = true;
    rg->cl4_primary_boot = !secondary;
}

void sptm_sk_prepare_start(void **entry, u64 regs[4], bool secondary)
{
    if (!sptm.cl4_enabled)
        return;

    *entry = (void *)sptm.cl4_entry;
    regs[0] = sptm.cl4_handoff_pa;
    regs[1] = 0;
    regs[2] = 0;
    regs[3] = 0;

    if (!secondary) {
        msr(TTBR0_EL12, sptm.cl4_ttbr0_pa);
        msr(TTBR1_EL12, sptm.cl4_ttbr1_pa);
        msr(TCR_EL12, SPTM_CL4_TCR);
        msr(MAIR_EL12, SPTM_CL4_MAIR);
        msr(AMAIR_EL12, 0);
        msr(CONTEXTIDR_EL12, 0);
        msr(VBAR_EL12, 0);
        sysop("isb");
        msr(SCTLR_EL12, SPTM_CL4_SCTLR);
        sysop("isb");
        sysop("dsb ishst");
        sysop("tlbi vmalle1");
        sysop("dsb ish");
        sysop("isb");
    }
}

bool sptm_sk_get_cold_el12(u64 *ttbr0, u64 *ttbr1, u64 *tcr, u64 *mair, u64 *amair,
                           u64 *contextidr, u64 *vbar, u64 *sctlr)
{
    if (!sptm.cl4_enabled)
        return false;

    *ttbr0 = sptm.cl4_ttbr0_pa;
    *ttbr1 = sptm.cl4_ttbr1_pa;
    *tcr = SPTM_CL4_TCR;
    *mair = SPTM_CL4_MAIR;
    *amair = 0;
    *contextidr = 0;
    *vbar = 0;
    *sctlr = SPTM_CL4_SCTLR;
    return true;
}

static bool sptm_sk_retype(struct exc_info *ctx)
{
    u64 pa = ctx->regs[0] & ~SPTM_PAGE_MASK;
    u8 new_type = ctx->regs[2];
    u64 sk_flags = ctx->regs[3];

    u8 *entry = sptm_frame_entry(pa);
    if (!entry) {
        ctx->regs[0] = SPTM_STATUS_SUCCESS;
        return true;
    }

    u8 old_type = entry[2];
    u8 old_state = entry[4];
    u8 sh = !cpu_features->apple_sysregs_unlocked ? 2 : 3;

    /* Handle tagged ownership import/export with SK tag-storage refcount (+0x08). */
    if (old_type == sptm.ft.xnu_default && sptm_is_sk_cpu_type(new_type)) {
        if (sk_flags & BIT(0)) {
            if (!(old_state & SPTM_FRAME_STATE_TAGGED)) {
                entry[4] |= SPTM_FRAME_STATE_TAGGED;
                u8 *tag_entry = sptm_tag_storage_entry(pa);
                if (tag_entry)
                    write32((u64)tag_entry + 8, read32((u64)tag_entry + 8) + 1);
            }
        }
    }

    /* Handle realtime SK shared flag (bit 1): make XNU PAPT alias NC. */
    if (sptm_is_sk_cpu_type(new_type) && (sk_flags & BIT(1))) {
        if (!(entry[4] & SPTM_FRAME_STATE_SK_REALTIME)) {
            entry[4] |= SPTM_FRAME_STATE_SK_REALTIME;
            sptm_set_papt_attr(pa, MAIR_IDX_NORMAL_NC, 0, true);
        }
    }

    /* Returning to XNU_DEFAULT releases SK tag-storage ref and clears SK state. */
    if (sptm_is_sk_cpu_type(old_type) && new_type == sptm.ft.xnu_default) {
        if (entry[4] & SPTM_FRAME_STATE_TAGGED) {
            entry[4] &= ~SPTM_FRAME_STATE_TAGGED;
            u8 *tag_entry = sptm_tag_storage_entry(pa);
            if (tag_entry) {
                u32 refs = read32((u64)tag_entry + 8);
                if (refs)
                    write32((u64)tag_entry + 8, refs - 1);
            }
        }
        if (entry[4] & SPTM_FRAME_STATE_SK_REALTIME) {
            entry[4] &= ~SPTM_FRAME_STATE_SK_REALTIME;
            u64 host_page = pa;
            mmu_restore_ram_pages_wb(&host_page, 1, true);
            sptm_set_papt_attr(pa, MAIR_IDX_NORMAL, sh, false);
            sptm_publish_stage1();
        }
    } else if ((old_state & SPTM_FRAME_STATE_SK_REALTIME) && sptm_is_sk_cpu_type(new_type) &&
               !(sk_flags & BIT(1)) && new_type == sptm.ft.sk_default) {
        entry[4] &= ~SPTM_FRAME_STATE_SK_REALTIME;
        u64 host_page = pa;
        mmu_restore_ram_pages_wb(&host_page, 1, true);
        sptm_set_papt_attr(pa, MAIR_IDX_NORMAL, sh, false);
        sptm_publish_stage1();
    }

    entry[2] = new_type;
    sysop("dsb ishst");
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

bool sptm_handle_sk_bootstrap(struct exc_info *ctx, u32 endpoint)
{
    switch (endpoint) {
        case 0: { /* REGISTER_DISPATCH_TABLE */
            u64 table_id = ctx->regs[0];
            u64 entry_va = ctx->regs[1];
            u64 caller_mask = ctx->regs[2];
            if (table_id >= SPTM_SK_MAX_TABLES) {
                printf("HV: SK REGISTER_DISPATCH_TABLE invalid id %lu\n", table_id);
                return false;
            }
            sptm.sk_tables[table_id].entry_va = entry_va;
            sptm.sk_tables[table_id].caller_mask = caller_mask;
            sptm.sk_tables[table_id].valid = true;
            printf("HV: SK registered table %lu -> 0x%lx (mask=0x%lx)\n", table_id, entry_va,
                   caller_mask);
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            return true;
        }
        case 1: /* RETYPE */
            return sptm_sk_retype(ctx);
        case 2: { /* PHYS_TO_TYPE */
            u8 *entry = sptm_frame_entry(ctx->regs[0] & ~SPTM_PAGE_MASK);
            ctx->regs[0] = entry ? entry[2] : sptm.ft.untyped;
            return true;
        }
        case 3: { /* IS_DEFAULT_TAGGABLE */
            u8 *entry = sptm_frame_entry(ctx->regs[0] & ~SPTM_PAGE_MASK);
            ctx->regs[0] =
                (entry && entry[2] == sptm.ft.sk_default && (entry[4] & SPTM_FRAME_STATE_TAGGED))
                    ? 1
                    : 0;
            return true;
        }
        default:
            return false;
    }
}

static bool sptm_complete_cl4_bootstrap(struct exc_info *ctx, struct sptm_rg_cpu *rg)
{
    u64 final_cursor = ctx->regs[0];

    /* Save cL4's post-bootstrap execution context for later RingGate calls. */
    sptm_save_full_ctx(&rg->cl4_ctx, ctx);

    if (rg->cl4_primary_boot) {
        u64 aligned_cursor = ALIGN_UP(final_cursor, SPTM_PAGE_SIZE);
        u64 carveout_size = final_cursor > sptm.cl4_alloc_start
                                ? final_cursor - sptm.cl4_alloc_start
                                : 0;

        printf("HV: cL4 primary cold boot complete! cursor=0x%lx (carveout=0x%lx bytes)\n",
               final_cursor, carveout_size);

        /* Update XNU bootstrap handoff with SK completion results. */
        write64(sptm.bootstrap_pa + 0x018, aligned_cursor);
        write8(sptm.bootstrap_pa + 0x180, 1); /* sk_bootstrapped */
        write64(sptm.bootstrap_pa + 0x188, carveout_size);

        struct boot_args *bootargs = (void *)sptm.bootargs_pa;
        if (aligned_cursor > bootargs->top_of_kernel_data)
            bootargs->top_of_kernel_data = aligned_cursor;

        /* Return unused tail of the SK bootstrap allocation window to XNU_DEFAULT. */
        for (u64 pa = aligned_cursor; pa < sptm.cl4_alloc_end; pa += SPTM_PAGE_SIZE) {
            u8 *entry = sptm_frame_entry(pa);
            if (entry && entry[2] == sptm.ft.sk_default) {
                entry[2] = sptm.ft.xnu_default;
                entry[4] = 0;
            }
        }
        sysop("dsb sy");
    } else {
        printf("HV: cL4 secondary cold boot complete on CPU %lu\n", ctx->cpu_id);
    }

    rg->cl4_bootstrapping = false;
    rg->cl4_primary_boot = false;
    rg->domain = SPTM_DOMAIN_XNU;

    /* Transfer control to XNU's entrypoint on this CPU. */
    sptm_load_full_ctx(&rg->xnu_ctx, ctx);
    return true;
}

bool sptm_handle_control(struct exc_info *ctx, u8 cmd)
{
    struct sptm_rg_cpu *rg = &sptm.rg_cpus[ctx->cpu_id];

    switch (cmd) {
        case SPTM_CTRL_RETURN_TO_CALLER:
            if (rg->cl4_bootstrapping)
                return sptm_complete_cl4_bootstrap(ctx, rg);
            printf("HV: cL4 RETURN_TO_CALLER outside bootstrap (CPU %lu)\n", ctx->cpu_id);
            return false;
        case SPTM_CTRL_PANIC:
            printf("HV: SPTM PANIC (domain=%u) on CPU %lu! x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx "
                   "elr=0x%lx\n",
                   rg->domain, ctx->cpu_id, ctx->regs[0], ctx->regs[1], ctx->regs[2], ctx->regs[3],
                   ctx->elr);
            hv_exc_proxy(ctx, START_HV, HV_XNU_PANIC, NULL);
            return true;
        default:
            printf("HV: unknown SPTM control command %u (x16=0x%lx elr=0x%lx)\n", cmd, ctx->regs[16],
                   ctx->elr);
            return false;
    }
}
