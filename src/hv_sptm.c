/* SPDX-License-Identifier: GPL-2.0-only */

#include "hv.h"

#include "hv_sptm_internal.h"

#define SPTM_GENTER_XNU_PANIC_BEGIN 4
#define SPTM_PANIC_CPU_NONE         0xffff
#define SPTM_PANIC_DOMAIN_XNU       1
#define SPTM_PANIC_FLAG_OFFSET      0
#define SPTM_PANIC_CPU_OFFSET       8
#define SPTM_PANIC_DOMAIN_OFFSET    12

static bool sptm_handle_xnu_panic_begin(struct exc_info *ctx)
{
    if (ctx->cpu_id >= sptm.max_cpus)
        return false;

    struct sptm_cpu *cpu = sptm_find_cpu(sptm.hv_phys_ids[ctx->cpu_id]);
    if (!cpu)
        return false;

    u16 *owner = (u16 *)(sptm.panic_state_pa + SPTM_PANIC_CPU_OFFSET);
    u16 expected = SPTM_PANIC_CPU_NONE;
    bool first = __atomic_compare_exchange_n(owner, &expected, cpu->logical_id, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    if (first) {
        __atomic_store_n((u8 *)(sptm.panic_state_pa + SPTM_PANIC_DOMAIN_OFFSET),
                         SPTM_PANIC_DOMAIN_XNU, __ATOMIC_RELEASE);
        printf("HV: SPTM XNU panic owner CPU %u (HV CPU %lu)\n", cpu->logical_id, ctx->cpu_id);
    }

    /* Publish the irreversible panic latch after its owner metadata. */
    __atomic_store_n((u8 *)(sptm.panic_state_pa + SPTM_PANIC_FLAG_OFFSET), true, __ATOMIC_RELEASE);

    if (first)
        hv_exc_proxy(ctx, START_HV, HV_XNU_PANIC, NULL);

    return true;
}

static bool sptm_handle_dispatch(struct exc_info *ctx)
{
    u64 dispatch = ctx->regs[16];
    u8 ctrl = dispatch >> 56;
    if (ctrl && !(dispatch & 0x00ffffffffffffffULL))
        return sptm_handle_control(ctx, ctrl);

    u32 domain = (dispatch >> 48) & 0xff;
    u32 table = (dispatch >> 32) & 0xff;
    u32 endpoint = dispatch;
    bool handled = false;

    if (!(dispatch & 0xff00ff0000000000ULL)) {
        if (domain == 2 && table == 0) {
            handled = sptm_handle_txm(ctx, endpoint);
        } else if (domain == 0 && table == 0) {
            spin_lock(&sptm.service_lock);
            handled = sptm_handle_xnu_bootstrap(ctx, endpoint);
            spin_unlock(&sptm.service_lock);
        } else if (domain == 0 && table == 2 && endpoint <= 3) {
            spin_lock(&sptm.service_lock);
            handled = sptm_handle_sk_bootstrap(ctx, endpoint);
            spin_unlock(&sptm.service_lock);
        } else if (domain == 0 && table == 3 && endpoint <= 18) {
            handled = sptm_handle_dart(ctx, endpoint);
        } else if (domain == 0 && (table == 4 || table == 12) && endpoint <= 3) {
            handled = sptm_handle_dart_sk(ctx, endpoint);
        } else if (domain == 0 && table == 5 && endpoint <= 2) {
            handled = sptm_handle_sart(ctx, endpoint);
        } else if (domain == 0 && table == 6 && endpoint <= 8) {
            handled = sptm_handle_nvme(ctx, endpoint);
        } else if (domain == 0 && table == 7 && endpoint <= 13) {
            handled = sptm_handle_uat(ctx, endpoint);
        } else if (domain == 0 && table == 9 && endpoint <= 12) {
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            handled = true;
        } else if (domain == 3 && table == 0 && endpoint <= 3) {
            handled = sptm_handle_ringgate(ctx, endpoint);
        }
    }

    if (!handled) {
        printf("HV: unhandled SPTM dispatch x16=0x%lx (domain=%u table=%u ep=%u) "
               "x0=0x%lx x1=0x%lx x2=0x%lx x3=0x%lx elr=0x%lx\n",
               dispatch, domain, table, endpoint, ctx->regs[0], ctx->regs[1], ctx->regs[2],
               ctx->regs[3], ctx->elr);
    }

    return handled;
}

static bool sptm_handle_shadow_hvc(struct exc_info *ctx, u32 immediate)
{
    u32 rt = immediate & 0x1f;
    u64 value = rt == 31 ? 0 : ctx->regs[rt];

    if (immediate >= 0x1c0 && immediate < 0x280) {
        u32 operation = (immediate - 0x1c0) >> 5;
        u64 *shadow = hv_sprr_shadow(operation >> 1);
        if (operation & 1)
            *shadow = value;
        else if (rt != 31)
            ctx->regs[rt] = *shadow;
        return true;
    }

    if ((immediate >= 0x380 && immediate < 0x3a0) || (immediate >= 0x3c0 && immediate < 0x3e0))
        return hv_handle_pmc_hvc(ctx, immediate);

    if (immediate >= 0x400 && immediate < 0xa40) {
        return hv_handle_clpc_hvc(ctx, immediate);
    }

    if (immediate >= 0xa40 && immediate < 0xac0)
        return hv_handle_objc_bp_hvc(ctx, immediate);

    return false;
}

bool hv_sptm_handle_hvc_unlocked(struct exc_info *ctx, u32 immediate)
{
    if (!sptm.enabled)
        return false;

    // CLPC shadows and counter biases belong to the current CPU. They do not
    // need the global HV lock used by page-table and device services.
    if (immediate >= 0x400 && immediate < 0xa40)
        return hv_handle_clpc_hvc(ctx, immediate);

    return false;
}

bool hv_sptm_handle_hvc(struct exc_info *ctx, u32 immediate)
{
    if (!sptm.enabled)
        return false;

    if (immediate == 0)
        return sptm_handle_dispatch(ctx);

    if (immediate == SPTM_GENTER_XNU_PANIC_BEGIN)
        return sptm_handle_xnu_panic_begin(ctx);

    return sptm_handle_shadow_hvc(ctx, immediate);
}
