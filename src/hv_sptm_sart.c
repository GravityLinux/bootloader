/* SPDX-License-Identifier: GPL-2.0-only */

#include "hv_sptm_internal.h"

static inline u64 sptm_sart_paddr_off(size_t index)
{
    return (sptm.sart_version >= 4 ? 0x60 : 0x40) + index * sizeof(u32);
}

static inline u64 sptm_sart_size_off(size_t index)
{
    return (sptm.sart_version >= 4 ? 0xc0 : 0x80) + index * sizeof(u32);
}

static void sptm_sart_read_entry(size_t index, u32 *flags, u64 *pa, u64 *size)
{
    *flags = read32(sptm.sart_base + index * sizeof(u32)) & 0xff;
    *pa = (u64)read32(sptm.sart_base + sptm_sart_paddr_off(index)) << SPTM_SART_PAGE_SHIFT;
    u64 pages = read32(sptm.sart_base + sptm_sart_size_off(index)) & 0x3fffffff;
    if (*flags && !sptm.sart_exclusive_bounds)
        pages++;
    *size = pages << SPTM_SART_PAGE_SHIFT;
}

static bool sptm_sart_map(struct exc_info *ctx)
{
    u64 pa = ctx->regs[0];
    u64 size = ctx->regs[1];
    u32 permission = ctx->regs[2];
    bool guard = ctx->regs[3];
    u64 pages = size >> SPTM_SART_PAGE_SHIFT;
    u64 encoded_pages = sptm.sart_exclusive_bounds ? pages : pages - 1;

    spin_lock(&sptm.service_lock);
    size_t entries = sptm.sart_entries;
    size_t free_index = entries;
    for (size_t index = 0; index < entries; index++) {
        if ((sptm.sart_protected_mask & BIT(index)) ||
            (read32(sptm.sart_base + index * sizeof(u32)) & 0xff))
            continue;
        free_index = index;
        break;
    }

    if (free_index == entries) {
        printf("HV: SPTM SART has no free hardware entry "
               "(protected=0x%x guarded=0x%x)\n",
               sptm.sart_protected_mask, sptm.sart_guarded_mask);
        spin_unlock(&sptm.service_lock);
        return false;
    }

    if (guard) {
        if (!sptm.sart_guarded_mask && sptm.sart_canary)
            write32(sptm.sart_canary, 0xabfedeed);
        sptm.sart_guarded_mask |= BIT(free_index);
    }

    write32(sptm.sart_base + sptm_sart_paddr_off(free_index), pa >> SPTM_SART_PAGE_SHIFT);
    write32(sptm.sart_base + sptm_sart_size_off(free_index), encoded_pages);
    write32(sptm.sart_base + free_index * sizeof(u32), permission ? 0xff : 0xea);
    sysop("dsb sy");
    spin_unlock(&sptm.service_lock);

    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_sart_unmap(struct exc_info *ctx)
{
    u64 pa = ctx->regs[0];
    u64 size = ctx->regs[1];

    spin_lock(&sptm.service_lock);
    size_t entries = sptm.sart_entries;
    size_t found = 0;
    u32 found_flags = 0;
    for (; found < entries; found++) {
        u64 entry_pa, entry_size;
        if (sptm.sart_protected_mask & BIT(found))
            continue;
        sptm_sart_read_entry(found, &found_flags, &entry_pa, &entry_size);
        if (found_flags && entry_pa == pa && entry_size == size)
            break;
    }

    if (found < entries) {
        sptm.sart_guarded_mask &= ~BIT(found);

        write32(sptm.sart_base + found * sizeof(u32), 0);
        write32(sptm.sart_base + sptm_sart_size_off(found), 0);
        write32(sptm.sart_base + sptm_sart_paddr_off(found), 0);
        sysop("dsb sy");
    }
    spin_unlock(&sptm.service_lock);

    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

bool sptm_handle_sart(struct exc_info *ctx, u32 endpoint)
{
    switch (endpoint) {
        case 0:
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            return true;
        case 1:
            return sptm_sart_map(ctx);
        case 2:
            return sptm_sart_unmap(ctx);
        default:
            __builtin_unreachable();
    }
}
