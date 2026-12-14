/* SPDX-License-Identifier: GPL-2.0-only */

#include "hv_sptm_internal.h"

static const u32 sptm_dart_shifts[] = {36, 25, SPTM_PAGE_SHIFT};

static struct sptm_dart *sptm_find_dart(u32 id)
{
    for (size_t index = 0; index < sptm.dart_count; index++) {
        if (sptm.darts[index].id == id)
            return &sptm.darts[index];
    }

    return NULL;
}

static bool sptm_dart_tlb_op(struct sptm_dart *dart, u32 op)
{
    // TLB registers are inaccessible while the DART is powered down.
    if (!dart->powered)
        return true;

    sysop("dsb sy");
    for (size_t index = 0; index < dart->instance_count; index++) {
        u64 base = dart->instances[index];
        write32(base + DART_TLB_OP, op);
        size_t retry = 0;
        while (read32(base + DART_TLB_OP) & DART_TLB_BUSY) {
            if (++retry == 10000) {
                printf("HV: SPTM DART %u TLB operation 0x%x timed out at 0x%lx\n", dart->id, op,
                       base);
                return false;
            }
        }
    }
    sysop("dsb sy");
    return true;
}

// Every leaf or table change flushes the whole SID rather than a DVA range.
static bool sptm_dart_flush_sid(struct sptm_dart *dart, u32 sid)
{
    return sptm_dart_tlb_op(dart, DART_TLB_FLUSH_SID | sid);
}

bool sptm_dart_flush_all(struct sptm_dart *dart)
{
    return sptm_dart_tlb_op(dart, DART_TLB_FLUSH_ALL);
}

static u64 sptm_dart_desc_pa(u64 descriptor)
{
    return ((descriptor >> 10) & DART_PTE_OFFSET_MASK) << SPTM_PAGE_SHIFT;
}

static u64 sptm_dart_desc(u64 pa)
{
    return (((pa >> SPTM_PAGE_SHIFT) & DART_PTE_OFFSET_MASK) << 10) | DART_PTE_VALID;
}

/*
 * Walk from the SID's root to dva's slot in the level-`level` table. Live DART
 * tables are only accessed through their Normal-NC alias, which is returned.
 */
static u64 sptm_dart_slot(const struct sptm_dart_sid *state, u64 dva, u32 level)
{
    u64 table = state->root;
    for (u32 current = state->root_level;; current++) {
        u64 slot =
            sptm_iommu_table_va(table) + ((dva >> sptm_dart_shifts[current]) & 0x7ff) * sizeof(u64);
        if (current == level)
            return slot;
        table = sptm_dart_desc_pa(read64(slot));
    }
}

// Firmware-locked TTBRs already hold their value and cannot be written.
static void sptm_dart_set_ttbr(struct sptm_dart *dart, u32 sid, u32 ttbr)
{
    if (!dart->powered)
        return;

    for (size_t index = 0; index < dart->instance_count; index++) {
        u64 base = dart->instances[index];
        if (!(read32(base + DART_REG_PROTECT) & BIT(0)))
            write32(base + DART_TTBR + sid * sizeof(u32), ttbr);
    }
}

// MAP_TABLE and UNMAP_TABLE: install or clear the SID's root, or one table descriptor.
static bool sptm_dart_set_table(struct exc_info *ctx, struct sptm_dart *dart, bool map)
{
    u32 sid = ctx->regs[1];
    u64 dva = ctx->regs[2];
    u32 level = ctx->regs[3];
    u64 table_pa = map ? ctx->regs[4] : 0;
    struct sptm_dart_sid *state = &dart->sid_states[sid];

    if (level == state->root_level) {
        sptm_dart_set_ttbr(dart, sid,
                           map ? ((table_pa >> 12) & 0xfffffffcULL) | DART_TTBR_VALID : 0);
        state->root = table_pa;
    } else {
        write64(sptm_dart_slot(state, dva, level - 1), map ? sptm_dart_desc(table_pa) : 0);
    }

    if (!sptm_dart_flush_sid(dart, sid))
        return false;
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

// Leaves expose their whole page: the subpage range is 4-byte units 0 to 0xfff.
static u64 sptm_dart_page_pte(u64 target, u64 options)
{
    return (0xfffULL << 40) | sptm_dart_desc(target) | (options & BIT(0) ? DART_PTE_RDPROT : 0) |
           (options & BIT(1) ? DART_PTE_WRPROT : 0) | (options & BIT(2) ? DART_PTE_UNCACHABLE : 0);
}

static bool sptm_dart_map_pages(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 sid = ctx->regs[1];
    u64 dva = ctx->regs[2];
    u64 targets = sptm_pointer_pa(ctx->regs[3]);
    u64 size = ctx->regs[4];
    u64 options = ctx->regs[5];
    struct sptm_dart_sid *state = &dart->sid_states[sid];
    u64 start = dva & ~SPTM_PAGE_MASK;
    u64 end = ALIGN_UP(dva + size, SPTM_PAGE_SIZE);
    bool changed = false;

    for (u64 page_dva = start; page_dva < end; page_dva += SPTM_PAGE_SIZE) {
        u64 target = read64(targets + ((page_dva - start) >> SPTM_PAGE_SHIFT) * sizeof(u64));
        u64 slot = sptm_dart_slot(state, page_dva, 2);
        u64 pte = sptm_dart_page_pte(target, options);
        changed |= read64(slot) != pte;
        write64(slot, pte);
    }
    sysop("dsb sy");

    if (changed && !sptm_dart_flush_sid(dart, sid))
        return false;
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_unmap_pages(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 sid = ctx->regs[1];
    u64 dva = ctx->regs[2];
    u64 size = ctx->regs[3];
    struct sptm_dart_sid *state = &dart->sid_states[sid];
    u64 start = dva & ~SPTM_PAGE_MASK;
    u64 end = ALIGN_UP(dva + size, SPTM_PAGE_SIZE);
    bool changed = false;

    for (u64 page_dva = start; page_dva < end; page_dva += SPTM_PAGE_SIZE) {
        u64 slot = sptm_dart_slot(state, page_dva, 2);
        u64 old = read64(slot);
        if (!(old & DART_PTE_VALID))
            continue;
        write64(slot, 0);
        changed = true;
    }
    sysop("dsb sy");

    if (changed && !sptm_dart_flush_sid(dart, sid))
        return false;
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_set_stream(struct exc_info *ctx, struct sptm_dart *dart, bool enable)
{
    u32 sid = ctx->regs[1];
    struct sptm_dart_sid *state = &dart->sid_states[sid];

    // Non-translating SIDs keep their streams, and retention DARTs keep them enabled.
    if ((state->tcr & DART_TCR_TRANSLATE) && (enable || !(dart->flags & SPTM_DART_RETENTION))) {
        u32 word = sid / 32;
        u32 bit = BIT(sid % 32);
        if (dart->powered) {
            u64 offset = (enable ? DART_ENABLE_STREAMS : DART_DISABLE_STREAMS) + word * sizeof(u32);
            for (size_t index = 0; index < dart->instance_count; index++)
                write32(dart->instances[index] + offset, bit);
        } else if (dart->saved_valid) {
            /* Power-up restores the deferred stream state. */
            for (size_t index = 0; index < dart->instance_count; index++) {
                if (enable)
                    dart->saved_streams[index][word] |= bit;
                else
                    dart->saved_streams[index][word] &= ~bit;
            }
        }
        sysop("dsb sy");
    }

    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_clear_interrupt_status(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 inst = ctx->regs[1];
    u32 bits = ctx->regs[2] & 0x777;
    if (dart->powered && bits && inst < dart->instance_count) {
        u16 status_off = dart->interrupt_status_offset ? dart->interrupt_status_offset : 0x164;
        write32(dart->instances[inst] + status_off, bits);
        sysop("dsb sy");
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_read_tlb_entry(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 inst = ctx->regs[1];
    if (!dart->powered || inst >= dart->instance_count) {
        ctx->regs[0] = 0;
        ctx->regs[1] = 0;
        return true;
    }

    u64 base = dart->instances[inst];
    u32 idx = ((ctx->regs[2] & 0x3fff) << 8) | ((ctx->regs[3] & 0xf) << 4) | (ctx->regs[4] & 0x7);
    write32(base + 0x84, idx);
    sysop("dsb sy");
    write32(base + DART_TLB_OP, 0x200);
    for (size_t retry = 0; read32(base + DART_TLB_OP) & DART_TLB_BUSY; retry++) {
        if (retry == 10000) {
            printf("HV: SPTM DART %u TLB read timed out at 0x%lx\n", dart->id, base);
            return false;
        }
    }
    sysop("dsb sy");

    ctx->regs[0] = dart->major <= 1 ? read32(base + 0x88) : read64(base + 0x88);
    ctx->regs[1] = read64(base + 0x90);
    return true;
}

static bool sptm_dart_set_legacy_smmu(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 inst = ctx->regs[1];
    u32 selector = ctx->regs[2];
    if (dart->powered && inst < dart->smmu_count) {
        write32(dart->smmu_instances[inst] + 0x80, selector);
        sysop("dsb sy");
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_set_smmu_stt(struct exc_info *ctx, struct sptm_dart *dart)
{
    u32 stt_index = ctx->regs[1] & 0xffff;
    if (dart->powered) {
        sysop("dsb sy");
        for (size_t index = 0; index < dart->smmu_count; index++) {
            u64 base = dart->smmu_instances[index];
            write32(base + 0x80, stt_index);
            size_t retry = 0;
            while (read32(base + 0x80) & BIT(31)) {
                if (++retry == 100000) {
                    printf("HV: SPTM DART %u SMMU STT 0x%x timed out at 0x%lx\n", dart->id,
                           stt_index, base);
                    return false;
                }
            }
        }
        sysop("dsb sy");
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_zero_tlimits(struct exc_info *ctx, struct sptm_dart *dart)
{
    if (dart->powered) {
        for (size_t index = 0; index < dart->instance_count; index++) {
            u64 base = dart->instances[index];
            write32(base + DART_TEQRESERVE, 0);
            write32(base + DART_TLIMIT, 0);
        }
        sysop("dsb sy");
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_clear_selected_exceptions(struct exc_info *ctx, struct sptm_dart *dart)
{
    u64 desc_pa = sptm_pointer_pa(ctx->regs[1]);
    u32 inst = read32(desc_pa);
    if (dart->powered && dart->sid_exceptions && inst < dart->instance_count) {
        u64 base = dart->instances[inst];
        u32 words = min((u32)dart->sid_words, 8u);
        for (u32 i = 0; i < words; i++) {
            u32 mask = read32(desc_pa + 4 + i * sizeof(u32));
            if (mask)
                write32(base + DART_SID_EXCEPTIONS + i * sizeof(u32), mask);
        }
        sysop("dsb sy");
        if (words)
            (void)read32(base + DART_SID_EXCEPTIONS + (words - 1) * sizeof(u32));
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

static bool sptm_dart_disable_all_interrupts(struct exc_info *ctx, struct sptm_dart *dart)
{
    if (dart->powered) {
        u16 status_off = dart->interrupt_status_offset ? dart->interrupt_status_offset : 0x164;
        u16 enable_off = dart->interrupt_enable_offset ? dart->interrupt_enable_offset : 0x160;
        for (size_t index = 0; index < dart->instance_count; index++) {
            u64 base = dart->instances[index];
            write32(base + status_off, UINT32_MAX);
            sysop("dsb sy");
            write32(base + enable_off, 0);
            sysop("dsb sy");
            (void)read32(base + status_off);
        }
    }
    ctx->regs[0] = SPTM_STATUS_SUCCESS;
    return true;
}

bool sptm_handle_dart_sk(struct exc_info *ctx, u32 endpoint)
{
    struct sptm_dart *dart = sptm_find_dart(ctx->regs[0]);
    if (!dart) {
        ctx->regs[0] = 1;
        return true;
    }

    bool handled = true;
    spin_lock(&sptm.service_lock);
    switch (endpoint) {
        case 0: /* FLUSH_SID */
            handled = sptm_dart_flush_sid(dart, ctx->regs[4]);
            ctx->regs[0] = handled ? 1 : 0;
            break;
        case 1: /* TLBI_BARRIER */
            sysop("dsb sy");
            ctx->regs[0] = 1;
            break;
        case 2: /* ACQUIRE_CLOCK_PROTECTION */
            dart->sk_clock_held = true;
            ctx->regs[0] = 1;
            break;
        case 3: /* RELEASE_CLOCK_PROTECTION */
            dart->sk_clock_held = false;
            ctx->regs[0] = 1;
            break;
        default:
            handled = false;
            break;
    }
    spin_unlock(&sptm.service_lock);
    return handled;
}

bool sptm_handle_dart(struct exc_info *ctx, u32 endpoint)
{
    struct sptm_dart *dart = sptm_find_dart(ctx->regs[0]);
    if (!dart) {
        if (endpoint > 8) {
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            return true;
        }
        return false;
    }

    bool handled;
    spin_lock(&sptm.service_lock);
    switch (endpoint) {
        case 0: /* MAP_TABLE */
            handled = sptm_dart_set_table(ctx, dart, true);
            break;
        case 1: /* UNMAP_TABLE */
            handled = sptm_dart_set_table(ctx, dart, false);
            break;
        case 2: /* MAP_PAGE */
            handled = sptm_dart_map_pages(ctx, dart);
            break;
        case 3: /* UNMAP_PAGE */
            handled = sptm_dart_unmap_pages(ctx, dart);
            break;
        case 4: /* POWERDOWN */
            handled = sptm_dart_power(ctx, dart, false);
            break;
        case 5: /* POWERUP */
            handled = sptm_dart_power(ctx, dart, true);
            break;
        case 6: /* INIT */
            handled = sptm_dart_init(ctx, dart);
            break;
        case 7: /* DISABLE_TRANSLATION */
            handled = sptm_dart_set_stream(ctx, dart, false);
            break;
        case 8: /* ENABLE_TRANSLATION */
            handled = sptm_dart_set_stream(ctx, dart, true);
            break;
        case 9: /* CLEAR_LEGACY_ERROR */
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            handled = true;
            break;
        case 10: /* CLEAR_INTERRUPT_STATUS */
            handled = sptm_dart_clear_interrupt_status(ctx, dart);
            break;
        case 11: /* CLEAR_ALL_ERRORS */
            handled = !dart->powered || sptm_dart_clear_errors(dart);
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            break;
        case 12: /* READ_TLB_ENTRY */
            handled = sptm_dart_read_tlb_entry(ctx, dart);
            break;
        case 13: /* SET_LEGACY_SMMU_SELECTOR */
            handled = sptm_dart_set_legacy_smmu(ctx, dart);
            break;
        case 14: /* SET_SMMU_STT_INDEX */
            handled = sptm_dart_set_smmu_stt(ctx, dart);
            break;
        case 15: /* ZERO_TRANSACTION_LIMITS */
            handled = sptm_dart_zero_tlimits(ctx, dart);
            break;
        case 16: /* CLEAR_SELECTED_EXCEPTIONS */
            handled = sptm_dart_clear_selected_exceptions(ctx, dart);
            break;
        case 18: /* DISABLE_ALL_INTERRUPTS */
            handled = sptm_dart_disable_all_interrupts(ctx, dart);
            break;
        default:
            ctx->regs[0] = SPTM_STATUS_SUCCESS;
            handled = true;
            break;
    }
    spin_unlock(&sptm.service_lock);
    return handled;
}
