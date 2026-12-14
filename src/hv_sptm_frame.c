/* SPDX-License-Identifier: GPL-2.0-only */

#include "hv_sptm_internal.h"

void sptm_init_frame_types(bool abi_27)
{
    struct sptm_frame_types *ft = &sptm.ft;
    u8 shift = abi_27 ? 1 : 0;

    ft->untyped = 0;
    ft->unused = 1;
    ft->sptm_default = 2;
    ft->sptm_ro = 3;
    ft->sptm_code = 4;
    ft->sptm_txm_code = 5;
    ft->kernel_code = 6;
    ft->kernel_code_dbg_rw = 7;
    ft->kernel_root = 8;
    ft->page_table = 9;
    ft->iommu_bootstrap = 10;
    ft->xnu_default = 11;
    ft->xnu_ro = 12;
    ft->xnu_ro_dbg_rw = 13;
    ft->xnu_user_exec = 14;
    ft->xnu_user_debug = 15;
    ft->xnu_user_jit = 16;
    ft->xnu_user_tpro = 17;
    ft->user_root = 18;
    ft->shared_root = 19;
    ft->xnu_pt = 20;
    ft->shared_pt = 21;
    ft->rozone_pt = 22;
    ft->commpage_pt = 23;
    ft->xnu_iommu = 24;
    ft->xnu_rozone = 25;
    ft->xnu_io = 26;
    ft->protected_io = 27;
    ft->coprocessor_ro_io = 28;
    ft->commpage_rw = 29;
    ft->commpage_ro = 30;
    ft->commpage_rx = 31;
    ft->tag_storage = 32;
    ft->stage2_root = 33;
    ft->stage2_pt = 34;
    ft->kernel_restricted = 35;
    ft->cputrace_pa = 36;
    ft->cputrace_va = 37;
    ft->restricted_io = 38;
    ft->restricted_io_ro = abi_27 ? 39 : SPTM_FRAME_INVALID;
    ft->restricted_io_telemetry = 39 + shift;
    ft->subpage = 40 + shift;
    ft->txm_default = 41 + shift;
    ft->txm_free_list = 48 + shift;
    ft->txm_bulk_data = 58 + shift;
    ft->txm_bulk_data_ro = 59 + shift;
    ft->txm_sep_secure_channel = 61 + shift;
    ft->sk_default = 62 + shift;
    ft->sk_shared_ro = 63 + shift;
    ft->sk_shared_rw = 64 + shift;
    ft->sk_io = 65 + shift;
    ft->sk_xnu_content = abi_27 ? 67 : SPTM_FRAME_INVALID;
    ft->count = abi_27 ? 68 : 66;
}

/*
 * libsptm frame classification byte (frame_params[type] + 0x01):
 *   0 = internal/other, 1 = CPU root table, 2 = CPU page table,
 *   3 = CPU data, 4 = tag storage, 5 = IOMMU table, 6 = I/O or untyped,
 *   7 = sub-page user roots.
 */
u8 sptm_frame_kind(u8 type)
{
    const struct sptm_frame_types *ft = &sptm.ft;

    if (type == ft->kernel_root || type == ft->user_root || type == ft->shared_root ||
        type == ft->stage2_root)
        return 1;

    if (type == ft->page_table || type == ft->xnu_pt || type == ft->shared_pt ||
        type == ft->rozone_pt || type == ft->commpage_pt || type == ft->stage2_pt)
        return 2;

    if (type == ft->kernel_code_dbg_rw || type == ft->xnu_default || type == ft->xnu_ro ||
        type == ft->xnu_ro_dbg_rw || type == ft->xnu_user_exec || type == ft->xnu_user_debug ||
        type == ft->xnu_user_jit || type == ft->xnu_user_tpro || type == ft->xnu_rozone ||
        type == ft->commpage_rw || type == ft->commpage_ro || type == ft->commpage_rx ||
        type == ft->kernel_restricted || type == ft->cputrace_pa || type == ft->cputrace_va ||
        type == ft->txm_default || type == ft->txm_free_list || type == ft->txm_bulk_data ||
        type == ft->txm_bulk_data_ro || type == ft->txm_sep_secure_channel ||
        type == ft->sk_default || type == ft->sk_shared_ro || type == ft->sk_shared_rw ||
        (ft->sk_xnu_content != SPTM_FRAME_INVALID && type == ft->sk_xnu_content))
        return 3;

    if (type == ft->tag_storage)
        return 4;

    if (type == ft->iommu_bootstrap || type == ft->xnu_iommu)
        return 5;

    if (type == ft->untyped || sptm_is_io_type(type))
        return 6;

    if (type == ft->subpage)
        return 7;

    return 0;
}

bool sptm_is_table_type(u8 type)
{
    u8 kind = sptm_frame_kind(type);
    return kind == 1 || kind == 2 || kind == 7;
}

bool sptm_is_root_type(u8 type)
{
    const struct sptm_frame_types *ft = &sptm.ft;
    /* Keep xnu_pt compatible with 26.6.2 callers that pass root metadata on retype. */
    return type == ft->kernel_root || type == ft->user_root || type == ft->shared_root ||
           type == ft->xnu_pt || type == ft->stage2_root || type == ft->subpage;
}

bool sptm_is_io_type(u8 type)
{
    const struct sptm_frame_types *ft = &sptm.ft;
    return type == ft->xnu_io || type == ft->protected_io || type == ft->coprocessor_ro_io ||
           type == ft->restricted_io ||
           (ft->restricted_io_ro != SPTM_FRAME_INVALID && type == ft->restricted_io_ro) ||
           type == ft->restricted_io_telemetry || type == ft->sk_io;
}

bool sptm_is_sk_cpu_type(u8 type)
{
    const struct sptm_frame_types *ft = &sptm.ft;
    return type == ft->sk_default || type == ft->sk_shared_ro || type == ft->sk_shared_rw ||
           (ft->sk_xnu_content != SPTM_FRAME_INVALID && type == ft->sk_xnu_content);
}

u8 *sptm_frame_entry(u64 pa)
{
    if ((pa & SPTM_PAGE_MASK) || !sptm_is_managed_range(pa, SPTM_PAGE_SIZE))
        return NULL;

    u64 index = (pa - sptm.managed_start) >> SPTM_PAGE_SHIFT;
    return (u8 *)(sptm.frame_table_pa + index * 16);
}

u8 *sptm_tag_storage_entry(u64 data_pa)
{
    if (!sptm.tag_storage_start || data_pa < sptm.dram_base)
        return NULL;
    u64 tag_pa = sptm.tag_storage_start + (((data_pa - sptm.dram_base) >> 19) << SPTM_PAGE_SHIFT);
    if (tag_pa < sptm.tag_storage_start || tag_pa >= sptm.tag_storage_end)
        return NULL;
    return sptm_frame_entry(tag_pa);
}

// XNU reads a page table's valid-entry count to decide when the table is empty.
void sptm_adjust_table_valid(u64 slot, int delta)
{
    u64 count = (u64)sptm_frame_entry(slot & ~SPTM_PAGE_MASK) + 8;
    write16(count, read16(count) + delta);
}
