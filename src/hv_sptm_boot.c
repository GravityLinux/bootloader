/* SPDX-License-Identifier: GPL-2.0-only */

#include "hv_sptm_internal.h"

#include "adt.h"
#include "soc.h"
#include "xnuboot.h"

// Headroom for fixed boot objects and ADT-derived platform configuration.
#define SPTM_AUX_FIXED_SIZE        (96 * SZ_1M)
#define SPTM_CPU_STACK_WINDOW_SIZE SZ_1M
#define SPTM_CL4_ALLOC_WINDOW_SIZE (512 * SZ_1M)
// TXM indexes a compile-time channel array (16 slots on T6041, 36 on T6050),
// even when fewer CPU IDs are present in the ADT. Back every supported slot.
#define SPTM_TXM_BOOT_CHANNELS     64
#define SPTM_BOOTSTRAP_SIZE_26     0x340
#define SPTM_BOOTSTRAP_SIZE_27     0x368
#define SPTM_FRAME_ENTRY_SIZE      16
#define SPTM_FRAME_PARAM_SIZE      0x90
#define SPTM_VM_MAX_KERNEL_ADDRESS 0xfffffecfffffffffULL

#define SPTM_TCR_BOOT_26   0x010800336511a511ULL
#define SPTM_MAIR_BOOT_26  0x0c0d00ff01a040ffULL
#define SPTM_SCTLR_BOOT_26 0x100010103414593dULL

#define SPTM_TCR_BOOT_27   0x310800736511a511ULL
#define SPTM_MAIR_BOOT_27  0x0c0d00f001a040ffULL
#define SPTM_SCTLR_BOOT_27 0x10001c103414593dULL

#define SPTM_LEAF_CODE       0x603
#define SPTM_LEAF_DATA       0x60000000000703ULL
#define SPTM_LEAF_DATA_OUTER 0x60000000000603ULL
#define SPTM_LEAF_DATA_NC    0x60000000000407ULL
#define SPTM_BLOCK_RWX_OUTER 0x601ULL
#define SPTM_TABLE_DESC      3

#define MACHO_MAGIC_64      0xfeedfacf
#define MACHO_LC_SEGMENT_64 0x19
#define MACHO_LC_UNIXTHREAD 0x05
#define MACHO_VM_PROT_WRITE 2
#define MACHO_VM_PROT_EXEC  4

struct macho_header_64 {
    u32 magic;
    u32 cpu_type;
    u32 cpu_subtype;
    u32 file_type;
    u32 command_count;
    u32 command_size;
    u32 flags;
    u32 reserved;
} PACKED;

struct macho_command {
    u32 type;
    u32 size;
} PACKED;

struct macho_segment_64 {
    struct macho_command command;
    char name[16];
    u64 vm_address;
    u64 vm_size;
    u64 file_offset;
    u64 file_size;
    u32 maximum_protection;
    u32 initial_protection;
    u32 section_count;
    u32 flags;
} PACKED;

struct macho_thread_64 {
    struct macho_command command;
    u32 flavor;
    u32 count;
    u64 x[29];
    u64 fp;
    u64 lr;
    u64 sp;
    u64 pc;
    u32 cpsr;
    u32 flags;
} PACKED;

struct sptm_boot_pt_page {
    u64 pa;
    u8 level;
};

struct sptm_boot_io_range {
    u64 address;
    u64 size;
    u32 flags;
    u32 signature;
} PACKED;

struct sptm_boot_io_filter {
    u32 signature;
    u16 offset;
    u16 length;
} PACKED;

struct sptm_boot_papt {
    u64 pa;
    u64 va;
    u32 count;
    u32 reserved;
} PACKED;

struct sptm_boot_context {
    struct sptm_allocator allocator;
    u64 dram_base;
    u64 dram_size;
    u64 managed_start;
    u64 managed_end;
    u64 physmap_base;
    u64 physmap_end;
    u64 kernel_pa;
    u64 kernel_vmin;
    u64 kernel_vmax;
    u64 kernel_entry;
    u64 ttbr0_pa;
    u64 ttbr1_pa;
    u64 empty_ttbr0_pa;
    u64 bootstrap_pa;
    u64 panic_state_pa;
    u64 scratch_pa;
    u64 frame_table_pa;
    u64 uat_global_state_pa;
    u64 uat_global_root_pa;
    u64 uat_l2_pa;
    u64 uat_l2_va;
    u64 sapt_pa;
    u64 sapt_size;
    u64 sapt_va;
    u64 txm_info_va;
    u8 *frame_table;
    u8 *frame_priority;
};

static struct {
    bool ready;
    u64 entry;
    u64 bootargs_va;
    u64 bootstrap_va;
    struct sptm_boot_pt_page *pages;
    size_t page_capacity;
    u32 page_count;
} sptm_boot;

void *sptm_alloc(struct sptm_allocator *allocator, size_t size, size_t alignment)
{
    u64 address = ALIGN_UP(allocator->next, alignment);
    assert(address <= allocator->end && size <= allocator->end - address);
    allocator->next = address + size;
    return (void *)address;
}

void *sptm_alloc_zero(struct sptm_allocator *allocator, size_t size, size_t alignment)
{
    void *result = sptm_alloc(allocator, size, alignment);
    memset(result, 0, size);
    return result;
}

u64 sptm_adt_integer(int node, const char *name, u64 fallback)
{
    u32 size;
    const void *value = adt_getprop(adt, node, name, &size);
    if (!value)
        return fallback;
    u64 result = 0;
    memcpy(&result, value, min(size, (u32)sizeof(result)));
    return result;
}

static bool sptm_boot_adt_bool(int node, const char *name, bool fallback)
{
    u32 size;
    const void *value = adt_getprop(adt, node, name, &size);
    if (!value)
        return fallback;
    if (!size)
        return true;
    u64 result = 0;
    memcpy(&result, value, min(size, (u32)sizeof(result)));
    return result != 0;
}

static bool sptm_boot_adt_region_opt(int node, const char *name, u64 *address, u64 *size)
{
    u64 region[2];
    if (ADT_GETPROP_ARRAY(adt, node, name, region) < 0)
        return false;
    if (region[0] == UINT64_MAX && region[1] == UINT64_MAX)
        return false;
    *address = region[0];
    *size = region[1];
    return true;
}

static void sptm_boot_adt_region(int node, const char *name, u64 *address, u64 *size)
{
    if (!sptm_boot_adt_region_opt(node, name, address, size))
        panic("SPTM: memory map has no %s region\n", name);
}

static u64 sptm_boot_property(const int *nodes, size_t count, const char *name, u64 fallback)
{
    for (size_t index = 0; index < count; index++) {
        if (adt_get_property(adt, nodes[index], name))
            return sptm_adt_integer(nodes[index], name, fallback);
    }
    return fallback;
}

static bool sptm_boot_bool_property(const int *nodes, size_t count, const char *name, bool fallback)
{
    for (size_t index = 0; index < count; index++) {
        if (adt_get_property(adt, nodes[index], name))
            return sptm_boot_adt_bool(nodes[index], name, fallback);
    }
    return fallback;
}

static u64 sptm_boot_alloc(struct sptm_boot_context *context, size_t size, size_t alignment)
{
    return (u64)sptm_alloc_zero(&context->allocator, size, alignment);
}

static u64 sptm_boot_alloc_page(struct sptm_boot_context *context)
{
    return sptm_boot_alloc(context, SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
}

static u64 sptm_boot_va(const struct sptm_boot_context *context, u64 pa)
{
    return context->physmap_base + pa - context->managed_start;
}

static u64 sptm_boot_alloc_table(struct sptm_boot_context *context, u8 level)
{
    u64 pa = sptm_boot_alloc_page(context);
    assert(sptm_boot.page_count < sptm_boot.page_capacity);
    sptm_boot.pages[sptm_boot.page_count++] = (struct sptm_boot_pt_page){pa, level};
    return pa;
}

static u64 sptm_boot_ensure_l3(struct sptm_boot_context *context, u64 root, u64 va)
{
    u64 table = root;
    for (u32 level = 1, shift = 36; level <= 2; level++, shift -= 11) {
        u64 *slot = (u64 *)table + ((va >> shift) & 0x7ff);
        if (!(*slot & 1))
            *slot = sptm_boot_alloc_table(context, level + 1) | SPTM_TABLE_DESC;
        table = *slot & SPTM_DESC_PA_MASK_16K;
    }
    return table;
}

static void sptm_boot_map_page(struct sptm_boot_context *context, u64 root, u64 va, u64 pa,
                               u64 attributes)
{
    u64 table = sptm_boot_ensure_l3(context, root, va);
    ((u64 *)table)[(va >> SPTM_PAGE_SHIFT) & 0x7ff] = (pa & SPTM_DESC_PA_MASK_16K) | attributes;
}

static void sptm_boot_map_range(struct sptm_boot_context *context, u64 root, u64 va, u64 pa,
                                u64 size, u64 attributes)
{
    for (u64 offset = 0; offset < size; offset += SPTM_PAGE_SIZE)
        sptm_boot_map_page(context, root, va + offset, pa + offset, attributes);
}

static void sptm_boot_preallocate_l3(struct sptm_boot_context *context, u64 root, u64 start,
                                     u64 end)
{
    for (u64 va = ALIGN_DOWN(start, SZ_32M); va < ALIGN_UP(end, SZ_32M); va += SZ_32M)
        sptm_boot_ensure_l3(context, root, va);
}

// Upper bound for the L2 and L3 tables touched by a half-open VA range.
// Count ranges independently: overlapping ranges only make the bound safer.
static size_t sptm_boot_range_tables(u64 start, u64 end)
{
    if (start == end)
        return 0;
    assert(start < end);
    return ((end - 1) >> 25) - (start >> 25) + 1 +
           ((end - 1) >> 36) - (start >> 36) + 1;
}

static u16 sptm_boot_valid_count(u64 table)
{
    u16 count = 0;
    for (size_t index = 0; index < SPTM_PAGE_SIZE / sizeof(u64); index++)
        count += (((u64 *)table)[index] & 1) != 0;
    return count;
}

static void sptm_boot_set_frame(struct sptm_boot_context *context, u64 pa, u8 type, u8 level,
                                u16 valid)
{
    if (pa < context->managed_start || pa >= context->managed_end)
        return;
    u8 *entry = context->frame_table +
                ((pa - context->managed_start) >> SPTM_PAGE_SHIFT) * SPTM_FRAME_ENTRY_SIZE;
    memset(entry, 0, SPTM_FRAME_ENTRY_SIZE);
    entry[2] = type;
    if (sptm_is_table_type(type)) {
        entry[4] = level;
        write16((u64)entry + 8, valid);
    }
}

static void sptm_boot_set_frame_range(struct sptm_boot_context *context, u64 start, u64 end,
                                      u8 type)
{
    for (u64 pa = ALIGN_DOWN(start, SPTM_PAGE_SIZE); pa < ALIGN_UP(end, SPTM_PAGE_SIZE);
         pa += SPTM_PAGE_SIZE)
        sptm_boot_set_frame(context, pa, type, 0, 0);
}

static void sptm_boot_macho_info(struct sptm_boot_context *context)
{
    const struct macho_header_64 *header = (void *)context->kernel_pa;
    assert(header->magic == MACHO_MAGIC_64);
    const struct macho_command *command = (const void *)(header + 1);
    context->kernel_vmin = UINT64_MAX;
    for (u32 index = 0; index < header->command_count; index++) {
        if (command->type == MACHO_LC_SEGMENT_64) {
            const struct macho_segment_64 *segment = (const void *)command;
            context->kernel_vmin = min(context->kernel_vmin, segment->vm_address);
            context->kernel_vmax =
                max(context->kernel_vmax, segment->vm_address + segment->vm_size);
        } else if (command->type == MACHO_LC_UNIXTHREAD) {
            context->kernel_entry = ((const struct macho_thread_64 *)command)->pc;
        }
        command = (const void *)command + command->size;
    }
}

static void sptm_boot_type_kernel_frames(struct sptm_boot_context *context)
{
    const struct macho_header_64 *header = (void *)context->kernel_pa;
    const struct macho_command *command = (const void *)(header + 1);
    for (u32 index = 0; index < header->command_count; index++) {
        if (command->type == MACHO_LC_SEGMENT_64) {
            const struct macho_segment_64 *segment = (const void *)command;
            u8 priority = 1;
            u8 type = sptm.ft.xnu_ro;
            if (segment->initial_protection & MACHO_VM_PROT_EXEC) {
                priority = 3;
                type = sptm.ft.kernel_code;
            } else if (segment->initial_protection & MACHO_VM_PROT_WRITE) {
                priority = 2;
                type = sptm.ft.xnu_default;
            }
            u64 start = ALIGN_DOWN(segment->vm_address, SPTM_PAGE_SIZE);
            u64 end = ALIGN_UP(segment->vm_address + segment->vm_size, SPTM_PAGE_SIZE);
            for (u64 va = start; va < end; va += SPTM_PAGE_SIZE) {
                u64 pa = context->kernel_pa + va - context->kernel_vmin;
                if (pa < context->managed_start || pa >= context->managed_end)
                    continue;
                size_t frame = (pa - context->managed_start) >> SPTM_PAGE_SHIFT;
                if (priority > context->frame_priority[frame]) {
                    context->frame_priority[frame] = priority;
                    sptm_boot_set_frame(context, pa, type, 0, 0);
                }
            }
        }
        command = (const void *)command + command->size;
    }
}

static void sptm_boot_sort_io_ranges(struct sptm_boot_io_range *ranges, u32 count)
{
    for (u32 index = 1; index < count; index++) {
        struct sptm_boot_io_range value = ranges[index];
        u32 position = index;
        while (position && (ranges[position - 1].address > value.address ||
                            (ranges[position - 1].address == value.address &&
                             ranges[position - 1].size > value.size))) {
            ranges[position] = ranges[position - 1];
            position--;
        }
        ranges[position] = value;
    }
}

static void sptm_boot_sort_io_filters(struct sptm_boot_io_filter *filters, u32 count)
{
    for (u32 index = 1; index < count; index++) {
        struct sptm_boot_io_filter value = filters[index];
        u32 position = index;
        while (position && (filters[position - 1].signature > value.signature ||
                            (filters[position - 1].signature == value.signature &&
                             filters[position - 1].offset > value.offset))) {
            filters[position] = filters[position - 1];
            position--;
        }
        filters[position] = value;
    }
}

static u64 sptm_cl4_alloc_table(struct sptm_boot_context *context)
{
    u64 pa = sptm_boot_alloc_page(context);
    sptm_boot_set_frame(context, pa, sptm.ft.sk_default, 0, 0);
    return pa;
}

static void sptm_cl4_map_page(struct sptm_boot_context *context, u64 root, u64 va, u64 pa,
                              u64 attrs)
{
    u64 table = root;
    for (u32 level = 1, shift = 36; level <= 2; level++, shift -= 11) {
        u64 *slot = (u64 *)table + ((va >> shift) & 0x7ff);
        if (!(*slot & 1))
            *slot = sptm_cl4_alloc_table(context) | SPTM_TABLE_DESC;
        table = *slot & SPTM_DESC_PA_MASK_16K;
    }
    ((u64 *)table)[(va >> SPTM_PAGE_SHIFT) & 0x7ff] = (pa & SPTM_DESC_PA_MASK_16K) | attrs;
}

static void sptm_cl4_map_range(struct sptm_boot_context *context, u64 root, u64 va, u64 pa,
                               u64 size, u64 attrs)
{
    for (u64 off = 0; off < size; off += SPTM_PAGE_SIZE)
        sptm_cl4_map_page(context, root, va + off, pa + off, attrs);
}

static void sptm_cl4_identity_map_blocks(struct sptm_boot_context *context, u64 root, u64 start,
                                         u64 end, u64 block_attrs)
{
    for (u64 pa = ALIGN_DOWN(start, SZ_32M); pa < ALIGN_UP(end, SZ_32M); pa += SZ_32M) {
        u64 *l1_slot = (u64 *)root + ((pa >> 36) & 0x7ff);
        if (!(*l1_slot & 1))
            *l1_slot = sptm_cl4_alloc_table(context) | SPTM_TABLE_DESC;
        u64 l2 = *l1_slot & SPTM_DESC_PA_MASK_16K;
        ((u64 *)l2)[(pa >> 25) & 0x7ff] = pa | block_attrs;
    }
}

static void sptm_boot_setup_cl4(struct sptm_boot_context *context, int memory_map, int chosen,
                                u64 guest_adt, u64 devtree_size, u64 aux_end,
                                size_t frame_table_size, size_t managed_pages, u64 data_leaf)
{
    u64 rx_pa, rx_sz, rw_pa, rw_sz, le_pa, le_sz, ro_pa, ro_sz;
    u64 entry_va, entry_sz, virt_va, virt_sz, dummy_pa, dummy_sz;

    if (!sptm_boot_adt_region_opt(memory_map, "CL4-rx", &rx_pa, &rx_sz))
        return;

    sptm_boot_adt_region(memory_map, "CL4-rw", &rw_pa, &rw_sz);
    sptm_boot_adt_region(memory_map, "CL4-le", &le_pa, &le_sz);
    sptm_boot_adt_region(memory_map, "CL4-ro", &ro_pa, &ro_sz);
    sptm_boot_adt_region(memory_map, "CL4-entry", &entry_va, &entry_sz);
    sptm_boot_adt_region(memory_map, "CL4-virt", &virt_va, &virt_sz);
    sptm_boot_adt_region(memory_map, "CL4-dummypage", &dummy_pa, &dummy_sz);

    u64 cl4_ttbr0 = sptm_cl4_alloc_table(context);
    u64 cl4_ttbr1 = sptm_cl4_alloc_table(context);

    /* Identity-map DRAM in TTBR0 (RWX) so cL4 can execute its physical boot entry and access PA objects. */
    sptm_cl4_identity_map_blocks(context, cl4_ttbr0, context->dram_base,
                                 context->dram_base + context->dram_size, SPTM_BLOCK_RWX_OUTER);

    /*
     * Map the four BUND protection groups at virt_va + BUND offset:
     *   CL4-rx (RX), CL4-rw (RW), CL4-le (RO), CL4-ro (RO).
     */
    u64 ro_leaf = data_leaf | (2ULL << 6); /* AP[2:1] = 10 -> EL1 RO */
    sptm_cl4_map_range(context, cl4_ttbr1, virt_va + (rx_pa - rx_pa), rx_pa, rx_sz, SPTM_LEAF_CODE);
    sptm_cl4_map_range(context, cl4_ttbr1, virt_va + (rw_pa - rx_pa), rw_pa, rw_sz, data_leaf);
    sptm_cl4_map_range(context, cl4_ttbr1, virt_va + (le_pa - rx_pa), le_pa, le_sz, ro_leaf);
    sptm_cl4_map_range(context, cl4_ttbr1, virt_va + (ro_pa - rx_pa), ro_pa, ro_sz, ro_leaf);

    u64 handoff_pa = sptm_boot_alloc_page(context);
    u64 scratch0_pa = sptm_boot_alloc_page(context);
    u64 scratch1_pa = sptm_boot_alloc_page(context);

    u64 alloc_start = aux_end;
    u64 alloc_end = min(alloc_start + SPTM_CL4_ALLOC_WINDOW_SIZE,
                        sptm.tag_storage_start ? sptm.tag_storage_start : context->managed_end);
    assert(alloc_end > alloc_start);

    /* Populate the 0x134-byte cL4 cold-entry handoff structure. */
    write64(handoff_pa + 0x000, context->managed_start);
    write64(handoff_pa + 0x008, context->managed_end - context->managed_start);
    write64(handoff_pa + 0x010, alloc_start);
    write64(handoff_pa + 0x018, ro_pa);
    write64(handoff_pa + 0x020, rx_pa);
    write64(handoff_pa + 0x028, rw_pa);
    write64(handoff_pa + 0x030, le_pa);
    write64(handoff_pa + 0x038, guest_adt);
    write64(handoff_pa + 0x040, devtree_size);
    write64(handoff_pa + 0x048, 0);
    u32 entropy_len = 0;
    const void *entropy = adt_getprop(adt, chosen, "cl4-entropy", &entropy_len);
    if (entropy && entropy_len)
        memcpy((void *)(handoff_pa + 0x050), entropy, min(entropy_len, 0xc0U));
    write64(handoff_pa + 0x110, scratch0_pa);
    write64(handoff_pa + 0x118, scratch1_pa);
    write64(handoff_pa + 0x120, context->frame_table_pa);
    write64(handoff_pa + 0x128, frame_table_size);
    write32(handoff_pa + 0x130, (u32)managed_pages);

    /* Frame-type cL4 regions per exclaves.md section 3.2. */
    sptm_boot_set_frame_range(context, rx_pa, rx_pa + rx_sz, sptm.ft.sk_default);
    sptm_boot_set_frame_range(context, rw_pa, rw_pa + rw_sz, sptm.ft.sk_default);
    sptm_boot_set_frame_range(context, le_pa, le_pa + le_sz, sptm.ft.sk_default);
    sptm_boot_set_frame_range(context, ro_pa, ro_pa + ro_sz, sptm.ft.sk_default);
    sptm_boot_set_frame_range(context, dummy_pa, dummy_pa + dummy_sz, sptm.ft.sk_default);
    sptm_boot_set_frame(context, handoff_pa, sptm.ft.sk_default, 0, 0);
    sptm_boot_set_frame_range(context, alloc_start, alloc_end, sptm.ft.sk_default);
    sptm_boot_set_frame(context, scratch0_pa, 0x40, 0, 0);
    sptm_boot_set_frame(context, scratch1_pa, 0x02, 0, 0);

    sptm.cl4_enabled = true;
    sptm.cl4_entry = rx_pa + (entry_va - virt_va);
    sptm.cl4_handoff_pa = handoff_pa;
    sptm.cl4_ttbr0_pa = cl4_ttbr0;
    sptm.cl4_ttbr1_pa = cl4_ttbr1;
    sptm.cl4_alloc_start = alloc_start;
    sptm.cl4_alloc_end = alloc_end;

    printf("HV: SPTM cL4 configured: entry=0x%lx virt=0x%lx rx=0x%lx(0x%lx) rw=0x%lx(0x%lx) "
           "le=0x%lx(0x%lx) ro=0x%lx(0x%lx) handoff=0x%lx alloc=[0x%lx..0x%lx)\n",
           entry_va, virt_va, rx_pa, rx_sz, rw_pa, rw_sz, le_pa, le_sz, ro_pa, ro_sz, handoff_pa,
           alloc_start, alloc_end);
}

u64 hv_sptm_init(u64 guest_adt, u64 cons_ops, u64 page_shift_const, u64 xnu_text)
{
    memset(&sptm_boot, 0, sizeof(sptm_boot));
    memset(&sptm, 0, sizeof(sptm));
    spin_init(&sptm.service_lock);

    /* Pin M4 family and A18 Pro to macOS 26.6.2 ABI; everything else uses 27.3. */
    bool abi_27 =
        chip_id != T8132 && chip_id != T6040 && chip_id != T6041 && chip_id != T8140;
    sptm.abi_27 = abi_27;
    sptm_init_frame_types(abi_27);
    printf("HV: SPTM init for chip 0x%x (ABI=%s)\n", chip_id, abi_27 ? "27.3" : "26.6.2");

    void *firmware_adt = adt;
    adt = (void *)guest_adt;

    int memory_map = adt_path_offset(adt, "/chosen/memory-map");
    u64 bootargs_pa, bootargs_size, kernel_size;
    struct sptm_boot_context context = {0};
    sptm_boot_adt_region(memory_map, "BootArgs", &bootargs_pa, &bootargs_size);
    sptm_boot_adt_region(memory_map, "Kernel-mach_header", &context.kernel_pa, &kernel_size);
    struct boot_args *bootargs = (void *)bootargs_pa;

    context.managed_start = bootargs->phys_base;
    context.managed_end = bootargs->phys_base + bootargs->mem_size;
    context.physmap_base = bootargs->virt_base;
    context.physmap_end = bootargs->virt_base + bootargs->mem_size;
    context.dram_base = ALIGN_DOWN(context.managed_start, BIT(30));
    context.dram_size = mem_size_actual ? mem_size_actual : bootargs->mem_size;
    assert(context.managed_end > context.managed_start);
    assert(context.physmap_end > context.physmap_base);
    sptm_boot_macho_info(&context);

    /* Discover SAPT table if present (for 27.3 libsptm_state v12). */
    int sapt_node = adt_path_offset(adt, "/arm-io/sapt");
    if (abi_27 && sapt_node >= 0) {
        u64 sapt_addr = sptm_adt_integer(sapt_node, "table-address", 0);
        u64 sapt_entries = sptm_adt_integer(sapt_node, "n-entries", 0);
        if (sapt_addr && sapt_entries) {
            context.sapt_pa = sapt_addr;
            context.sapt_size = ALIGN_UP((sapt_entries + 3) / 4, SPTM_PAGE_SIZE);
        }
    }

    u64 trustcache_pa, trustcache_size;
    sptm_boot_adt_region(memory_map, "TrustCache", &trustcache_pa, &trustcache_size);
    u64 adt_pa = ALIGN_DOWN(guest_adt, SPTM_PAGE_SIZE);
    u64 adt_offset = guest_adt - adt_pa;
    u64 adt_size = ALIGN_UP(adt_offset + bootargs->devtree_size, SPTM_PAGE_SIZE);
    u64 extradata_pa = min(adt_pa, ALIGN_DOWN(trustcache_pa, SPTM_PAGE_SIZE));
    u64 extradata_end =
        max(adt_pa + adt_size, ALIGN_UP(trustcache_pa + trustcache_size, SPTM_PAGE_SIZE));
    u64 extradata_size = extradata_end - extradata_pa;
    u64 extradata_va = ALIGN_DOWN(context.kernel_vmin - extradata_size, SPTM_PAGE_SIZE);

    // XNU adopts these empty L3s before normal pmap allocation is operational.
    // The fixed 64 MiB term stands in for the boot framebuffer size.
    u64 memory_segments = ALIGN_UP(bootargs->mem_size, BIT(28)) >> 28;
    u64 dynamic_l3_start = ALIGN_UP(context.physmap_end, SZ_32M);
    u64 dynamic_budget = (2 + memory_segments * 10) * SZ_1M;
    u64 dynamic_l3_end = ALIGN_UP(dynamic_l3_start + dynamic_budget + 64 * SZ_1M, 8 * SZ_1M);
    context.uat_l2_va = ALIGN_UP(dynamic_l3_end, SZ_32M);
    context.sapt_va = context.uat_l2_va + SPTM_PAGE_SIZE;
    u64 high_l3_end = SPTM_VM_MAX_KERNEL_ADDRESS + 1;

    // Two roots, then the tables for every mapping/preallocation below.
    sptm_boot.page_capacity = 3 + sptm_boot_range_tables(0, SPTM_PAGE_SIZE) +
        sptm_boot_range_tables(context.kernel_vmin, ALIGN_UP(context.kernel_vmax, SPTM_PAGE_SIZE)) +
        sptm_boot_range_tables(context.physmap_base, context.physmap_end) +
        sptm_boot_range_tables(extradata_va, extradata_va + extradata_size) +
        sptm_boot_range_tables(dynamic_l3_start, ALIGN_UP(dynamic_l3_end, SZ_32M)) +
        sptm_boot_range_tables(context.uat_l2_va,
                               context.sapt_va + max(context.sapt_size, (u64)SPTM_PAGE_SIZE)) +
        sptm_boot_range_tables(high_l3_end - SZ_32M, high_l3_end);
    size_t managed_pages = (context.managed_end - context.managed_start) / SPTM_PAGE_SIZE;
    size_t frame_table_size = managed_pages * SPTM_FRAME_ENTRY_SIZE;
    size_t external_ref_table_size = managed_pages * sizeof(u64);
    size_t table_records_size = sptm_boot.page_capacity * sizeof(*sptm_boot.pages);
    u64 aux_size = ALIGN_UP(SPTM_AUX_FIXED_SIZE + frame_table_size + external_ref_table_size +
                           managed_pages + table_records_size +
                           sptm_boot.page_capacity * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
    u64 aux_start = ALIGN_UP(bootargs->top_of_kernel_data, SPTM_PAGE_SIZE);
    assert(aux_start >= context.managed_start && aux_start <= context.managed_end);
    assert(aux_size <= context.managed_end - aux_start);
    u64 aux_end = aux_start + aux_size;
    context.allocator = (struct sptm_allocator){aux_start, aux_end};
    // Keep every handoff object below the RAM XNU is allowed to allocate.
    bootargs->top_of_kernel_data = aux_end;
    sptm_boot.pages = sptm_alloc(&context.allocator, table_records_size, 8);
    printf("HV: SPTM boot reservation: 0x%lx bytes, %zu table records\n",
           aux_size, sptm_boot.page_capacity);

    int cpus = adt_path_offset(adt, "/cpus");
    u32 cpu_count = 0;
    int cpu = cpus;
    ADT_FOREACH_CHILD(adt, cpu)
    cpu_count = max(cpu_count, (u32)sptm_adt_integer(cpu, "cpu-id", 0) + 1);
    assert(cpu_count && cpu_count <= MAX_CPUS);

    int sgx = adt_path_offset(adt, "/arm-io/sgx");
    int defaults = adt_path_offset(adt, "/defaults");
    int chosen = adt_path_offset(adt, "/chosen");
    int uat_nodes[] = {sgx, defaults, chosen};
    u8 uat_mode =
        sptm_boot_property(uat_nodes, ARRAY_SIZE(uat_nodes), "agx-address-space-mgmt-mode", 0);
    u8 uat_va_width = sptm_boot_property(uat_nodes, ARRAY_SIZE(uat_nodes), "uat-vaddr-size", 40);
    u16 uat_segment_limit =
        sptm_boot_property(uat_nodes, ARRAY_SIZE(uat_nodes), "uat-segment-limit", 64);
    u16 uat_mapping_limit =
        sptm_boot_property(uat_nodes, ARRAY_SIZE(uat_nodes), "uat-mapping-limit", 256);
    bool uat_tlbi_at_retype = sptm_boot_bool_property(uat_nodes, ARRAY_SIZE(uat_nodes),
                                                      "issue-gmmu-tlbis-at-retype", false);

    size_t bootstrap_size = abi_27 ? SPTM_BOOTSTRAP_SIZE_27 : SPTM_BOOTSTRAP_SIZE_26;
    context.bootstrap_pa = sptm_boot_alloc(&context, bootstrap_size, 16);
    u64 debug_header_pa = sptm_boot_alloc(&context, 0x100, 16);
    context.panic_state_pa = sptm_boot_alloc_page(&context);
    u64 papt_count_pa = sptm_boot_alloc(&context, sizeof(u32), 4);
    u64 papt_ranges_pa = sptm_boot_alloc(&context, 4 * sizeof(struct sptm_boot_papt), 8);
    u64 trace_buffer_pa = sptm_boot_alloc_page(&context);
    u64 dispatch_states_pa = sptm_boot_alloc_page(&context);
    u64 saved_states_pa = sptm_boot_alloc_page(&context);
    u64 event_counters_pa = sptm_boot_alloc_page(&context);
    u64 version_str_pa = sptm_boot_alloc(&context, 64, 8);
    memcpy((void *)version_str_pa, "m1n1-sptm-27.3", sizeof("m1n1-sptm-27.3"));
    u64 hiber_meta_pa = sptm_boot_alloc(&context, 256, 16);

    if (abi_27) {
        /* Per-CPU pointer arrays for dispatch_states, saved_states, event_counters. */
        u64 percpu_dispatch_bufs =
            sptm_boot_alloc(&context, cpu_count * 64, 64);
        u64 percpu_saved_bufs =
            sptm_boot_alloc(&context, cpu_count * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
        u64 percpu_event_bufs =
            sptm_boot_alloc(&context, cpu_count * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
        for (u32 index = 0; index < cpu_count; index++) {
            u64 d = percpu_dispatch_bufs + index * 64;
            write32(d, 5);
            write64(dispatch_states_pa + index * sizeof(u64), sptm_boot_va(&context, d));
            write64(saved_states_pa + index * sizeof(u64),
                    sptm_boot_va(&context, percpu_saved_bufs + index * SPTM_PAGE_SIZE));
            write64(event_counters_pa + index * sizeof(u64),
                    sptm_boot_va(&context, percpu_event_bufs + index * SPTM_PAGE_SIZE));
        }
    }

    context.scratch_pa = sptm_boot_alloc(&context, cpu_count * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
    u64 txm_stack_array_pa = sptm_boot_alloc(&context, SPTM_TXM_BOOT_CHANNELS * sizeof(u64), 8);
    u64 txm_stacks_pa =
        sptm_boot_alloc(&context, SPTM_TXM_BOOT_CHANNELS * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
    u64 txm_info_pa = sptm_boot_alloc(&context, 2 * SPTM_PAGE_SIZE, SPTM_PAGE_SIZE);
    context.txm_info_va = sptm_boot_va(&context, txm_info_pa);
    context.uat_global_state_pa = sptm_boot_alloc_page(&context);
    context.uat_global_root_pa = sptm_boot_alloc_page(&context);
    u64 kernel_stacks_pa = sptm_boot_alloc(&context, SPTM_CPU_STACK_WINDOW_SIZE, SPTM_PAGE_SIZE);
    context.frame_table_pa = sptm_boot_alloc(&context, frame_table_size, SPTM_PAGE_SIZE);
    context.frame_table = (void *)context.frame_table_pa;
    u64 frame_params_pa = sptm_boot_alloc(&context, 256 * SPTM_FRAME_PARAM_SIZE, SPTM_PAGE_SIZE);
    u64 pt_attrs_pa = sptm_boot_alloc(&context, 6 * sizeof(u64), 8);
    u64 ttbr0_zero_page_pa = sptm_boot_alloc_page(&context);

    u32 io_ranges_bytes, io_filters_bytes;
    const void *raw_io_ranges = adt_getprop(adt, defaults, "pmap-io-ranges", &io_ranges_bytes);
    const void *raw_io_filters = adt_getprop(adt, defaults, "pmap-io-filters", &io_filters_bytes);
    if (!raw_io_ranges)
        io_ranges_bytes = 0;
    if (!raw_io_filters)
        io_filters_bytes = 0;
    size_t io_ranges_size = ALIGN_UP(max(io_ranges_bytes, 1U), SPTM_PAGE_SIZE);
    size_t io_filters_size = ALIGN_UP(max(io_filters_bytes, 1U), SPTM_PAGE_SIZE);
    struct sptm_boot_io_range *io_ranges =
        sptm_alloc_zero(&context.allocator, io_ranges_size, SPTM_PAGE_SIZE);
    struct sptm_boot_io_filter *io_filters =
        sptm_alloc_zero(&context.allocator, io_filters_size, SPTM_PAGE_SIZE);
    memcpy(io_ranges, raw_io_ranges, io_ranges_bytes);
    memcpy(io_filters, raw_io_filters, io_filters_bytes);
    u32 io_range_count = io_ranges_bytes / sizeof(*io_ranges);
    u32 io_filter_count = io_filters_bytes / sizeof(*io_filters);
    sptm_boot_sort_io_ranges(io_ranges, io_range_count);
    sptm_boot_sort_io_filters(io_filters, io_filter_count);

    context.ttbr1_pa = sptm_boot_alloc_table(&context, 1);
    context.ttbr0_pa = sptm_boot_alloc_table(&context, 1);
    context.empty_ttbr0_pa = sptm_boot_alloc_table(&context, 1);
    // Locked platforms need Outer-shareable aliases for cross-cluster stability.
    u64 data_leaf =
        !cpu_features->apple_sysregs_unlocked ? SPTM_LEAF_DATA_OUTER : SPTM_LEAF_DATA;
    sptm_boot_map_page(&context, context.ttbr0_pa, 0, ttbr0_zero_page_pa, data_leaf);
    sptm_boot_map_range(&context, context.ttbr1_pa, context.kernel_vmin, context.kernel_pa,
                        ALIGN_UP(context.kernel_vmax - context.kernel_vmin, SPTM_PAGE_SIZE),
                        SPTM_LEAF_CODE);
    sptm_boot_map_range(&context, context.ttbr1_pa, context.physmap_base, context.managed_start,
                        context.managed_end - context.managed_start, data_leaf);
    // Override the global UAT root's physmap alias as Normal-NC.
    sptm_boot_map_page(&context, context.ttbr1_pa,
                       sptm_boot_va(&context, context.uat_global_root_pa),
                       context.uat_global_root_pa, SPTM_LEAF_DATA_NC);

    // XNU expects the locked ADT and TrustCache as EXTRADATA just below the kernelcache.
    sptm_boot_map_range(&context, context.ttbr1_pa, extradata_va, extradata_pa, extradata_size,
                        data_leaf);
    bootargs->devtree = (void *)(extradata_va + guest_adt - extradata_pa);

    context.uat_l2_pa = sptm_adt_integer(sgx, "gfx-shared-l2-region-base", 0);
    sptm_boot_preallocate_l3(&context, context.ttbr1_pa, dynamic_l3_start, dynamic_l3_end);
    // Keep the firmware-owned selector-9 page outside the physmap and empty-table range.
    sptm_boot_map_page(&context, context.ttbr1_pa, context.uat_l2_va, context.uat_l2_pa,
                       SPTM_LEAF_DATA_NC);
    if (context.sapt_pa && context.sapt_size) {
        sptm_boot_map_range(&context, context.ttbr1_pa, context.sapt_va, context.sapt_pa,
                            context.sapt_size, data_leaf);
    }
    // The topmost L3 backs early debug data and per-CPU copy windows.
    sptm_boot_preallocate_l3(&context, context.ttbr1_pa, high_l3_end - SZ_32M, high_l3_end);

    // Seed frames already live at handoff; XNU types the remaining RAM as it claims it.
    for (size_t frame = 0; frame < managed_pages; frame++)
        context.frame_table[frame * SPTM_FRAME_ENTRY_SIZE + 2] = sptm.ft.xnu_default;
    context.frame_priority =
        sptm_alloc_zero(&context.allocator, managed_pages, SPTM_CACHE_LINE_SIZE);
    sptm_boot_type_kernel_frames(&context);

    /* Initialize MTE tag storage for macOS 27+. */
    if (abi_27) {
        u64 tag_reg = 0;
        __asm__ volatile("mrs %0, S3_0_C11_C9_0" : "=r"(tag_reg));
        u64 tag_start = tag_reg & 0x3fffff00000ULL;
        u32 n_tag = context.dram_size >> 19;
        u64 tag_bytes = (u64)n_tag * SPTM_PAGE_SIZE;
        if (tag_start && n_tag) {
            sptm.tag_storage_start = tag_start;
            sptm.tag_storage_end = tag_start + tag_bytes;
            sptm.n_tag_storage_frames = n_tag;
            printf("HV: SPTM MTE tag storage: [0x%lx..0x%lx) (%u frames)\n",
                   tag_start, tag_start + tag_bytes, n_tag);
            memset((void *)tag_start, 0xff, tag_bytes);
            dc_civac_range((void *)tag_start, tag_bytes);
            sysop("dsb sy");
            sptm_boot_set_frame_range(&context, tag_start, tag_start + tag_bytes,
                                      sptm.ft.tag_storage);
        }
    }

    // INIT_STATE never sees these objects.
    sptm_boot_set_frame(&context, context.uat_global_root_pa, sptm.ft.xnu_iommu, 0, 0);
    sptm_boot_set_frame(&context, context.uat_global_state_pa, sptm.ft.xnu_iommu, 0, 0);
    for (u32 index = 0; index < sptm_boot.page_count; index++) {
        const struct sptm_boot_pt_page *page = &sptm_boot.pages[index];
        u8 type = page->pa == context.ttbr1_pa       ? sptm.ft.kernel_root
                  : (page->pa == context.ttbr0_pa || page->pa == context.empty_ttbr0_pa)
                                                     ? sptm.ft.user_root
                                                     : sptm.ft.page_table;
        sptm_boot_set_frame(&context, page->pa, type, page->level, sptm_boot_valid_count(page->pa));
    }

    for (u32 type = 0; type < 256; type++) {
        if (abi_27) {
            u8 kind = sptm_frame_kind(type);
            ((u8 *)frame_params_pa)[type * SPTM_FRAME_PARAM_SIZE + 1] = kind;
            if (kind == 3)
                write16(frame_params_pa + type * SPTM_FRAME_PARAM_SIZE + 4, 1);
        } else {
            // libsptm 26.6.2 interprets kind 2 as a table body and kind 5 as a data body.
            ((u8 *)frame_params_pa)[type * SPTM_FRAME_PARAM_SIZE + 1] =
                sptm_is_table_type(type) ? 2 : 5;
        }
    }

    // Recover stripped pt-attr globals from stable anchors, in XNU's ABI order:
    // 16K, 4K, 16K kernel, then 16K, 16K-36b, and 4K stage 2.
    u64 *pt_attrs = (void *)pt_attrs_pa;
    pt_attrs[0] = cons_ops + 0x338;
    pt_attrs[1] = cons_ops + 0x248;
    pt_attrs[2] = cons_ops + 0x2c0;
    pt_attrs[3] = page_shift_const - (abi_27 ? 0xd98 : 0xd18);
    pt_attrs[4] = page_shift_const - (abi_27 ? 0xd20 : 0xca0);
    pt_attrs[5] = page_shift_const - (abi_27 ? 0xca8 : 0xc28);

    // Put specific aliases before the catch-all physmap so overlaps resolve to them.
    struct sptm_boot_papt *papt = (void *)papt_ranges_pa;
    u32 papt_count = 0;
    papt[papt_count++] =
        (struct sptm_boot_papt){extradata_pa, extradata_va, extradata_size / SPTM_PAGE_SIZE, 0};
    papt[papt_count++] = (struct sptm_boot_papt){context.uat_l2_pa, context.uat_l2_va, 1, 0};
    if (context.sapt_pa && context.sapt_size) {
        papt[papt_count++] = (struct sptm_boot_papt){context.sapt_pa, context.sapt_va,
                                                     context.sapt_size / SPTM_PAGE_SIZE, 0};
    }
    papt[papt_count++] =
        (struct sptm_boot_papt){context.managed_start, context.physmap_base,
                                (context.managed_end - context.managed_start) / SPTM_PAGE_SIZE, 0};
    write32(papt_count_pa, papt_count);

    // Cold boot dereferences all three image slots; reuse XNU without SPTM/TXM symbols.
    write32(debug_header_pa, 0x47424544);
    write32(debug_header_pa + 4, 2);
    write32(debug_header_pa + 8, 3);
    write64(debug_header_pa + 0x10, xnu_text);
    write64(debug_header_pa + 0x18, xnu_text);
    write64(debug_header_pa + 0x20, xnu_text);

    cpu = cpus;
    ADT_FOREACH_CHILD(adt, cpu)
    sptm.hv_phys_ids[sptm_adt_integer(cpu, "cpu-id", 0)] = sptm_adt_integer(cpu, "reg", 0);
    for (u32 index = 0; index < SPTM_TXM_BOOT_CHANNELS; index++)
        write64(txm_stack_array_pa + index * sizeof(u64),
                sptm_boot_va(&context, txm_stacks_pa + index * SPTM_PAGE_SIZE));
    // TXM uses this zeroed policy page to disable monitor signing and enable developer mode.
    write64(txm_info_pa + 0x190, context.txm_info_va);
    write8(txm_info_pa + 0x318, 1);
    if (abi_27) {
        write64(txm_info_pa + 0x158, context.txm_info_va); /* CSConfiguration.systemPolicy (27.3) */
        write8(txm_info_pa + 0x2d8, 1); /* codeSigningDisabled */
        write8(txm_info_pa + 0x430, 1); /* address-space debug state */
    }

    // This boot-created global UAT state never passes through INIT_STATE.
    write8(context.uat_global_state_pa, uat_mode == 0 ? 2 : 8);
    write64(context.uat_global_state_pa + 8, 0xffffffff);
    write64(context.uat_global_state_pa + 0x10, context.uat_global_root_pa);
    write16(context.uat_global_state_pa + 0x18, 0xffff);
    write8(context.uat_global_state_pa + 0x1a, 2);
    // G15+ UAT exposes the firmware-shared L2 through top-level slot 2.
    write64(context.uat_global_root_pa + 2 * sizeof(u64), context.uat_l2_pa | SPTM_TABLE_DESC);

    // arm_init copies this one-shot cold-entry record before using its pointers.
    u8 *bootstrap = (void *)context.bootstrap_pa;
    write64((u64)bootstrap + 0x00,
            abi_27 ? 0xd00f000000000000ULL : sptm_boot_va(&context, context.scratch_pa));
    write64((u64)bootstrap + 0x08, context.physmap_base);
    write64((u64)bootstrap + 0x10, context.physmap_end);
    write64((u64)bootstrap + 0x18, aux_end);
    write64((u64)bootstrap + 0x30, sptm_boot_va(&context, txm_stack_array_pa));
    write32((u64)bootstrap + 0x38, cpu_count);
    write64((u64)bootstrap + 0x40, sptm_boot_va(&context, kernel_stacks_pa));
    write64((u64)bootstrap + 0x48,
            sptm_boot_va(&context, kernel_stacks_pa + SPTM_CPU_STACK_WINDOW_SIZE));
    write64((u64)bootstrap + 0x50, context.kernel_vmin);
    write64((u64)bootstrap + 0x58, context.kernel_vmax);
    write64((u64)bootstrap + 0x60, sptm_boot_va(&context, debug_header_pa));
    write32((u64)bootstrap + 0x68, sptm_adt_integer(defaults, "pmap-max-asids", 256));
    memcpy(bootstrap + 0x6c, "randseed", 8);
    const void *rand_seed = adt_getprop(adt, chosen, "random-seed", NULL);
    if (rand_seed)
        memcpy(bootstrap + 0x74, rand_seed, 256);
    write64((u64)bootstrap + 0x178, 0x108);
    write64((u64)bootstrap + 0x198, sptm_boot_va(&context, context.panic_state_pa));

    // The nested libsptm state becomes XNU's persistent SPTM client state.
    u64 libsptm = (u64)bootstrap + 0x1a0;
    write64(libsptm + 0x00, abi_27 ? 12 : 10);
    write64(libsptm + 0x08, sptm_boot_va(&context, papt_count_pa));
    write64(libsptm + 0x10, sptm_boot_va(&context, papt_ranges_pa));
    write64(libsptm + 0x18, context.managed_start);
    write64(libsptm + 0x20, context.managed_end);
    write64(libsptm + 0x28, context.physmap_base);
    write64(libsptm + 0x30, context.physmap_end);
    write64(libsptm + 0x38, context.ttbr1_pa);
    write64(libsptm + 0x40, sptm_boot_va(&context, context.frame_table_pa));
    write64(libsptm + 0x48, sptm_boot_va(&context, frame_params_pa));
    write64(libsptm + 0x50, sptm_boot_va(&context, pt_attrs_pa));
    if (abi_27 && sptm.tag_storage_start) {
        write64(libsptm + 0x70, sptm.tag_storage_start);
        write64(libsptm + 0x78, sptm.tag_storage_end);
    }
    write64(libsptm + 0x80, sptm_boot_va(&context, context.panic_state_pa + 8));
    write64(libsptm + 0x88, sptm_boot_va(&context, trace_buffer_pa));
    write64(libsptm + 0x90, sptm_boot_va(&context, dispatch_states_pa));
    write64(libsptm + 0x98, cpu_count);
    write64(libsptm + 0xa0, sptm_boot_va(&context, saved_states_pa));
    write64(libsptm + 0xa8, abi_27 ? 0x89 : 0x8);
    // Early boot and persistent libsptm state each need their own I/O-range copy.
    write64(libsptm + 0xc0, sptm_boot_va(&context, (u64)io_ranges));
    write64(libsptm + 0xc8, io_range_count);
    write64(libsptm + 0xd0, sptm_boot_va(&context, context.panic_state_pa + 12));
    write64(libsptm + 0xd8, sptm_boot_va(&context, event_counters_pa));
    if (abi_27) {
        write64(libsptm + 0xe0, context.dram_base);
        write64(libsptm + 0xe8, context.dram_base + context.dram_size);
        write64(libsptm + 0xf0, context.sapt_pa ? context.sapt_va : 0);
        write64(libsptm + 0xf8, sptm_boot_va(&context, version_str_pa));

        write32((u64)bootstrap + 0x2d8, sptm.n_tag_storage_frames);
        write64((u64)bootstrap + 0x2e0, sptm.tag_storage_start);
        write64((u64)bootstrap + 0x2f8, context.kernel_vmax);
        write64((u64)bootstrap + 0x330, sptm_boot_va(&context, hiber_meta_pa));
        write64((u64)bootstrap + 0x340, sptm_boot_va(&context, (u64)io_ranges));
        write32((u64)bootstrap + 0x348, io_range_count);
        write64((u64)bootstrap + 0x350, sptm_boot_va(&context, (u64)io_filters));
        write32((u64)bootstrap + 0x358, io_filter_count);
        write64((u64)bootstrap + 0x360, 0x10);
    } else {
        // With no AuxKC, XNU still needs this value to derive the kernelcache bounds.
        write64((u64)bootstrap + 0x2e8, context.kernel_vmax);
        write64((u64)bootstrap + 0x318, sptm_boot_va(&context, (u64)io_ranges));
        write32((u64)bootstrap + 0x320, io_range_count);
        write64((u64)bootstrap + 0x328, sptm_boot_va(&context, (u64)io_filters));
        write32((u64)bootstrap + 0x330, io_filter_count);
        write64((u64)bootstrap + 0x338, 0x10);
    }

    // Start with no panicking CPU/domain and the cold-boot dispatch states XNU expects.
    write16(context.panic_state_pa + 8, 0xffff);
    write32(context.panic_state_pa + 12, 0xff);
    if (!abi_27) {
        write32(dispatch_states_pa + 0xa30, 5);
        write32(dispatch_states_pa + 0xa60, 5);
    }

    msr(TTBR0_EL12, context.ttbr0_pa);
    msr(TTBR1_EL12, context.ttbr1_pa);
    msr(TCR_EL12, abi_27 ? SPTM_TCR_BOOT_27 : SPTM_TCR_BOOT_26);
    msr(MAIR_EL12, abi_27 ? SPTM_MAIR_BOOT_27 : SPTM_MAIR_BOOT_26);
    msr(AMAIR_EL12, 0);
    msr(CONTEXTIDR_EL12, 0);
    msr(VBAR_EL12, 0);
    msr(SCTLR_EL12, abi_27 ? SPTM_SCTLR_BOOT_27 : SPTM_SCTLR_BOOT_26);

    sptm.dram_base = context.dram_base;
    sptm.dram_size = context.dram_size;
    sptm.managed_start = context.managed_start;
    sptm.managed_end = context.managed_end;
    sptm.physmap_base = context.physmap_base;
    sptm.physmap_end = context.physmap_end;
    sptm.scratch_pa = context.scratch_pa;
    sptm.kernel_root = context.ttbr1_pa;
    sptm.empty_ttbr0_pa = context.empty_ttbr0_pa;
    sptm.max_cpus = cpu_count;
    sptm.frame_table_pa = context.frame_table_pa;
    sptm.bootstrap_pa = context.bootstrap_pa;
    sptm.bootargs_pa = bootargs_pa;
    sptm.panic_state_pa = context.panic_state_pa;
    sptm.txm_info_va = context.txm_info_va;
    sptm.enabled = true;

    sptm.uat_global_state = context.uat_global_state_pa;
    sptm.uat_gpu_contexts = sptm_adt_integer(sgx, "gpu-region-base", 0);
    sptm.uat_shared_l2_pa = context.uat_l2_pa;
    sptm.uat_shared_l2_va = context.uat_l2_va;
    sptm.uat_segment_limit = uat_segment_limit;
    sptm.uat_mapping_limit = uat_mapping_limit;
    sptm.uat_va_width = uat_va_width;
    sptm.uat_mode = uat_mode;
    sptm.uat_tlbi_at_retype = uat_tlbi_at_retype;
    sptm_uat_configure(context.uat_global_root_pa, sptm_adt_integer(sgx, "gfx-handoff-base", 0));
    sptm_init_platform(&context.allocator);

    /* Configure ExclaveCore / cL4 boot if CL4-* regions were populated in the guest ADT. */
    if (abi_27) {
        sptm_boot_setup_cl4(&context, memory_map, chosen, guest_adt, bootargs->devtree_size,
                            aux_end, frame_table_size, managed_pages, data_leaf);
    }

    sptm_boot.entry = context.kernel_entry;
    sptm_boot.bootargs_va = sptm_boot_va(&context, bootargs_pa);
    sptm_boot.bootstrap_va = sptm_boot_va(&context, context.bootstrap_pa);
    sptm_boot.ready = true;
    adt = firmware_adt;
    return context.panic_state_pa;
}

void sptm_boot_prepare_start(int cpu, void **entry, u64 regs[4], bool secondary)
{
    if (!sptm_boot.ready)
        return;

    if (sptm.cl4_enabled) {
        sptm_sk_init_cpu_boot(cpu, secondary, sptm_boot.entry, sptm_boot.bootargs_va,
                              sptm_boot.bootstrap_va);
        sptm_sk_prepare_start(entry, regs, secondary);
        return;
    }

    *entry = (void *)sptm_boot.entry;
    regs[0] = secondary;
    regs[1] = sptm_boot.bootargs_va;
    regs[2] = sptm_boot.bootstrap_va;
    regs[3] = 0;
}
