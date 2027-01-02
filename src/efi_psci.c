/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * 1:1 EFI Runtime Services table builder for ARM PSCI-via-EFI (efi=novamap).
 *
 * Implements the Linux EFI ARM PSCI handler table ABI proposed by Sven Peter
 * (Asahi Linux, m1n1 psci-via-efi / Linux RFC "efi-psci"):
 *   - LINUX_EFI_ARM_PSCI_HANDLER_TABLE_GUID (f9b47651-4674-4ed9-943b-5cead2109a8b)
 *   - EFI_RT_PROPERTIES_TABLE_GUID with runtime_services_supported = 0
 *   - 1:1 identity-mapped (virt_addr == phys_addr) runtime code, data, and
 *     Device-nGnRnE MMIO descriptors (EFI_MEMORY_ISA_VALID | MAIR 0x00) so
 *     Graviton's C PSCI/S2R code runs directly in Linux's efi_mm without an
 *     assembly relocation trampoline.
 */

#include "efi_psci.h"
#include "adt.h"
#include "libfdt/libfdt.h"
#include "memory.h"
#include "psci.h"
#include "s2r.h"
#include "smp.h"
#include "string.h"
#include "tinf/tinf.h"
#include "utils.h"
#include "xnuboot.h"

extern char _base[];
extern char _data_start[];
extern char _end[];
extern u8 dummy_stack[];

/* UEFI 2.70 / 2.10 constants */
#define EFI_SYSTEM_TABLE_SIGNATURE     0x5453595320494249ULL /* "IBI SYST" */
#define EFI_RUNTIME_SERVICES_SIGNATURE 0x56524553544e5552ULL /* "RUNTSERV" */
#define EFI_2_70_SYSTEM_TABLE_REV      ((2U << 16) | 70U)
#define EFI_INVALID_TABLE_ADDR         (~0ULL)
#define EFI_PAGE_SIZE                  0x1000ULL
#define EFI_MMIO_ALIGN                 0x10000ULL

#define EFI_RUNTIME_SERVICES_CODE 5U
#define EFI_RUNTIME_SERVICES_DATA 6U
#define EFI_CONVENTIONAL_MEMORY   7U
#define EFI_MEMORY_MAPPED_IO      11U

#define EFI_MEMORY_UC        0x0000000000000001ULL
#define EFI_MEMORY_WB        0x0000000000000008ULL
#define EFI_MEMORY_XP        0x0000000000004000ULL
#define EFI_MEMORY_RO        0x0000000000020000ULL
#define EFI_MEMORY_ISA_VALID 0x4000000000000000ULL /* BIT(62): ISA MAIR in bits [59:44] */
#define EFI_MEMORY_RUNTIME   0x8000000000000000ULL

#define PSCI_EFI_MAX_FN 32
#define EFI_MAX_MMAP    256
#define EFI_MAX_RANGES  128

struct efi_table_header {
    u64 signature;
    u32 revision;
    u32 header_size;
    u32 crc32;
    u32 reserved;
};

struct efi_config_table {
    u8 vendor_guid[16];
    u64 vendor_table;
};

struct efi_runtime_services {
    struct efi_table_header hdr;
    u64 get_time;
    u64 set_time;
    u64 get_wakeup_time;
    u64 set_wakeup_time;
    u64 set_virtual_address_map;
    u64 convert_pointer;
    u64 get_variable;
    u64 get_next_variable;
    u64 set_variable;
    u64 get_next_high_mono_count;
    u64 reset_system;
    u64 update_capsule;
    u64 query_capsule_caps;
    u64 query_variable_info;
};

struct efi_system_table {
    struct efi_table_header hdr;
    u64 firmware_vendor;
    u32 firmware_revision;
    u32 _pad0;
    u64 console_in_handle;
    u64 con_in;
    u64 console_out_handle;
    u64 con_out;
    u64 standard_error_handle;
    u64 std_err;
    u64 runtime_services;
    u64 boot_services;
    u64 number_of_table_entries;
    u64 configuration_table;
};

struct efi_rt_properties_table {
    u16 version;
    u16 length;
    u32 runtime_services_supported;
};

struct psci_efi_table {
    u32 version;
    u32 num_features;
    u64 (*handler)(u64 fid, u64 arg0, u64 arg1, u64 arg2);
    s32 features[PSCI_EFI_MAX_FN];
};

struct efi_memory_desc {
    u32 type;
    u32 pad;
    u64 phys_addr;
    u64 virt_addr;
    u64 num_pages;
    u64 attribute;
};

struct addr_range {
    u64 start;
    u64 end;
};

/* f9b47651-4674-4ed9-943b-5cead2109a8b */
static const u8 guid_linux_arm_psci_table[16] = {
    0x51, 0x76, 0xb4, 0xf9, 0x74, 0x46, 0xd9, 0x4e,
    0x94, 0x3b, 0x5c, 0xea, 0xd2, 0x10, 0x9a, 0x8b,
};

/* eb66918a-7eef-402a-842e-931d21c38ae9 */
static const u8 guid_efi_rt_properties[16] = {
    0x8a, 0x91, 0x66, 0xeb, 0xef, 0x7e, 0x2a, 0x40,
    0x84, 0x2e, 0x93, 0x1d, 0x21, 0xc3, 0x8a, 0xe9,
};

static const u16 efi_vendor_name[] = {
    'G', 'r', 'a', 'v', 'i', 't', 'o', 'n', 0,
};

/* Static runtime tables live inside _data_start.._end (1:1 EFI_RUNTIME_SERVICES_DATA) */
static struct efi_system_table efi_systab ALIGNED(64);
static struct efi_runtime_services efi_rt_services ALIGNED(64);
static struct efi_config_table efi_cfg_tables[2] ALIGNED(64);
static struct efi_rt_properties_table efi_rt_props ALIGNED(64);
static struct psci_efi_table psci_efi_tbl ALIGNED(64);
static struct efi_memory_desc efi_mmap[EFI_MAX_MMAP] ALIGNED(SZ_16K);
static size_t efi_mmap_count;
static bool efi_psci_active;

bool efi_psci_supported(void)
{
    return in_el2();
}

bool efi_psci_is_active(void)
{
    return efi_psci_active;
}

void efi_psci_activate(void)
{
    efi_psci_active = true;
    dc_civac_range(&efi_psci_active, sizeof(efi_psci_active));
    sysop("dsb sy");
}

static void sort_and_merge_ranges(struct addr_range *r, size_t *count)
{
    size_t n = *count;
    if (n <= 1)
        return;

    for (size_t i = 0; i < n; i++) {
        for (size_t j = i + 1; j < n; j++) {
            if (r[j].start < r[i].start) {
                struct addr_range tmp = r[i];
                r[i] = r[j];
                r[j] = tmp;
            }
        }
    }

    size_t out = 0;
    for (size_t i = 0; i < n; i++) {
        if (r[i].end <= r[i].start)
            continue;
        if (out > 0 && r[i].start <= r[out - 1].end) {
            if (r[i].end > r[out - 1].end)
                r[out - 1].end = r[i].end;
        } else {
            r[out++] = r[i];
        }
    }
    *count = out;
}

static bool add_desc(u32 type, u64 phys, u64 size, u64 attr)
{
    if (!size || efi_mmap_count >= EFI_MAX_MMAP)
        return false;

    u64 start = ALIGN_DOWN(phys, EFI_PAGE_SIZE);
    u64 end = ALIGN_UP(phys + size, EFI_PAGE_SIZE);
    if (end <= start)
        return false;

    struct efi_memory_desc *d = &efi_mmap[efi_mmap_count++];
    d->type = type;
    d->pad = 0;
    d->phys_addr = start;
    d->virt_addr = (attr & EFI_MEMORY_RUNTIME) ? start : 0ULL;
    d->num_pages = (end - start) / EFI_PAGE_SIZE;
    d->attribute = attr;
    return true;
}

static size_t collect_mmio_ranges(struct addr_range *out, size_t cap)
{
    size_t n = 0;

    /* 1. Collect all /arm-io ranges from ADT */
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io >= 0) {
        u32 child_ac = 2, child_sc = 1, parent_ac = 2;
        (void)ADT_GETPROP(adt, arm_io, "#address-cells", &child_ac);
        (void)ADT_GETPROP(adt, arm_io, "#size-cells", &child_sc);
        (void)ADT_GETPROP(adt, 0, "#address-cells", &parent_ac);

        u32 len = 0;
        const u32 *ranges = adt_getprop(adt, arm_io, "ranges", &len);
        u32 stride = child_ac + parent_ac + child_sc;
        if (ranges && stride > 0) {
            u32 entries = (len / 4U) / stride;
            for (u32 i = 0; i < entries && n < cap; i++) {
                const u32 *e = &ranges[i * stride];
                u64 paddr = 0, sz = 0;
                for (u32 c = 0; c < parent_ac; c++)
                    paddr |= ((u64)e[child_ac + c]) << (32U * c);
                for (u32 c = 0; c < child_sc; c++)
                    sz |= ((u64)e[child_ac + parent_ac + c]) << (32U * c);
                if (!sz)
                    continue;
                out[n].start = ALIGN_DOWN(paddr, EFI_MMIO_ALIGN);
                out[n].end = ALIGN_UP(paddr + sz, EFI_MMIO_ALIGN);
                n++;
            }
        }
    }

    /* 2. Add SoC-specific S2R MMIO ranges outside /arm-io (e.g. GPX PMGR) */
    const struct s2r_mmio_range *extra = NULL;
    size_t extra_n = s2r_get_extra_mmio(&extra);
    for (size_t i = 0; i < extra_n && n < cap; i++) {
        if (!extra[i].size)
            continue;
        out[n].start = ALIGN_DOWN(extra[i].base, EFI_MMIO_ALIGN);
        out[n].end = ALIGN_UP(extra[i].base + extra[i].size, EFI_MMIO_ALIGN);
        n++;
    }

    sort_and_merge_ranges(out, &n);
    return n;
}

static size_t collect_fdt_memory_ranges(void *dt, struct addr_range *out, size_t cap)
{
    size_t n = 0;
    int mem_node = fdt_path_offset(dt, "/memory");
    if (mem_node >= 0) {
        int len = 0;
        const fdt64_t *reg = fdt_getprop(dt, mem_node, "reg", &len);
        if (reg && len >= 16) {
            size_t pairs = (size_t)len / 16U;
            for (size_t i = 0; i < pairs && n < cap; i++) {
                u64 base = fdt64_to_cpu(reg[i * 2]);
                u64 size = fdt64_to_cpu(reg[i * 2 + 1]);
                if (!size)
                    continue;
                out[n].start = ALIGN_UP(base, EFI_PAGE_SIZE);
                out[n].end = ALIGN_DOWN(base + size, EFI_PAGE_SIZE);
                if (out[n].end > out[n].start)
                    n++;
            }
        }
    }

    if (!n && cap) {
        u64 start = ALIGN_UP(cur_boot_args.phys_base, EFI_PAGE_SIZE);
        u64 end = ALIGN_DOWN(cur_boot_args.phys_base + cur_boot_args.mem_size, EFI_PAGE_SIZE);
        if (end > start) {
            out[0].start = start;
            out[0].end = end;
            n = 1;
        }
    }

    sort_and_merge_ranges(out, &n);
    return n;
}

static int fdt_append_bootarg(void *dt, int chosen, const char *arg)
{
    int oldlen = 0;
    const char *old = fdt_getprop(dt, chosen, "bootargs", &oldlen);
    if (old && oldlen > 0 && strstr(old, arg))
        return 0;

    size_t arglen = strlen(arg);
    bool need_space = (old && oldlen > 1);
    int newlen = (old && oldlen > 0 ? oldlen : 1) + (need_space ? 1 : 0) + (int)arglen;
    void *dst = NULL;

    if (fdt_setprop_placeholder(dt, chosen, "bootargs", newlen, &dst))
        return -1;

    char *p = (char *)dst + (old && oldlen > 0 ? oldlen - 1 : 0);
    if (need_space)
        *p++ = ' ';
    memcpy(p, arg, arglen + 1);
    return 0;
}

static int dt_publish_psci_efi(void *dt)
{
    int root = fdt_path_offset(dt, "/");
    if (root < 0)
        return -1;

    /* Configure /psci node for PSCI 1.0 over EFI */
    int psci_node = fdt_path_offset(dt, "/psci");
    if (psci_node < 0) {
        psci_node = fdt_add_subnode(dt, root, "psci");
        if (psci_node < 0)
            return -1;
    }

    static const char compat[] = "arm,psci-1.0\0arm,psci-0.2";
    if (fdt_setprop(dt, psci_node, "compatible", compat, sizeof(compat)))
        return -1;
    if (fdt_setprop_string(dt, psci_node, "method", "efi"))
        return -1;

    /* Switch /cpus/cpu@* enable-method to "psci" and drop spin-table release addr */
    int cpus = fdt_path_offset(dt, "/cpus");
    if (cpus >= 0) {
        int node;
        fdt_for_each_subnode(node, dt, cpus)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            if (!name || strncmp(name, "cpu@", 4) != 0)
                continue;
            if (fdt_setprop_string(dt, node, "enable-method", "psci"))
                return -1;
            fdt_delprop(dt, node, "cpu-release-addr");
        }
    }

    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;

    /* Ensure 1:1 efi_mm mapping (no SetVirtualAddressMap pointer rewriting needed) */
    if (fdt_append_bootarg(dt, chosen, "efi=novamap"))
        return -1;

    /*
     * Publish standard FDT UEFI boot properties. Direct Linux kboot consumes
     * these directly; U-Boot imports the EFI_MEMORY_RUNTIME descriptors and
     * LINUX_EFI_ARM_PSCI_HANDLER_TABLE_GUID into its own EFI system table.
     */
    if (fdt_setprop_u64(dt, chosen, "linux,uefi-system-table", (u64)&efi_systab))
        return -1;
    if (fdt_setprop_u64(dt, chosen, "linux,uefi-mmap-start", (u64)efi_mmap))
        return -1;
    if (fdt_setprop_u32(dt, chosen, "linux,uefi-mmap-size",
                        (u32)(efi_mmap_count * sizeof(struct efi_memory_desc))))
        return -1;
    if (fdt_setprop_u32(dt, chosen, "linux,uefi-mmap-desc-size", sizeof(struct efi_memory_desc)))
        return -1;
    if (fdt_setprop_u32(dt, chosen, "linux,uefi-mmap-desc-ver", 1U))
        return -1;

    printf("EFI-PSCI: systab=%p psci_tbl=%p mmap=%p (%zu descs)\n", &efi_systab, &psci_efi_tbl,
           efi_mmap, efi_mmap_count);
    return 0;
}

int efi_psci_prepare(void *dt)
{
    if (!efi_psci_supported())
        return 0;

    psci_init();

    /* Build PSCI EFI handler table (Sven Peter's struct efi_psci_table ABI) */
    memset(&psci_efi_tbl, 0, sizeof(psci_efi_tbl));
    psci_efi_tbl.version = 0x00010000U; /* PSCI 1.0 */
    psci_efi_tbl.num_features = PSCI_EFI_MAX_FN;
    psci_efi_tbl.handler = psci_efi_call;
    for (u32 i = 0; i < PSCI_EFI_MAX_FN; i++)
        psci_efi_tbl.features[i] = (s32)psci_features(PSCI_0_2_FN_BASE + i);

    /* Build stub EFI_RUNTIME_SERVICES table (all services disabled via RT_PROPERTIES) */
    memset(&efi_rt_services, 0, sizeof(efi_rt_services));
    efi_rt_services.hdr.signature = EFI_RUNTIME_SERVICES_SIGNATURE;
    efi_rt_services.hdr.revision = EFI_2_70_SYSTEM_TABLE_REV;
    efi_rt_services.hdr.header_size = sizeof(efi_rt_services);
    efi_rt_services.get_time = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.set_time = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.get_wakeup_time = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.set_wakeup_time = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.set_virtual_address_map = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.convert_pointer = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.get_variable = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.get_next_variable = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.set_variable = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.get_next_high_mono_count = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.reset_system = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.update_capsule = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.query_capsule_caps = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.query_variable_info = EFI_INVALID_TABLE_ADDR;
    efi_rt_services.hdr.crc32 = tinf_crc32(&efi_rt_services, sizeof(efi_rt_services));

    /* Build EFI_RT_PROPERTIES_TABLE (no standard RT services -> 1:1 efi=novamap) */
    efi_rt_props.version = 1;
    efi_rt_props.length = sizeof(efi_rt_props);
    efi_rt_props.runtime_services_supported = 0;

    /* Build Configuration Table */
    memcpy(efi_cfg_tables[0].vendor_guid, guid_linux_arm_psci_table, 16);
    efi_cfg_tables[0].vendor_table = (u64)&psci_efi_tbl;
    memcpy(efi_cfg_tables[1].vendor_guid, guid_efi_rt_properties, 16);
    efi_cfg_tables[1].vendor_table = (u64)&efi_rt_props;

    /* Build UEFI 2.70 System Table */
    memset(&efi_systab, 0, sizeof(efi_systab));
    efi_systab.hdr.signature = EFI_SYSTEM_TABLE_SIGNATURE;
    efi_systab.hdr.revision = EFI_2_70_SYSTEM_TABLE_REV;
    efi_systab.hdr.header_size = sizeof(efi_systab);
    efi_systab.hdr.crc32 = 0;
    efi_systab.firmware_vendor = (u64)efi_vendor_name;
    efi_systab.firmware_revision = 1;
    efi_systab.runtime_services = (u64)&efi_rt_services;
    efi_systab.number_of_table_entries = ARRAY_SIZE(efi_cfg_tables);
    efi_systab.configuration_table = (u64)efi_cfg_tables;
    efi_systab.hdr.crc32 = tinf_crc32(&efi_systab, sizeof(efi_systab));

    /*
     * Collect exact runtime RAM spans that must stay resident and 1:1 mapped:
     *   1. Graviton code + rodata: [_base .. _data_start) (RX)
     *   2. Graviton data + bss + stacks: [_data_start .. _end) (RW)
     *   3. ADT blob (read during warm-wake aic/pcie/dapf/clk init): [adt .. adt_end) (RW)
     *   4. Secondary CPU stacks (used during CPU_ON relaunch): secondary_stacks[] (RW)
     *   5. Contiguous MMU page-table pool prefix (used by mmu_resume_primary) (RW)
     */
    u64 code_start = ALIGN_DOWN((u64)_base, SZ_16K);
    u64 code_end = ALIGN_UP((u64)_data_start, SZ_16K);
    u64 data_start = code_end;
    u64 data_end = ALIGN_UP((u64)_end, SZ_16K);

    struct addr_range rt_data[EFI_MAX_RANGES];
    size_t rt_data_n = 0;
    rt_data[rt_data_n++] = (struct addr_range){data_start, data_end};

    u64 adt_start = ALIGN_DOWN((u64)adt, SZ_16K);
    u64 adt_end = ALIGN_UP((u64)adt + cur_boot_args.devtree_size, SZ_16K);
    if (adt_end > adt_start && rt_data_n < ARRAY_SIZE(rt_data))
        rt_data[rt_data_n++] = (struct addr_range){adt_start, adt_end};

    for (int i = 0; i < MAX_CPUS && rt_data_n < ARRAY_SIZE(rt_data); i++) {
        if (!secondary_stacks[i] || secondary_stacks[i] == dummy_stack)
            continue;
        u64 s = ALIGN_DOWN((u64)secondary_stacks[i], SZ_16K);
        u64 e = ALIGN_UP((u64)secondary_stacks[i] + SECONDARY_STACK_SIZE, SZ_16K);
        if (e > s)
            rt_data[rt_data_n++] = (struct addr_range){s, e};
    }

    u64 pt_start = 0, pt_size = 0;
    if (mmu_get_pagetable_range(&pt_start, &pt_size) && rt_data_n < ARRAY_SIZE(rt_data)) {
        rt_data[rt_data_n++] =
            (struct addr_range){ALIGN_DOWN(pt_start, SZ_16K), ALIGN_UP(pt_start + pt_size, SZ_16K)};
    }

    sort_and_merge_ranges(rt_data, &rt_data_n);

    /*
     * Coalesce adjacent runtime data spans separated only by a 16 KiB dlmalloc
     * alignment gap (consecutive memalign(16K, ...) secondary stacks) so
     * the EFI memory map stays compact without swallowing larger allocations.
     */
    size_t coalesced = 0;
    for (size_t i = 0; i < rt_data_n; i++) {
        if (coalesced > 0 && rt_data[i].start <= rt_data[coalesced - 1].end + SZ_16K) {
            if (rt_data[i].end > rt_data[coalesced - 1].end)
                rt_data[coalesced - 1].end = rt_data[i].end;
        } else {
            rt_data[coalesced++] = rt_data[i];
        }
    }
    rt_data_n = coalesced;

    /* Combine code + merged data spans for carving Conventional Memory & FDT reserves */
    struct addr_range rt_all[EFI_MAX_RANGES];
    size_t rt_all_n = 0;
    rt_all[rt_all_n++] = (struct addr_range){code_start, code_end};
    for (size_t i = 0; i < rt_data_n && rt_all_n < ARRAY_SIZE(rt_all); i++)
        rt_all[rt_all_n++] = rt_data[i];
    sort_and_merge_ranges(rt_all, &rt_all_n);

    /* Reserve all runtime RAM spans in FDT so U-Boot LMB & Linux never overwrite them */
    for (size_t i = 0; i < rt_all_n; i++) {
        if (fdt_add_mem_rsv(dt, rt_all[i].start, rt_all[i].end - rt_all[i].start))
            return -1;
    }

    /* Build EFI Memory Map */
    efi_mmap_count = 0;

    /* 1. Conventional memory = FDT /memory spans minus runtime RAM spans */
    struct addr_range mem_spans[16];
    size_t mem_n = collect_fdt_memory_ranges(dt, mem_spans, ARRAY_SIZE(mem_spans));
    for (size_t m = 0; m < mem_n; m++) {
        u64 cur = mem_spans[m].start;
        u64 lim = mem_spans[m].end;
        for (size_t i = 0; i < rt_all_n; i++) {
            if (rt_all[i].end <= cur || rt_all[i].start >= lim)
                continue;
            if (rt_all[i].start > cur)
                add_desc(EFI_CONVENTIONAL_MEMORY, cur, rt_all[i].start - cur, EFI_MEMORY_WB);
            cur = max(cur, min(rt_all[i].end, lim));
        }
        if (cur < lim)
            add_desc(EFI_CONVENTIONAL_MEMORY, cur, lim - cur, EFI_MEMORY_WB);
    }

    /* 2. 1:1 Runtime Services Code & Data */
    add_desc(EFI_RUNTIME_SERVICES_CODE, code_start, code_end - code_start,
             EFI_MEMORY_WB | EFI_MEMORY_RO | EFI_MEMORY_RUNTIME);
    for (size_t i = 0; i < rt_data_n; i++) {
        add_desc(EFI_RUNTIME_SERVICES_DATA, rt_data[i].start, rt_data[i].end - rt_data[i].start,
                 EFI_MEMORY_WB | EFI_MEMORY_XP | EFI_MEMORY_RUNTIME);
    }

    /*
     * 3. 1:1 Runtime MMIO (all /arm-io + SoC S2R extra ranges, 64 KiB aligned).
     * Set EFI_MEMORY_ISA_VALID with MAIR attribute 0x00 (Device-nGnRnE) so
     * Linux maps Apple Silicon MMIO as nGnRnE rather than nGnRE.
     */
    struct addr_range mmio[EFI_MAX_RANGES];
    size_t mmio_n = collect_mmio_ranges(mmio, ARRAY_SIZE(mmio));
    for (size_t i = 0; i < mmio_n; i++) {
        add_desc(EFI_MEMORY_MAPPED_IO, mmio[i].start, mmio[i].end - mmio[i].start,
                 EFI_MEMORY_UC | EFI_MEMORY_ISA_VALID | EFI_MEMORY_RUNTIME);
    }

    dc_civac_range(&psci_efi_tbl, sizeof(psci_efi_tbl));
    dc_civac_range(&efi_rt_services, sizeof(efi_rt_services));
    dc_civac_range(&efi_rt_props, sizeof(efi_rt_props));
    dc_civac_range(efi_cfg_tables, sizeof(efi_cfg_tables));
    dc_civac_range(&efi_systab, sizeof(efi_systab));
    dc_civac_range(efi_mmap, efi_mmap_count * sizeof(struct efi_memory_desc));
    sysop("dsb sy");

    if (dt_publish_psci_efi(dt) < 0)
        return -1;

    return 0;
}
