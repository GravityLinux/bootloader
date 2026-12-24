/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * 1:1 EFI Runtime Services table builder for ARM PSCI-via-EFI (efi=novamap).
 *
 * Implements the Linux EFI ARM PSCI handler table ABI proposed by Sven Peter
 * (Asahi Linux, m1n1 psci-via-efi / Linux RFC "efi-psci"):
 *   - LINUX_EFI_ARM_PSCI_HANDLER_TABLE_GUID (f9b47651-4674-4ed9-943b-5cead2109a8b)
 *   - EFI_RT_PROPERTIES_TABLE_GUID with runtime_services_supported = 0
 *   - 1:1 identity-mapped (virt_addr == phys_addr) runtime code, data, and
 *     MMIO descriptors so Graviton's C PSCI/S2R code runs directly in Linux's
 *     efi_mm without an assembly relocation trampoline.
 */

#include "efi_psci.h"
#include "adt.h"
#include "heapblock.h"
#include "libfdt/libfdt.h"
#include "memory.h"
#include "psci.h"
#include "s2r.h"
#include "string.h"
#include "tinf/tinf.h"
#include "utils.h"
#include "xnuboot.h"

extern char _base[];
extern char _data_start[];
extern char _end[];

/* UEFI 2.70 constants */
#define EFI_SYSTEM_TABLE_SIGNATURE 0x5453595320494249ULL /* "IBI SYST" */
#define EFI_2_70_SYSTEM_TABLE_REV  ((2U << 16) | 70U)
#define EFI_PAGE_SIZE              0x1000ULL
#define EFI_MMIO_ALIGN             0x10000ULL

#define EFI_RUNTIME_SERVICES_CODE 4U
#define EFI_RUNTIME_SERVICES_DATA 5U
#define EFI_CONVENTIONAL_MEMORY   7U
#define EFI_MEMORY_MAPPED_IO      11U

#define EFI_MEMORY_UC      0x0000000000000001ULL
#define EFI_MEMORY_WB      0x0000000000000008ULL
#define EFI_MEMORY_XP      0x0000000000004000ULL
#define EFI_MEMORY_RO      0x0000000000020000ULL
#define EFI_MEMORY_RUNTIME 0x8000000000000000ULL

#define PSCI_EFI_MAX_FN 32
#define EFI_MAX_MMAP    128
#define EFI_MAX_RANGES  64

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
    u32 reserved;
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
static struct efi_config_table efi_cfg_tables[2] ALIGNED(64);
static struct efi_rt_properties_table efi_rt_props ALIGNED(64);
static struct psci_efi_table psci_efi_tbl ALIGNED(64);
static struct efi_memory_desc efi_mmap[EFI_MAX_MMAP] ALIGNED(SZ_16K);
static size_t efi_mmap_count;
static bool efi_psci_active;

bool efi_psci_is_active(void)
{
    return efi_psci_active;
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

    /* 2. Add SoC-specific S2R MMIO ranges outside /arm-io (AMCC/MCC/SoC-NI/GFX) */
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

static int dt_publish_psci_efi(void *dt, bool is_uboot)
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

    if (is_uboot) {
        /* Hand off table addresses to U-Boot so it can publish the GUID into its EFI systab */
        if (fdt_setprop_u64(dt, chosen, "gravity,psci-efi-table", (u64)&psci_efi_tbl))
            return -1;
        if (fdt_setprop_u64(dt, chosen, "gravity,efi-system-table", (u64)&efi_systab))
            return -1;
        printf("EFI-PSCI: published U-Boot handoff table @ %p\n", &psci_efi_tbl);
        return 0;
    }

    /* Direct Linux kboot: publish standard FDT UEFI boot properties */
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

int efi_psci_prepare(void *dt, u64 dram_min, u64 dram_max, bool is_uboot)
{
    if (!s2r_supported())
        return 0;

    psci_init();

    /* Build PSCI EFI handler table */
    memset(&psci_efi_tbl, 0, sizeof(psci_efi_tbl));
    psci_efi_tbl.version = 0x00010000U; /* PSCI 1.0 */
    psci_efi_tbl.handler = psci_efi_call;
    for (u32 i = 0; i < PSCI_EFI_MAX_FN; i++)
        psci_efi_tbl.features[i] = (s32)psci_features(PSCI_0_2_FN_BASE + i);

    /* Build EFI_RT_PROPERTIES_TABLE (no runtime services -> 1:1 efi=novamap) */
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
    efi_systab.number_of_table_entries = ARRAY_SIZE(efi_cfg_tables);
    efi_systab.configuration_table = (u64)efi_cfg_tables;
    efi_systab.hdr.crc32 = tinf_crc32(&efi_systab, sizeof(efi_systab));

    /*
     * Runtime RAM spans that must stay resident and 1:1 mapped in efi_mm:
     *   1. Graviton code + rodata: [_base .. _data_start) (RX)
     *   2. Graviton data + bss + stacks: [_data_start .. _end) (RW)
     *   3. Resident heap (mmu_pt_L0, secondary stacks, malloc): [top_of_kdata .. heap_cur) (RW)
     *   4. ADT blob (read during warm-wake pcie_init / dapf_init_non_aon): [adt .. adt_end) (RW)
     */
    u64 code_start = ALIGN_DOWN((u64)_base, SZ_16K);
    u64 code_end = ALIGN_UP((u64)_data_start, SZ_16K);
    u64 data_start = code_end;
    u64 data_end = ALIGN_UP((u64)_end, SZ_16K);

    u64 heap_start = ALIGN_DOWN(cur_boot_args.top_of_kernel_data, SZ_16K);
    u64 heap_end = ALIGN_UP((u64)heapblock_alloc(0), SZ_16K);
    if (heap_start < data_end)
        heap_start = data_end;

    u64 adt_start = ALIGN_DOWN((u64)adt, SZ_16K);
    u64 adt_end = ALIGN_UP((u64)adt + cur_boot_args.devtree_size, SZ_16K);

    /* Reserve resident heap & ADT in FDT so Linux never overwrites mmu_pt_L0 or ADT */
    if (heap_end > heap_start && fdt_add_mem_rsv(dt, heap_start, heap_end - heap_start))
        return -1;
    if (adt_end > adt_start && fdt_add_mem_rsv(dt, adt_start, adt_end - adt_start))
        return -1;

    /* Collect non-overlapping runtime RAM spans for carving out of Conventional Memory */
    struct addr_range rt_ram[4];
    size_t rt_ram_n = 0;
    rt_ram[rt_ram_n++] = (struct addr_range){code_start, data_end};
    if (heap_end > heap_start)
        rt_ram[rt_ram_n++] = (struct addr_range){heap_start, heap_end};
    if (adt_end > adt_start)
        rt_ram[rt_ram_n++] = (struct addr_range){adt_start, adt_end};
    sort_and_merge_ranges(rt_ram, &rt_ram_n);

    /* Build EFI Memory Map */
    efi_mmap_count = 0;

    /* 1. Conventional memory = [dram_min .. dram_max) minus runtime RAM ranges */
    u64 cur = ALIGN_UP(dram_min, EFI_PAGE_SIZE);
    u64 lim = ALIGN_DOWN(dram_max, EFI_PAGE_SIZE);
    for (size_t i = 0; i < rt_ram_n; i++) {
        if (rt_ram[i].end <= cur || rt_ram[i].start >= lim)
            continue;
        if (rt_ram[i].start > cur)
            add_desc(EFI_CONVENTIONAL_MEMORY, cur, rt_ram[i].start - cur, EFI_MEMORY_WB);
        cur = max(cur, min(rt_ram[i].end, lim));
    }
    if (cur < lim)
        add_desc(EFI_CONVENTIONAL_MEMORY, cur, lim - cur, EFI_MEMORY_WB);

    /* 2. 1:1 Runtime Services Code & Data */
    add_desc(EFI_RUNTIME_SERVICES_CODE, code_start, code_end - code_start,
             EFI_MEMORY_WB | EFI_MEMORY_RO | EFI_MEMORY_RUNTIME);
    add_desc(EFI_RUNTIME_SERVICES_DATA, data_start, data_end - data_start,
             EFI_MEMORY_WB | EFI_MEMORY_XP | EFI_MEMORY_RUNTIME);
    if (heap_end > heap_start)
        add_desc(EFI_RUNTIME_SERVICES_DATA, heap_start, heap_end - heap_start,
                 EFI_MEMORY_WB | EFI_MEMORY_XP | EFI_MEMORY_RUNTIME);
    if (adt_end > adt_start && (adt_end <= code_start || adt_start >= heap_end))
        add_desc(EFI_RUNTIME_SERVICES_DATA, adt_start, adt_end - adt_start,
                 EFI_MEMORY_WB | EFI_MEMORY_XP | EFI_MEMORY_RUNTIME);

    /* 3. 1:1 Runtime MMIO (all /arm-io + SoC S2R extra ranges, merged & 64 KiB aligned) */
    struct addr_range mmio[EFI_MAX_RANGES];
    size_t mmio_n = collect_mmio_ranges(mmio, ARRAY_SIZE(mmio));
    for (size_t i = 0; i < mmio_n; i++) {
        add_desc(EFI_MEMORY_MAPPED_IO, mmio[i].start, mmio[i].end - mmio[i].start,
                 EFI_MEMORY_UC | EFI_MEMORY_RUNTIME);
    }

    dc_civac_range(&psci_efi_tbl, sizeof(psci_efi_tbl));
    dc_civac_range(&efi_rt_props, sizeof(efi_rt_props));
    dc_civac_range(efi_cfg_tables, sizeof(efi_cfg_tables));
    dc_civac_range(&efi_systab, sizeof(efi_systab));
    dc_civac_range(efi_mmap, efi_mmap_count * sizeof(struct efi_memory_desc));
    sysop("dsb sy");

    if (dt_publish_psci_efi(dt, is_uboot) < 0)
        return -1;

    efi_psci_active = true;
    return 0;
}
