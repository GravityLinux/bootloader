/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "adt.h"
#include "firmware.h"
#include "isp.h"
#include "soc.h"
#include "utils.h"

static bool isp_initialized = false;
static u64 heap_phys, heap_iova, heap_size, heap_top;

int isp_get_heap(u64 *phys, u64 *iova, u64 *size)
{
    if (!isp_initialized)
        return -1;

    *phys = heap_phys;
    *iova = heap_iova | isp_iova_base();
    *size = heap_size;
    return 0;
}

u64 isp_iova_base(void)
{
    switch (chip_id) {
        case 0x6020 ... 0x6fff:
        case T8122:
        case T8132:
        case T8140:
        case T8142:
            return 0x10000000000;
        default:
            return 0;
    }
}

int isp_init(void)
{
    int isp_node = adt_path_offset(adt, "/arm-io/isp");
    int node = adt_path_offset(adt, "/arm-io/dart-isp");
    if (node < 0 || isp_node < 0) {
        isp_node = adt_path_offset(adt, "/arm-io/isp0");
        node = adt_path_offset(adt, "/arm-io/dart-isp0");
    }
    if (node < 0 || isp_node < 0)
        return 0;

    switch (chip_id) {
        case T8103:
        case T8112:
            switch (os_firmware.version) {
                case V12_3 ... V12_4:
                    heap_top = 0x1800000;
                    break;
                case V13_5:
                    heap_top = 0x1000000;
                    break;
                default:
                    printf("isp: unsupported firmware\n");
                    return -1;
            }
            break;
        case T6000 ... T6002:
            switch (os_firmware.version) {
                case V12_3:
                    heap_top = 0xe00000;
                    break;
                case V13_5:
                case V13_6_1:
                    heap_top = 0xf00000;
                    break;
                default:
                    printf("isp: unsupported firmware\n");
                    return -1;
            }
            break;
        case T6020 ... T6022:
            switch (os_firmware.version) {
                case V13_5:
                case V13_6_1:
                    heap_top = 0xf00000;
                    break;
                default:
                    printf("isp: unsupported firmware\n");
                    return -1;
            }
            break;
        case T6030 ... T6034:
        case T8122:
            switch (os_firmware.version) {
                case V14_7:
                    heap_top = 0x1000000;
                    break;
                default:
                    printf("isp: unsupported firmware\n");
                    return -1;
            }
            break;
        case T8132:
        case T6040 ... T6041:
            heap_top = 0x2000000;
            break;
        case T8140:
            heap_top = 0x2200000;
            break;
        case T8142:
            heap_top = 0x1700000;
            break;
        default:
            printf("isp: Unsupported SoC\n");
            return -1;
    }

    const struct adt_segment_ranges *seg;
    u32 segments_len;

    seg = adt_getprop(adt, isp_node, "segment-ranges", &segments_len);
    if (!seg || segments_len < 2 * sizeof(*seg) || segments_len % sizeof(*seg)) {
        printf("isp: bad segment-ranges\n");
        return -1;
    }
    unsigned int count = segments_len / sizeof(*seg);

    heap_iova = 0;
    for (unsigned int i = 0; i < count; i++) {
        if (seg[i].iova == UINT64_MAX || seg[i].size > UINT64_MAX - seg[i].iova)
            continue;
        heap_iova = max(heap_iova, seg[i].iova + seg[i].size);
    }
    if (heap_iova >= heap_top) {
        printf("isp: firmware segments end above the heap top\n");
        return -1;
    }
    heap_size = heap_top - heap_iova;
    heap_phys = top_of_memory_alloc(heap_size);

    printf("isp: Code: 0x%lx..0x%lx (0x%x @ 0x%lx)\n", seg[0].iova, seg[0].iova + seg[0].size,
           seg[0].size, seg[0].phys);
    printf("isp: Data: 0x%lx..0x%lx (0x%x @ 0x%lx)\n", seg[1].iova, seg[1].iova + seg[1].size,
           seg[1].size, seg[1].phys);
    printf("isp: Heap: 0x%lx..0x%lx (0x%lx @ 0x%lx)\n", heap_iova, heap_top, heap_size, heap_phys);

    isp_initialized = true;
    return 0;
}
