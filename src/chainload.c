/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "../build/build_cfg.h"

#include "chainload.h"
#include "adt.h"
#include "chickens.h"
#include "cpu_regs.h"
#include "kboot.h"
#include "malloc.h"
#include "memory.h"
#include "nvme.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

#ifdef CHAINLOADING
struct chainload_ab_info {
    u8 active;
    u8 slot;
    u8 confirmed;
    u8 tries_left;
    u8 rolled_back;
    u8 _reserved[3];
    char part_uuid[37];
};

int rust_load_image_ab(const char *spec, const char *ab_state_spec, void **image, size_t *size,
                       struct chainload_ab_info *ab_info);
#endif

extern u8 _chainload_stub_start[];
extern u8 _chainload_stub_end[];

int chainload_image(void *image, size_t size, char **vars, size_t var_cnt)
{
    u64 new_base = (u64)_base;
    size_t image_size = size;

    printf("chainload: Preparing image...\n");

    // Graviton variables
    for (size_t i = 0; i < var_cnt; i++)
        image_size += strlen(vars[i]) + 1;

    // pad to end payload
    image_size += 4;
    image_size = ALIGN_UP(image_size, SZ_16K);

    int anode = adt_path_offset(adt, "/chosen/memory-map");
    if (anode < 0) {
        printf("chainload: /chosen/memory-map not found\n");
        return -1;
    }
    u64 sepfw[2];
    if (ADT_GETPROP_ARRAY(adt, anode, "SEPFW", sepfw) < 0) {
        printf("chainload: Failed to find SEPFW\n");
        return -1;
    }

    u64 ctxr_start = 0, ctxr_end = 0;
    bool ctxr_locked = kboot_ctxr_d_range(&ctxr_start, &ctxr_end);

    // SEPFW: keep outside CTXR-D when locked so restricted-exec-pool never overlaps it.
    size_t sepfw_off = 0;
    if (!ctxr_locked) {
        sepfw_off = image_size;
        image_size += sepfw[1];
        image_size = ALIGN_UP(image_size, SZ_16K);
    }

    // Bootargs
    size_t bootargs_off = image_size;
    const size_t bootargs_size = SZ_16K;
    image_size += bootargs_size;

    printf("chainload: Total image size: 0x%lx\n", image_size);

    size_t stub_size = _chainload_stub_end - _chainload_stub_start;

    void *new_image = malloc(image_size + stub_size);

    // Copy Graviton
    memcpy(new_image, image, size);

    // Add vars
    u8 *p = new_image + size;
    for (size_t i = 0; i < var_cnt; i++) {
        size_t len = strlen(vars[i]);

        memcpy(p, vars[i], len);
        p[len] = '\n';
        p += len + 1;
    }

    // Add end padding
    memset(p, 0, 4);

    // Copy SEPFW and adjust ADT SEPFW address
    if (ctxr_locked) {
        u64 sepfw_dst = top_of_memory_alloc(sepfw[1]);
        memcpy((void *)sepfw_dst, (void *)sepfw[0], sepfw[1]);
        dc_civac_range((void *)sepfw_dst, sepfw[1]);
        sepfw[0] = sepfw_dst;
    } else {
        memcpy(new_image + sepfw_off, (void *)sepfw[0], sepfw[1]);
        sepfw[0] = new_base + sepfw_off;
    }

    if (adt_setprop(adt, anode, "SEPFW", &sepfw, sizeof(sepfw)) < 0) {
        printf("chainload: Failed to set SEPFW prop\n");
        free(new_image);
        return -1;
    }

    // Copy bootargs
    struct boot_args *new_boot_args = new_image + bootargs_off;
    *new_boot_args = cur_boot_args;
    // Keep the next heap above both the inherited reservation and the loaded image.
    new_boot_args->top_of_kernel_data = max(cur_boot_args.top_of_kernel_data, new_base + image_size);

    /* The copy stub reads these buffers after the MMU and caches are disabled. */
    dc_civac_range(new_image, image_size);
    dc_civac_range(adt, cur_boot_args.devtree_size);

    // Copy chainload stub
    void *stub = new_image + image_size;
    if (ctxr_locked) {
        u64 min_stub = max(ctxr_start, max((u64)_end, new_base + image_size));
        u64 stub_addr = ALIGN_DOWN(ctxr_end - stub_size, 64);

        if (ctxr_end <= ctxr_start || ctxr_end < stub_size || stub_addr < min_stub) {
            printf("chainload: CTXR-D range 0x%lx..0x%lx has no room for copy stub "
                   "(min=0x%lx)\n",
                   ctxr_start, ctxr_end, min_stub);
            free(new_image);
            return -1;
        }

        stub = (void *)stub_addr;
        printf("chainload: Placing copy stub at %p inside CTXR-D 0x%lx..0x%lx\n", stub,
               ctxr_start, ctxr_end);
    }
    memcpy(stub, _chainload_stub_start, stub_size);
    dc_civac_range(stub, stub_size);
    ic_ivau_range(stub, stub_size);

    // Set up next stage
    next_stage.entry = stub;
    next_stage.args[0] = new_base + bootargs_off;
    next_stage.args[1] = (u64)new_image;
    next_stage.args[2] = new_base;
    next_stage.args[3] = image_size;
    next_stage.args[4] = new_base + 0x800; // Graviton entrypoint
    next_stage.restore_logo = false;

    return 0;
}

#ifdef CHAINLOADING

int chainload_load(const char *spec, const char *ab_state_spec, char **vars, size_t var_cnt)
{
    void *image;
    size_t size;
    struct chainload_ab_info ab_info = {0};
    int ret;

    if (!nvme_init()) {
        printf("chainload: NVME init failed\n");
        return -1;
    }

    ret = rust_load_image_ab(spec, ab_state_spec, &image, &size, &ab_info);
    nvme_shutdown();
    if (ret < 0)
        return ret;

    if (!ab_info.active)
        return chainload_image(image, size, vars, var_cnt);

    char var_slot[48];
    char var_confirmed[48];
    char var_tries[48];
    char var_partuuid[96];
    char var_rollback[48];

    snprintf(var_slot, sizeof(var_slot), "chosen.gravity,boot-slot=%s", ab_info.slot ? "b" : "a");
    snprintf(var_confirmed, sizeof(var_confirmed), "chosen.gravity,boot-slot-confirmed=%u",
             ab_info.confirmed ? 1 : 0);
    snprintf(var_tries, sizeof(var_tries), "chosen.gravity,boot-slot-tries=%u", ab_info.tries_left);
    snprintf(var_partuuid, sizeof(var_partuuid), "chosen.gravity,boot-partuuid=%s",
             ab_info.part_uuid);

    char **all_vars = malloc((var_cnt + 5) * sizeof(char *));
    if (!all_vars)
        return chainload_image(image, size, vars, var_cnt);

    for (size_t i = 0; i < var_cnt; i++)
        all_vars[i] = vars[i];

    size_t total = var_cnt;
    all_vars[total++] = var_slot;
    all_vars[total++] = var_confirmed;
    all_vars[total++] = var_tries;
    if (ab_info.part_uuid[0])
        all_vars[total++] = var_partuuid;
    if (ab_info.rolled_back) {
        snprintf(var_rollback, sizeof(var_rollback), "chosen.gravity,boot-rollback=1");
        all_vars[total++] = var_rollback;
    }

    ret = chainload_image(image, size, all_vars, total);
    free(all_vars);
    return ret;
}

#else

int chainload_load(const char *spec, const char *ab_state_spec, char **vars, size_t var_cnt)
{
    UNUSED(spec);
    UNUSED(ab_state_spec);
    UNUSED(vars);
    UNUSED(var_cnt);

    printf("Chainloading files not supported in this build!\n");
    return -1;
}

#endif
