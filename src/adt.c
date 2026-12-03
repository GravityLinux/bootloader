/* SPDX-License-Identifier: GPL-2.0-or-later */

#include <string.h>

#include "adt.h"
#include "utils.h"
#include "xnuboot.h"

/* This API is designed to match libfdt's read-only API */

u32 adt_get_size(void)
{
    return cur_boot_args.devtree_size;
}

bool adt_getprop_exact(const void *dt, int nodeoffset, const char *name, void *out,
                       size_t expected_len)
{
    u32 len = 0;
    const void *p = adt_getprop(dt, nodeoffset, name, &len);
    if (!p || len != expected_len)
        return false;
    memcpy(out, p, expected_len);
    return true;
}

static int adt_find_phandle_rec(const void *dt, int parent, u32 target, int *adt_path, size_t depth,
                                size_t max_depth, char *path_buf, size_t path_buf_size,
                                size_t prefix_len)
{
    if (depth + 1 >= max_depth)
        return -1;

    int child = parent;
    ADT_FOREACH_CHILD(dt, child)
    {
        const char *name = adt_get_name(dt, child);
        size_t next_len = prefix_len;
        if (path_buf && path_buf_size > 0) {
            if (!name)
                continue;
            int n = snprintf(path_buf + prefix_len, path_buf_size - prefix_len, "/%s", name);
            if (n < 0 || prefix_len + (size_t)n >= path_buf_size)
                continue;
            next_len = prefix_len + (size_t)n;
        }

        adt_path[depth] = child;
        adt_path[depth + 1] = 0;

        u32 phandle = 0;
        if (adt_getprop_exact(dt, child, "AAPL,phandle", &phandle, sizeof(phandle)) &&
            phandle == target)
            return child;

        int found = adt_find_phandle_rec(dt, child, target, adt_path, depth + 1, max_depth,
                                         path_buf, path_buf_size, next_len);
        if (found >= 0)
            return found;
    }

    adt_path[depth] = 0;
    if (path_buf && prefix_len < path_buf_size)
        path_buf[prefix_len] = '\0';
    return -1;
}

int adt_find_phandle_path(const void *dt, const char *root_path, u32 phandle, int *adt_path,
                          size_t max_depth, char *path_buf, size_t path_buf_size)
{
    if (!root_path || !adt_path || max_depth < 3)
        return -1;

    int trace[8] = {0};
    int root = adt_path_offset_trace(dt, root_path, trace);
    if (root < 0)
        return -1;

    size_t depth = 0;
    while (depth < ARRAY_SIZE(trace) && trace[depth] != 0) {
        if (depth + 1 >= max_depth)
            return -1;
        adt_path[depth] = trace[depth];
        depth++;
    }
    adt_path[depth] = 0;

    size_t prefix_len = 0;
    if (path_buf && path_buf_size > 0) {
        int n = snprintf(path_buf, path_buf_size, "%s", root_path);
        if (n < 0 || (size_t)n >= path_buf_size)
            return -1;
        prefix_len = (size_t)n;
        while (prefix_len > 0 && path_buf[prefix_len - 1] == '/')
            prefix_len--;
    }

    return adt_find_phandle_rec(dt, root, phandle, adt_path, depth, max_depth, path_buf,
                                path_buf_size, prefix_len);
}
