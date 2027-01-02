/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef HEAPBLOCK_H
#define HEAPBLOCK_H

#include "types.h"

void heapblock_init(void);

void *heapblock_alloc(size_t size);
void *heapblock_alloc_aligned(size_t size, size_t align);
void heapblock_set_limit(void *limit);

/*
 * Switch malloc/free onto a dedicated 64 KiB .bss runtime arena and disable
 * general-RAM heapblock growth before handing memory to Linux.
 */
void heapblock_switch_to_runtime(void);
bool heapblock_is_runtime(void);

#endif
