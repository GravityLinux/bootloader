/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "heapblock.h"
#include "assert.h"
#include "errno.h"
#include "malloc.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

/*
 * This is a non-freeing allocator, used as a backend for malloc and for uncompressing data.
 *
 * Allocating 0 bytes is allowed, and guarantees "infinite" (until the end of RAM) space is
 * available at the returned pointer as long as no other malloc/heapblock calls occur, which is
 * useful as a buffer for unknown-length uncompressed data. A subsequent call with a size will then
 * actually reserve the block.
 */

#define RUNTIME_HEAP_SIZE (64 * 1024)

static void *heap_base;
static void *heap_limit;
static bool runtime_active;
static void *runtime_mspace;
static u8 runtime_heap[RUNTIME_HEAP_SIZE] __attribute__((aligned(64)));

extern void *dlmalloc(size_t);
extern void dlfree(void *);
extern void *dlcalloc(size_t, size_t);
extern void *dlrealloc(void *, size_t);
extern void *dlrealloc_in_place(void *, size_t);
extern void *dlmemalign(size_t, size_t);
extern int dlposix_memalign(void **, size_t, size_t);

extern void *create_mspace_with_base(void *base, size_t capacity, int locked);
extern void *mspace_malloc(void *msp, size_t bytes);
extern void mspace_free(void *msp, void *mem);
extern void *mspace_calloc(void *msp, size_t n_elements, size_t elem_size);
extern void *mspace_realloc(void *msp, void *mem, size_t newsize);
extern void *mspace_realloc_in_place(void *msp, void *oldmem, size_t bytes);
extern void *mspace_memalign(void *msp, size_t alignment, size_t bytes);

void heapblock_init(void)
{
    void *top_of_kernel_data = (void *)cur_boot_args.top_of_kernel_data;

    heap_base = top_of_kernel_data;
    heapblock_alloc(0); // align base

    printf("Heap base: %p\n", heap_base);
}

void heapblock_set_limit(void *limit)
{
    heap_limit = limit;
    printf("Heap limit: %p (%ld MiB)\n", limit, ((u8 *)limit - (u8 *)heap_base) >> 20);
}

void *heapblock_alloc(size_t size)
{
    return heapblock_alloc_aligned(size, 64);
}

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    if (runtime_active)
        panic("heapblock: allocation in runtime mode (%zu bytes)\n", size);

    assert((align & (align - 1)) == 0);
    assert(heap_base);

    uintptr_t block = (((uintptr_t)heap_base) + align - 1) & ~(align - 1);

    if (heap_limit && block + size > (uintptr_t)heap_limit)
        panic("heapblock: out of memory (%zu bytes at 0x%lx, limit %p)\n", size, block, heap_limit);

    heap_base = (void *)(block + size);

    return (void *)block;
}

void heapblock_switch_to_runtime(void)
{
    if (runtime_active)
        return;

    runtime_active = true;
    runtime_mspace = create_mspace_with_base(runtime_heap, sizeof(runtime_heap), 0);
    if (!runtime_mspace)
        panic("heapblock: failed to initialize runtime heap\n");
}

bool heapblock_is_runtime(void)
{
    return runtime_active;
}

void *malloc(size_t size)
{
    return runtime_mspace ? mspace_malloc(runtime_mspace, size) : dlmalloc(size);
}

void free(void *ptr)
{
    if (!ptr)
        return;
    if (runtime_mspace)
        mspace_free(runtime_mspace, ptr);
    else
        dlfree(ptr);
}

void *calloc(size_t n, size_t size)
{
    return runtime_mspace ? mspace_calloc(runtime_mspace, n, size) : dlcalloc(n, size);
}

void *realloc(void *ptr, size_t size)
{
    return runtime_mspace ? mspace_realloc(runtime_mspace, ptr, size) : dlrealloc(ptr, size);
}

void *realloc_in_place(void *ptr, size_t size)
{
    return runtime_mspace ? mspace_realloc_in_place(runtime_mspace, ptr, size)
                          : dlrealloc_in_place(ptr, size);
}

void *memalign(size_t align, size_t size)
{
    return runtime_mspace ? mspace_memalign(runtime_mspace, align, size) : dlmemalign(align, size);
}

int posix_memalign(void **pp, size_t alignment, size_t bytes)
{
    if (!runtime_mspace)
        return dlposix_memalign(pp, alignment, bytes);

    if (alignment < sizeof(void *) || (alignment & (alignment - 1)) != 0)
        return EINVAL;

    void *mem = mspace_memalign(runtime_mspace, alignment, bytes);
    if (!mem)
        return ENOMEM;
    *pp = mem;
    return 0;
}
