/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SPTM_H
#define HV_SPTM_H

#include "exception.h"
#include "types.h"

u64 hv_sptm_init(u64 guest_adt, u64 cons_ops, u64 page_shift_const, u64 xnu_text);
bool hv_sptm_handle_hvc(struct exc_info *ctx, u32 immediate);
bool hv_sptm_handle_hvc_unlocked(struct exc_info *ctx, u32 immediate);
void sptm_boot_prepare_start(int cpu, void **entry, u64 regs[4], bool secondary);
bool sptm_sk_get_cold_el12(u64 *ttbr0, u64 *ttbr1, u64 *tcr, u64 *mair, u64 *amair,
                           u64 *contextidr, u64 *vbar, u64 *sctlr);
bool hv_handle_clpc_hvc(struct exc_info *ctx, u32 immediate);

#endif
