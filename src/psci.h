/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef PSCI_H
#define PSCI_H

#include "exception.h"
#include "types.h"

/* SMCCC 1.1 function IDs */
#define SMCCC_VERSION       0x80000000U
#define SMCCC_ARCH_FEATURES 0x80000001U

/* ARM PSCI 0.2 / 1.0 function IDs */
#define PSCI_0_2_FN_BASE               0x84000000U
#define PSCI_0_2_FN64_BASE             0xc4000000U
#define PSCI_0_2_FN_PSCI_VERSION       0x84000000U
#define PSCI_0_2_FN_CPU_SUSPEND        0x84000001U
#define PSCI_0_2_FN_CPU_OFF            0x84000002U
#define PSCI_0_2_FN_CPU_ON             0x84000003U
#define PSCI_0_2_FN_AFFINITY_INFO      0x84000004U
#define PSCI_0_2_FN_MIGRATE_INFO_TYPE  0x84000006U
#define PSCI_0_2_FN_SYSTEM_OFF         0x84000008U
#define PSCI_0_2_FN_SYSTEM_RESET       0x84000009U
#define PSCI_1_0_FN_PSCI_FEATURES      0x8400000aU
#define PSCI_1_0_FN_SYSTEM_SUSPEND     0x8400000eU

#define PSCI_0_2_FN64_CPU_SUSPEND      0xc4000001U
#define PSCI_0_2_FN64_CPU_ON           0xc4000003U
#define PSCI_0_2_FN64_AFFINITY_INFO    0xc4000004U
#define PSCI_1_0_FN64_SYSTEM_SUSPEND   0xc400000eU

/* PSCI return codes */
#define PSCI_RET_SUCCESS            0LL
#define PSCI_RET_NOT_SUPPORTED      -1LL
#define PSCI_RET_INVALID_PARAMETERS -2LL
#define PSCI_RET_DENIED             -3LL
#define PSCI_RET_ALREADY_ON         -4LL
#define PSCI_RET_ON_PENDING         -5LL
#define PSCI_RET_INTERNAL_FAILURE   -6LL

#define PSCI_AFFINITY_ON  0LL
#define PSCI_AFFINITY_OFF 1LL

extern u32 psci_fallback_wake_secs;

void psci_init(void);
s64 psci_features(u32 fid);

/* Unified PSCI dispatcher shared by HVC (HV debug) and EFI (native EL2 prod) conduits */
bool psci_handle_hvc(struct exc_info *ctx);
u64 psci_efi_call(u64 fid, u64 arg0, u64 arg1, u64 arg2);

bool psci_is_s2r_armed(void);
bool psci_has_resumed(void);
void psci_warm_resume_primary(void) __attribute__((noreturn));

#endif
