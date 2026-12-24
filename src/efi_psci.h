/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef EFI_PSCI_H
#define EFI_PSCI_H

#include "types.h"

/*
 * Prepare the 1:1 EFI Runtime Services tables for PSCI-via-EFI (efi=novamap)
 * and publish them into the Linux / U-Boot device tree.
 *
 * Returns 0 on success, negative on error. No-op (returns 0) on SoCs without
 * S2R support.
 */
int efi_psci_prepare(void *dt, u64 dram_min, u64 dram_max, bool is_uboot);

bool efi_psci_is_active(void);

#endif
