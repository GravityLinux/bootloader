/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef EFI_PSCI_H
#define EFI_PSCI_H

#include "types.h"

/*
 * Prepare the 1:1 EFI Runtime Services tables for PSCI-via-EFI (efi=novamap)
 * and publish them into the handoff device tree. Must be called after
 * dt_set_memory() so /memory regions are finalized.
 *
 * Returns 0 on success, negative on error. No-op (returns 0) on SoCs without
 * S2R support.
 */
/* Returns true when this platform/EL supports publishing PSCI-via-EFI. */
bool efi_psci_supported(void);

int efi_psci_prepare(void *dt);
void efi_psci_activate(void);

bool efi_psci_is_active(void);

#endif
