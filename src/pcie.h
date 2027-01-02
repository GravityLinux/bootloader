/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef PCIE_H
#define PCIE_H

#include "types.h"

int pcie_init(void);
int pcie_shutdown(void);
void pcie_mark_uninitialized(void);

/*
 * Suspend/resume helpers for Gen-4 APCIE / ANS teardown and warm-wake restore
 * reusing the controller MMIO bases parsed by pcie_init() and PMGR domains.
 */
void pcie_suspend(void);
void pcie_resume_domains(void);
void pcie_resume_clks(void);

#endif
