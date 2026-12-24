/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef S2R_H
#define S2R_H

#include "types.h"

struct s2r_mmio_range {
    u64 base;
    u64 size;
};

/*
 * Unified, data-driven Suspend-to-RAM (S2R) hardware interface.
 * SoC-specific register layouts and feature flags are described declaratively
 * by struct s2r_soc_info entries in src/s2r.c (selected by chip_id).
 */
bool s2r_supported(void);
size_t s2r_get_extra_mmio(const struct s2r_mmio_range **out);

void s2r_save_cold(void);
bool s2r_cpu_is_phys_off(int cid);
void s2r_prep_cpu_on(int cid);
void s2r_arm_core_pwrgate(int cid);
void s2r_prepare_system_suspend(u32 fallback_wake_secs);

void s2r_core_sleep(void) __attribute__((noinline, noreturn));
void s2r_enter(bool do_ssps, bool do_smc_sleep, u32 extra_wake_w4) __attribute__((noreturn));

void s2r_wake_early(u32 *aon_wake_out, size_t max_words);
void s2r_wake_restore(bool do_smc);
void s2r_wake_hpm_s0(void);

#endif
