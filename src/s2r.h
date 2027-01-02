/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef S2R_H
#define S2R_H

#include "types.h"

struct s2r_mmio_range {
    u64 base;
    u64 size;
};

/* Suspend-to-RAM (S2R) hardware interface. */
bool s2r_supported(void);
size_t s2r_get_extra_mmio(const struct s2r_mmio_range **out);

void s2r_save_cold(void);
bool s2r_cpu_is_phys_off(int cid);
bool s2r_core_pwrgate_armed(int cid);
void s2r_prep_cpu_on(int cid);
void s2r_arm_core_pwrgate(int cid);
void s2r_prepare_system_suspend(void);

void s2r_core_sleep_prep(void);
void s2r_core_sleep(void) __attribute__((noinline, noreturn));
void s2r_enter(void) __attribute__((noreturn));

void s2r_wake_early(void);
void s2r_wake_restore(void);

#endif
