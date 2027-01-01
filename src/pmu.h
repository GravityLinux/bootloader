// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef PMU_H
#define PMU_H

#include "types.h"

/* Clear the PMU's count of unclean boots. Returns 0 if it was cleared. */
int pmu_reset_panic_counter(void);

/* PMU boot-stage and RTC margin helpers on the primary SPMI PMU. */
void pmu_set_boot_stage(u8 stage);
void pmu_ensure_rtc_margin(u32 min_secs);

#endif
