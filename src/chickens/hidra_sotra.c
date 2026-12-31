/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "cpu_regs.h"
#include "utils.h"

void init_m5(int rev)
{
    UNUSED(rev);

    if (!cpu_features->macho_unlocked)
        return;

    reg_set(SYS_IMP_APL_S3_5_C15_C1_6, GENMASK(28, 26));
    sysop("isb");
}
