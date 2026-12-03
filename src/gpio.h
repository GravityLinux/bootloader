/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef GPIO_H
#define GPIO_H

#include "types.h"

struct adt_gpio_fn {
    u32 phandle;
    u32 fourcc;
    u32 pin;
    u32 flags;
} PACKED;

int gpio_sample_pin(u64 base, u64 size, u32 pin, u32 flags);
int gpio_adt_sample_fn(const struct adt_gpio_fn *fn);

#endif
