/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef DAPF_H
#define DAPF_H

int dapf_init_all(void);
int dapf_init_non_aon(void);
int dapf_init(const char *path, int index);

#endif
