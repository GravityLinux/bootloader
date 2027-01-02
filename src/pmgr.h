/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef PMGR_H
#define PMGR_H

#include "types.h"

#define PMGR_DIE_OFFSET 0x2000000000

#define PMGR_DEVICE_ID GENMASK(15, 0)
#define PMGR_DIE_ID    GENMASK(31, 28)

#define PMGR_RESET        BIT(31)
#define PMGR_AUTO_ENABLE  BIT(28)
#define PMGR_PS_AUTO      GENMASK(27, 24)
#define PMGR_BUSY         BIT(23)
#define PMGR_MIN_STATE    GENMASK(19, 16)
#define PMGR_PARENT_OFF   BIT(11)
#define PMGR_DEV_DISABLE  BIT(10)
#define PMGR_WAS_CLKGATED BIT(9)
#define PMGR_WAS_PWRGATED BIT(8)
#define PMGR_PS_ACTUAL    GENMASK(7, 4)
#define PMGR_PS_TARGET    GENMASK(3, 0)

#define PMGR_PS_ACTIVE  0xf
#define PMGR_PS_CLKGATE 0x4
#define PMGR_PS_PWRGATE 0x0

#define PMGR_FLAG_ON         BIT(0)
#define PMGR_FLAG_NOTIFY_PMP BIT(1)
#define PMGR_FLAG_CRITICAL   BIT(3)
#define PMGR_FLAG_VIRTUAL    BIT(4)
#define PMGR_FLAG_IS_ROOT    BIT(7)

int pmgr_init(void);

int pmgr_power_enable(u32 id);
int pmgr_power_disable(u32 id);

int pmgr_adt_power_enable(const char *path);
int pmgr_adt_power_disable(const char *path);
int pmgr_adt_power_is_active(const char *path);
struct pmgr_power_state;
int pmgr_adt_power_save(const char *path, struct pmgr_power_state **state);
int pmgr_adt_power_restore(struct pmgr_power_state *state);
int pmgr_adt_power_enable_index(const char *path, u32 index);
int pmgr_adt_power_disable_index(const char *path, u32 index);
int pmgr_adt_reset(const char *path);

enum pmgr_block {
    PMGR_BLK_SOC = 0,
    PMGR_BLK_AON,
    PMGR_BLK_SOC_EAST,
    PMGR_BLK_AON_WAKE_CTRL,
    PMGR_BLK_SOC_PS,
    PMGR_BLK_PWRGATE,
    PMGR_BLK_GPCE,
    PMGR_BLK_AON_PST,
    PMGR_BLK_MPMGR_AON,
    PMGR_BLK_PMC,
    PMGR_BLK_COUNT,
};

struct pmgr_dev_info {
    const char *name;
    uintptr_t addr;
    u16 parents[2];
    u32 reg_idx;
    u8 flags;
    bool is_cpu;
};

int pmgr_reset(int die, const char *name);
int pmgr_power_on(int die, const char *name);
uintptr_t pmgr_get_device_addr(int die, const char *name);
uintptr_t pmgr_get_device_addr_by_id(int die, u16 id);
size_t pmgr_get_device_count(void);
bool pmgr_get_device_info(size_t idx, struct pmgr_dev_info *info);
int pmgr_get_block_reg_index(enum pmgr_block blk);
uintptr_t pmgr_get_block(enum pmgr_block blk);

int pmgr_set_mode(uintptr_t addr, u8 target_mode);

/* Polled S2R power-state helpers (handle AUTO_ENABLE, BUSY, and W1C bits). */
bool pmgr_ps_is_active(uintptr_t addr);
bool pmgr_ps_is_off(uintptr_t addr);
void pmgr_ps_lower(uintptr_t addr);
void pmgr_ps_raise(uintptr_t addr);
void pmgr_ps_arm_auto_enable(uintptr_t addr);
void pmgr_ps_restore(uintptr_t addr, u32 saved);

u32 pmgr_get_feature(const char *name);

#endif
