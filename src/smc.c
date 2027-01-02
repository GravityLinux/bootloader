/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "adt.h"
#include "assert.h"
#include "malloc.h"
#include "memory.h"
#include "smc.h"
#include "string.h"
#include "types.h"
#include "utils.h"

#define SMC_READ_KEY         0x10
#define SMC_WRITE_KEY        0x11
#define SMC_GET_KEY_BY_INDEX 0x12
#define SMC_GET_KEY_INFO     0x13
#define SMC_INITIALIZE       0x17
#define SMC_NOTIFICATION     0x18
#define SMC_RW_KEY           0x20

#define SMC_MSG_TYPE GENMASK(7, 0)
#define SMC_MSG_ID   GENMASK(15, 12)

#define SMC_WRITE_KEY_SIZE GENMASK(23, 16)
#define SMC_WRITE_KEY_KEY  GENMASK(63, 32)

#define SMC_RESULT_RESULT GENMASK(7, 0)
#define SMC_RESULT_ID     GENMASK(15, 12)
#define SMC_RESULT_SIZE   GENMASK(31, 16)
#define SMC_RESULT_VALUE  GENMASK(63, 32)

#define SMC_NUM_IDS 16

#define SMC_ENDPOINT 0x20

struct smc_dev {
    asc_dev_t *asc;
    rtkit_dev_t *rtkit;

    void *shmem;
    u32 msgid;

    bool outstanding[SMC_NUM_IDS];
    u64 ret[SMC_NUM_IDS];
};

static void smc_handle_msg(smc_dev_t *smc, u64 msg)
{
    if (!smc->shmem)
        smc->shmem = (void *)msg;
    else {
        u8 result = FIELD_GET(SMC_RESULT_RESULT, msg);
        u8 id = FIELD_GET(SMC_RESULT_ID, msg);
        if (result == SMC_NOTIFICATION) {
            printf("SMC: Notification: 0x%08lx\n", FIELD_GET(SMC_RESULT_VALUE, msg));
            return;
        }
        smc->outstanding[id] = false;
        smc->ret[id] = msg;
    }
}

static int smc_work(smc_dev_t *smc)
{
    int ret;
    struct rtkit_message msg;

    while ((ret = rtkit_recv(smc->rtkit, &msg)) == 0)
        ;

    if (ret < 0) {
        printf("SMC: rtkit_recv failed!\n");
        return ret;
    }

    if (msg.ep != SMC_ENDPOINT) {
        printf("SMC: received message for unexpected endpoint 0x%02x\n", msg.ep);
        return 0;
    }

    smc_handle_msg(smc, msg.msg);

    return 0;
}

static void smc_send(smc_dev_t *smc, u64 message)
{
    struct rtkit_message msg;

    msg.ep = SMC_ENDPOINT;
    msg.msg = message;

    rtkit_send(smc->rtkit, &msg);
}

static int smc_cmd(smc_dev_t *smc, u64 message)
{
    u8 id = smc->msgid++ & 0xF;
    assert(!smc->outstanding[id]);
    smc->outstanding[id] = true;

    message |= FIELD_PREP(SMC_MSG_ID, id);

    smc_send(smc, message);
    while (smc->outstanding[id])
        smc_work(smc);

    u64 result = smc->ret[id];
    u32 ret = FIELD_GET(SMC_RESULT_RESULT, result);
    if (ret) {
        printf("SMC: smc_cmd[0x%x] failed: %u\n", id, ret);
        return ret;
    }

    return 0;
}

void smc_shutdown(smc_dev_t *smc)
{
    rtkit_quiesce(smc->rtkit);
    rtkit_free(smc->rtkit);
    asc_free(smc->asc);
    free(smc);
}

smc_dev_t *smc_init(void)
{
    smc_dev_t *smc = calloc(1, sizeof(smc_dev_t));
    if (!smc)
        return NULL;

    smc->asc = asc_init("/arm-io/smc");
    if (!smc->asc) {
        printf("SMC: failed to initialize ASC\n");
        goto out_free;
    }

    smc->rtkit = rtkit_init("smc", smc->asc, NULL, NULL, NULL, true);
    if (!smc->rtkit) {
        printf("SMC: failed to initialize RTKit\n");
        goto out_asc;
    }

    if (!rtkit_boot(smc->rtkit)) {
        printf("SMC: failed to boot RTKit\n");
        goto out_rtkit;
    }

    if (!rtkit_start_ep(smc->rtkit, SMC_ENDPOINT)) {
        printf("SMC: failed start SMC endpoint\n");
        goto out_rtkit;
    }

    u64 initialize =
        FIELD_PREP(SMC_MSG_TYPE, SMC_INITIALIZE) | FIELD_PREP(SMC_MSG_ID, smc->msgid++);

    smc_send(smc, initialize);

    while (!smc->shmem) {
        int ret = smc_work(smc);
        if (ret < 0)
            goto out_rtkit;
    }

    return smc;

out_rtkit:
    rtkit_free(smc->rtkit);
out_asc:
    asc_free(smc->asc);
out_free:
    free(smc);
    return NULL;
}

static u64 smc_build_key_msg(u8 type, u32 key, u32 size)
{
    return FIELD_PREP(SMC_MSG_TYPE, type) | FIELD_PREP(SMC_WRITE_KEY_SIZE, size) |
           FIELD_PREP(SMC_WRITE_KEY_KEY, key);
}

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value)
{
    memcpy(smc->shmem, &value, sizeof(value));
    return smc_cmd(smc, smc_build_key_msg(SMC_WRITE_KEY, key, sizeof(value)));
}

#define SMC_4CC(a, b, c, d)                                                                        \
    (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

#define SMC_SHMEM_OFFSET 0x7c000ULL

struct smc_polled {
    asc_dev_t *asc;
    void *shmem;
};

static u8 smc_polled_msgid;

static bool smc_polled_open(struct smc_polled *p)
{
    p->asc = asc_init("/arm-io/smc");
    if (!p->asc)
        return false;

    u64 sram_base = 0;
    int iop_node = asc_get_iop_node(p->asc);
    if (!asc_cpu_running(p->asc) || iop_node < 0 ||
        ADT_GETPROP(adt, iop_node, "region-base", &sram_base) != sizeof(sram_base) || !sram_base) {
        asc_free(p->asc);
        p->asc = NULL;
        return false;
    }
    p->shmem = (void *)(uintptr_t)(sram_base + SMC_SHMEM_OFFSET);
    return true;
}

static void smc_polled_close(struct smc_polled *p)
{
    if (p->asc) {
        asc_free(p->asc);
        p->asc = NULL;
    }
}

static void smc_polled_drain(asc_dev_t *asc)
{
    struct asc_message rx;
    for (int i = 0; i < 64 && asc_recv(asc, &rx); i++)
        rtkit_polled_handle_bg(asc, &rx);
}

static bool smc_polled_key_cmd(asc_dev_t *asc, u8 type, u32 key, u32 size)
{
    u32 mid = ++smc_polled_msgid;
    struct asc_message tx = {
        .msg0 = smc_build_key_msg(type, key, size) | FIELD_PREP(SMC_MSG_ID, mid & 0xfU),
        .msg1 = SMC_ENDPOINT,
    };
    asc_send(asc, &tx);

    u64 timeout = timeout_calculate(2000000);
    struct asc_message rx;
    while (!timeout_expired(timeout)) {
        if (asc_recv(asc, &rx)) {
            if ((rx.msg1 & 0xffU) == SMC_ENDPOINT &&
                FIELD_GET(SMC_RESULT_RESULT, rx.msg0) != SMC_NOTIFICATION)
                return FIELD_GET(SMC_RESULT_RESULT, rx.msg0) == 0;
            rtkit_polled_handle_bg(asc, &rx);
        }
    }
    return false;
}

static bool smc_polled_write_u32(struct smc_polled *p, u32 key, u32 val)
{
    write32((uintptr_t)p->shmem, val);
    dc_civac_range(p->shmem, 64);
    sysop("dsb sy");
    return smc_polled_key_cmd(p->asc, SMC_WRITE_KEY, key, sizeof(val));
}

void smc_suspend_early(void)
{
    struct smc_polled smc;
    if (!smc_polled_open(&smc))
        return;

    smc_polled_drain(smc.asc);
    (void)smc_polled_write_u32(&smc, SMC_4CC('M', 'B', 'S', 'E'), SMC_4CC('s', 'l', 'p', 'w'));
    smc_polled_close(&smc);
}

void smc_suspend_late(void)
{
    struct smc_polled smc;
    if (!smc_polled_open(&smc))
        return;

    (void)smc_polled_write_u32(&smc, SMC_4CC('M', 'B', 'S', 'E'), SMC_4CC('s', 'l', 'p', 'a'));
    udelay(6000);
    (void)rtkit_polled_set_ap_pwr_state(smc.asc, RTKIT_POWER_SLEEP_QUIESCED, 2000000);
    udelay(30000);
    smc_polled_drain(smc.asc);
    smc_polled_close(&smc);
}

void smc_resume(void)
{
    struct smc_polled smc;
    if (!smc_polled_open(&smc))
        return;

    smc_polled_drain(smc.asc);
    (void)rtkit_polled_set_ap_pwr_state(smc.asc, RTKIT_POWER_ON, 2000000);
    (void)smc_polled_write_u32(&smc, SMC_4CC('M', 'B', 'S', 'E'), SMC_4CC('w', 'a', 'k', 'a'));
    udelay(2000);
    smc_polled_drain(smc.asc);
    smc_polled_close(&smc);
}
