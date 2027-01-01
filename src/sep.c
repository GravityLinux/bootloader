/* SPDX-License-Identifier: GPL-2.0-or-later */

#include <string.h>

#include "adt.h"
#include "asc.h"
#include "pmgr.h"
#include "sep.h"
#include "types.h"
#include "utils.h"

#define SEP_MSG_EP   GENMASK(7, 0)
#define SEP_MSG_CMD  GENMASK(23, 16)
#define SEP_MSG_DATA GENMASK(63, 32)

#define SEP_EP_ROM 0xff

#define SEP_MSG_GETRAND   16
#define SEP_REPLY_GETRAND 116

#define SEP_TIMEOUT 1000

static asc_dev_t *sep_asc = NULL;

int sep_init(void)
{
    if (!sep_asc)
        sep_asc = asc_init("/arm-io/sep");
    if (!sep_asc)
        return -1;
    return 0;
}

size_t sep_get_random(void *buffer, size_t len)
{
    const struct asc_message msg_getrand = {.msg0 = FIELD_PREP(SEP_MSG_EP, SEP_EP_ROM) |
                                                    FIELD_PREP(SEP_MSG_CMD, SEP_MSG_GETRAND)};
    int ret;
    size_t done = 0;

    /* On newer SoCs iBoot pre-boots SEPOS before Graviton; BootROM GETRAND (EP 0xff) is invalid. */
    int sep_node = adt_path_offset(adt, "/arm-io/sep");
    u32 booted = 0;
    if (sep_node >= 0 && ADT_GETPROP(adt, sep_node, "sepfw-booted", &booted) >= 0 && booted)
        return 0;

    ret = sep_init();
    if (ret)
        return 0;

    while (len) {
        struct asc_message reply;
        u32 rng;
        size_t copy;

        if (!asc_send(sep_asc, &msg_getrand))
            return done;
        if (!asc_recv_timeout(sep_asc, &reply, SEP_TIMEOUT))
            return done;
        if (FIELD_GET(SEP_MSG_CMD, reply.msg0) != SEP_REPLY_GETRAND) {
            printf("SEP: unexpected getrand reply: %016lx\n", reply.msg0);
            return done;
        }

        rng = FIELD_GET(SEP_MSG_DATA, reply.msg0);
        copy = sizeof(rng);
        if (copy > len)
            copy = len;
        memcpy(buffer, &rng, copy);
        done += copy;
        len -= copy;
        buffer += copy;
    }

    return done;
}

static void sep_nack_if_needed(asc_dev_t *asc, u64 m0)
{
    u32 ep = FIELD_GET(SEP_MSG_EP, m0);
    u32 tag = (u32)((m0 >> 8) & 0xffULL);
    u32 op = FIELD_GET(SEP_MSG_CMD, m0);
    if (ep >= 0x10U && op != 0x1dU && op != 0x1eU && op != 0x1fU) {
        /* Strict read-only NACK (EINVAL) so SEP never writes NVRAM/xarm */
        u64 bank = (m0 >> 40) & 1ULL;
        struct asc_message nack = {
            .msg0 = (u64)ep | ((u64)tag << 8) | (0x16ULL << 16) | (bank << 40),
            .msg1 = 0,
        };
        asc_send(asc, &nack);
    }
}

void sep_suspend(void)
{
    uintptr_t ps = pmgr_get_device_addr(0, "SEP");
    if (!ps || pmgr_ps_is_off(ps))
        return;

    asc_dev_t *asc = asc_init("/arm-io/sep");
    if (!asc)
        return;

    struct asc_message rx;
    for (int i = 0; i < 64 && asc_recv(asc, &rx); i++)
        sep_nack_if_needed(asc, rx.msg0);

    struct asc_message sleep_req = {.msg0 = 0x020c0800ULL, .msg1 = 0}; /* cntl Sleep 0x0C */
    asc_send(asc, &sleep_req);

    bool got_ack = false;
    u64 timeout = timeout_calculate(1000000);
    while (!timeout_expired(timeout)) {
        if (asc_recv(asc, &rx)) {
            u32 ep = FIELD_GET(SEP_MSG_EP, rx.msg0);
            u32 tag = (u32)((rx.msg0 >> 8) & 0xffULL);
            u32 op = FIELD_GET(SEP_MSG_CMD, rx.msg0);
            if (ep == 0U && tag == 0x08U && (op == 0x0cU || op == 0x0fU || op == 0x10U)) {
                got_ack = true;
                break;
            }
            sep_nack_if_needed(asc, rx.msg0);
        }
    }

    if (got_ack) {
        u64 settle = timeout_calculate(25000);
        while (!timeout_expired(settle)) {
            if (asc_recv(asc, &rx))
                sep_nack_if_needed(asc, rx.msg0);
        }
    }
    asc_mbox_clear_i2a(asc);
    asc_free(asc);
}

void sep_resume(void)
{
    uintptr_t ps = pmgr_get_device_addr(0, "SEP");
    if (ps) {
        clear32(ps, PMGR_DEV_DISABLE);
        sysop("dsb sy");
    }
}
