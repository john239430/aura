/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "adt.h"
#include "assert.h"
#include "malloc.h"
#include "smc.h"
#include "soc.h"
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

    /* Notifications (SMC_NOTIFICATION; the event is the message's top 32 bits), oldest first. */
    u32 evq[32];
    u32 evhead, evtail;
};

static void smc_handle_msg(smc_dev_t *smc, u64 msg)
{
    if (!smc->shmem)
        smc->shmem = (void *)msg;
    else {
        u8 result = FIELD_GET(SMC_RESULT_RESULT, msg);
        u8 id = FIELD_GET(SMC_RESULT_ID, msg);
        if (result == SMC_NOTIFICATION) {
            u32 ev = FIELD_GET(SMC_RESULT_VALUE, msg);
            static u32 notes;
            if (notes++ < 20)
                printf("SMC: Notification: 0x%08x\n", ev);
            if (smc->evhead - smc->evtail < ARRAY_SIZE(smc->evq))
                smc->evq[smc->evhead++ % ARRAY_SIZE(smc->evq)] = ev;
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

    ret = rtkit_recv(smc->rtkit, &msg);
    if (ret < 0)
        printf("SMC: rtkit_recv failed!\n");
    if (ret <= 0)
        return ret;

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

static int smc_cmd_res(smc_dev_t *smc, u64 message, u64 *res, u64 timeout_us)
{
    u8 id = smc->msgid++ & 0xF;
    if (smc->outstanding[id])
        return -3; /* an earlier command with this id never answered */
    smc->outstanding[id] = true;

    message |= FIELD_PREP(SMC_MSG_ID, id);

    smc_send(smc, message);
    u64 deadline = timeout_us ? timeout_calculate(timeout_us) : 0;
    while (smc->outstanding[id]) {
        if (smc_work(smc) < 0)
            return -1;
        if (deadline && timeout_expired(deadline)) {
            printf("SMC: command %#lx timed out\n", (unsigned long)message);
            return -2; /* left outstanding: a late answer clears it */
        }
    }

    u64 result = smc->ret[id];
    if (res)
        *res = result;
    u32 ret = FIELD_GET(SMC_RESULT_RESULT, result);
    if (ret) {
        printf("SMC: smc_cmd[0x%x] failed: %u\n", id, ret);
        return ret;
    }

    return 0;
}

/* Bounded like the reads: a session that stops answering must not wedge EL2 (2026-12-06 00:32). */
static int smc_cmd(smc_dev_t *smc, u64 message)
{
    return smc_cmd_res(smc, message, NULL, USEC_PER_SEC);
}

/* The shared buffer is SRAM behind the SMC's ASC: aligned 32-bit accesses only. */
static void smc_shmem_get(smc_dev_t *smc, void *buf, u32 size)
{
    u8 *d = buf;
    for (u32 i = 0; i < size; i += 4) {
        u32 w = read32((u64)smc->shmem + i);
        memcpy(d + i, &w, size - i < 4 ? size - i : 4);
    }
}

int smc_read(smc_dev_t *smc, u32 key, void *buf, u32 size)
{
    if (!smc || !smc->shmem || !size || size > 64)
        return -1;
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_READ_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, size);
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);
    u64 res;
    int ret = smc_cmd_res(smc, msg, &res, 100000);
    if (ret)
        return ret;
    if (size <= 4) {
        u32 v = FIELD_GET(SMC_RESULT_VALUE, res);
        memcpy(buf, &v, size);
    } else {
        smc_shmem_get(smc, buf, size);
    }
    return 0;
}

int smc_key_info(smc_dev_t *smc, u32 key, u8 *size, u32 *type)
{
    if (!smc || !smc->shmem)
        return -1;
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_GET_KEY_INFO) | FIELD_PREP(SMC_WRITE_KEY_KEY, key);
    int ret = smc_cmd_res(smc, msg, NULL, 100000);
    if (ret)
        return ret;
    u8 info[8];
    smc_shmem_get(smc, info, 8);
    *size = info[0];
    *type = ((u32)info[1] << 24) | ((u32)info[2] << 16) | ((u32)info[3] << 8) | info[4];
    return 0;
}

int smc_key_by_index(smc_dev_t *smc, u32 index, u32 *key)
{
    if (!smc || !smc->shmem)
        return -1;
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_GET_KEY_BY_INDEX) | FIELD_PREP(SMC_WRITE_KEY_KEY, index);
    u64 res;
    int ret = smc_cmd_res(smc, msg, &res, 100000);
    if (ret)
        return ret;
    u32 v = FIELD_GET(SMC_RESULT_VALUE, res); /* the key's four characters, first one in the low byte */
    *key = ((v & 0xff) << 24) | (((v >> 8) & 0xff) << 16) | (((v >> 16) & 0xff) << 8) | (v >> 24);
    return 0;
}

/* One SMC session for everyone (the proxy's P_SMC_* commands, hv_battery.c): opened on first use. */
static smc_dev_t *smc_one;
static bool smc_one_tried;

smc_dev_t *smc_shared(void)
{
    if (!smc_one && !smc_one_tried) {
        smc_one_tried = true;
        smc_one = smc_init();
    }
    return smc_one;
}

void smc_shared_retry(void)
{
    if (!smc_one)
        smc_one_tried = false;
}

/* Service the SMC's mailbox without waiting: notifications, and RTKit's own buffer requests. */
void smc_poll(smc_dev_t *smc)
{
    for (int i = 0; smc && i < 16; i++)
        if (smc_work(smc) < 0)
            return;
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

    /* On T8152 (J873g) and T8132 (J715) a previous stage leaves the SMC running with its RTKit
     * session established (J715 2026-12-06: no HELLO answers the wakeup); every other machine
     * boots it as before. An adopted session is confirmed below by the SMC endpoint answering. */
    bool adopted = false;
    bool booted = (chip_id == T8152 || chip_id == T8132) ? rtkit_boot_or_adopt(smc->rtkit, &adopted)
                                                         : rtkit_boot(smc->rtkit);
    if (!booted) {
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

    /* An adopted or resumed session is confirmed only by the SMC endpoint answering; nobody waits
     * for that unbounded (a boot whose SMC is not servicing its mailbox must not hang the caller). */
    u64 timeout = timeout_calculate((adopted ? 2 : 5) * USEC_PER_SEC);
    while (!smc->shmem) {
        int ret = smc_work(smc);
        if (ret < 0)
            goto out_rtkit;
        if (timeout_expired(timeout)) {
            printf("SMC: %s session did not answer SMC_INITIALIZE, giving up\n", adopted ? "adopted" : "new");
            goto out_rtkit;
        }
    }
    printf("SMC: session up (%s), shared memory at %p\n", adopted ? "adopted" : "booted", smc->shmem);

    return smc;

out_rtkit:
    rtkit_free(smc->rtkit);
out_asc:
    asc_free(smc->asc);
out_free:
    free(smc);
    return NULL;
}

bool smc_next_event(smc_dev_t *smc, u32 *ev)
{
    if (!smc || smc->evtail == smc->evhead)
        return false;
    *ev = smc->evq[smc->evtail++ % ARRAY_SIZE(smc->evq)];
    return true;
}

int smc_write_flag(smc_dev_t *smc, u32 key, bool value)
{
    if (!smc || !smc->shmem)
        return -1;
    write32((u64)smc->shmem, value ? 1 : 0); /* SRAM behind the ASC: aligned 32-bit accesses only */
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, 1);
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg);
}

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value)
{
    if (!smc || !smc->shmem)
        return -1;
    write32((u64)smc->shmem, value); /* SRAM behind the ASC: aligned 32-bit accesses only */
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg);
}

int smc_write_u64(smc_dev_t *smc, u32 key, u64 value)
{
    if (!smc || !smc->shmem)
        return -1;
    write32((u64)smc->shmem, (u32)value);
    write32((u64)smc->shmem + 4, (u32)(value >> 32));
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg);
}

/* ADT function-reset = pKW4/pKW8: the SMC node's phandle, the function name, then its arguments */
struct smc_adt_function {
    u32 phandle;
    char four_cc[4];
    u32 key;
    u32 lo;
    u32 hi; /* pKW8 only */
};

/* Pulse (level 0, then 1) an ADT pKW4 function such as "function-afe-reset" on the shared session. */
int smc_adt_function_pulse(const char *path, const char *prop, u32 settle_ms)
{
    struct smc_adt_function fn = {0};
    u32 len;
    int node = adt_path_offset(adt, path);
    const void *p = node < 0 ? NULL : adt_getprop(adt, node, prop, &len);

    if (!p || len < 12)
        return 1;
    memcpy(&fn, p, min(len, (u32)sizeof(fn)));
    if (memcmp(fn.four_cc, "4WKp", 4) || len != 16)
        return 1;
    smc_dev_t *smc = smc_shared();
    if (!smc)
        return -1;
    u32 before = 0;
    int rr = smc_read(smc, fn.key, &before, 4);
    int ret = 0;
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = smc_write_u32(smc, fn.key, fn.lo | level);
        mdelay(settle_ms);
    }
    printf("SMC: %s %s %c%c%c%c pulsed (was %#x%s): %d\n", path, prop, fn.key >> 24, fn.key >> 16, fn.key >> 8,
           fn.key, before, rr ? ", unreadable" : "", ret);
    return ret ? -1 : 0;
}

int smc_adt_function_set(const char *path, const char *prop, u32 level)
{
    struct smc_adt_function fn = {0};
    u32 len;
    int node = adt_path_offset(adt, path);
    const void *p = node < 0 ? NULL : adt_getprop(adt, node, prop, &len);

    if (!p || len < 12)
        return 1;
    memcpy(&fn, p, min(len, (u32)sizeof(fn)));
    if (memcmp(fn.four_cc, "4WKp", 4) || len != 16)
        return 1;
    smc_dev_t *smc = smc_shared();
    if (!smc)
        return -1;
    return smc_write_u32(smc, fn.key, fn.lo | (level & 1)) ? -1 : 0;
}

u32 smc_adt_function_key(const char *path, const char *prop)
{
    struct smc_adt_function fn = {0};
    u32 len;
    int node = adt_path_offset(adt, path);
    const void *p = node < 0 ? NULL : adt_getprop(adt, node, prop, &len);

    if (!p || len != 16)
        return 0;
    memcpy(&fn, p, 16);
    return memcmp(fn.four_cc, "4WKp", 4) ? 0 : fn.key;
}

int smc_adt_function_reset(const char *path, u32 settle_ms)
{
    struct smc_adt_function fn = {0};
    u32 len;
    int node = adt_path_offset(adt, path);
    const void *prop = node < 0 ? NULL : adt_getprop(adt, node, "function-reset", &len);

    if (!prop || len < 12)
        return 1;
    memcpy(&fn, prop, min(len, (u32)sizeof(fn)));
    bool wide = !memcmp(fn.four_cc, "8WKp", 4);
    if (!(wide && len == 20) && !(!memcmp(fn.four_cc, "4WKp", 4) && len == 16))
        return 1; /* a GPIO or other non-SMC function */

    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;
    int ret = 0;
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = wide ? smc_write_u64(smc, fn.key, ((u64)fn.hi << 32) | fn.lo | level)
                   : smc_write_u32(smc, fn.key, fn.lo | level);
        mdelay(settle_ms);
    }
    smc_shutdown(smc);
    printf("SMC: %s function-reset %c%c%c%c released: %d\n", path, fn.key >> 24, fn.key >> 16,
           fn.key >> 8, fn.key, ret);
    return ret ? -1 : 0;
}
