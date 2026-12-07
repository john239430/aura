/* SPDX-License-Identifier: MIT */
/*
 * Battery and AC adapter status for Windows on T8132 (MacBook Air M4, windows-boot-air), without a Windows
 * driver: aura reads the SMC's battery keys at EL2 and serves them on a trapped register page that the firmware's
 * ACPI control-method battery (PNP0C0A, BAT0) and AC adapter (ACPI0003, ADP1) read -- Windows' inbox cmbatt.sys
 * does the rest (Settings, the taskbar icon, power plans).
 *
 * The SMC session is aura's own (smc_init at map time). Once open, its mailbox is serviced from hv_tick on the
 * boot CPU (smc_poll every 50 ms: notifications and RTKit's own requests), and the keys are re-read every 5 s.
 * Every key is optional: one that is missing or fails just leaves its field as it was.
 *
 * Page, 32-bit fields at HV_BATT_BASE (units: mA, mAh, mV):
 *   +0x00 present     +0x04 _BST state (bit0 discharging, bit1 charging, bit2 critical)
 *   +0x08 rate (mA)   +0x0c remaining (mAh)   +0x10 voltage (mV)   +0x14 design capacity (mAh)
 *   +0x18 full-charge capacity (mAh)   +0x1c design voltage (mV)   +0x20 cycle count   +0x24 AC online
 *   +0x28 update sequence   +0x2c charge percent (the SMC's own figure, for logs)
 *   +0x30 lid open (1; 0 = closed)   +0x34 lid change count   +0x38 power-button press count
 *
 * The lid switch and the power (Touch ID) button come from the SMC's notifications, which aura turns on
 * (key NTAP = 1) once the session is up: event 0x7203xx00 = lid, xx != 0 closed; 0x7201bbss = button bb
 * (0x06 the MacBook's Touch ID/power button, 0x01 a Mac mini's) in state ss (non-zero pressed). The lid's
 * state at start is key MSLD (non-zero closed). Mu's LID0 (PNP0C0D) and PWRB (PNP0C0C) read the fields;
 * GED0 notifies them when a count moves. Power events (0x71xxxxxx) re-read the battery keys at once.
 * (Event codes and keys: Asahi Linux macsmc-input.c / macsmc.c, "GPL-2.0-only OR MIT", used as facts.)
 */
#include "hv.h"
#include "hv_battery.h"
#ifdef ENABLE_VGIC_MODULE
#include "hv_vgic.h"
#endif
#include "hv_hostsvc.h"
#include "smc.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define KEY(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

enum {
    F_PRESENT, F_STATE, F_RATE, F_REMAIN, F_VOLT, F_DESIGN, F_FULL, F_DVOLT, F_CYCLES, F_AC, F_SEQ, F_PCT,
    F_LID, F_LIDSEQ, F_BTNSEQ, F_N
};

static u32 page[F_N];
static smc_dev_t *batt_smc;
static bool batt_ready;
static u64 last_poll, last_read;
static u32 reads_logged;

static u32 keys_logged;

static void batt_notify(void)
{
#ifdef ENABLE_VGIC_MODULE
    if (hv_vgic3_spi_enabled(HV_BATT_GSIV))
        hv_windows_raise_device_irq_any(HV_BATT_GSIV);
#endif
}

/* A key as a signed integer, whatever its integer type; false when it is missing or not an integer. */
static bool key_int(u32 key, s64 *out)
{
    u8 size = 0;
    u32 type = 0;
    bool log = keys_logged < 12;
    if (smc_key_info(batt_smc, key, &size, &type) || !size || size > 8) {
        if (log) {
            keys_logged++;
            printf("battery: SMC key %c%c%c%c: not available\n", key >> 24, (key >> 16) & 0xff, (key >> 8) & 0xff,
                   key & 0xff);
        }
        return false;
    }
    u8 b[8] = {0};
    if (smc_read(batt_smc, key, b, size))
        return false;
    if (log) {
        keys_logged++;
        u64 raw = 0;
        memcpy(&raw, b, size);
        printf("battery: SMC key %c%c%c%c: type %c%c%c%c size %u raw %#lx\n", key >> 24, (key >> 16) & 0xff,
               (key >> 8) & 0xff, key & 0xff, type >> 24, (type >> 16) & 0xff, (type >> 8) & 0xff, type & 0xff,
               size, (unsigned long)raw);
    }
    u64 u = 0;
    memcpy(&u, b, size);
    switch (type) {
        case KEY('u', 'i', '8', ' '):
        case KEY('f', 'l', 'a', 'g'):
            *out = (u8)u;
            return true;
        case KEY('u', 'i', '1', '6'):
            *out = (u16)u;
            return true;
        case KEY('u', 'i', '3', '2'):
            *out = (u32)u;
            return true;
        case KEY('u', 'i', '6', '4'):
            *out = (s64)u;
            return true;
        case KEY('s', 'i', '8', ' '):
            *out = (s8)u;
            return true;
        case KEY('s', 'i', '1', '6'):
            *out = (s16)u;
            return true;
        case KEY('s', 'i', '3', '2'):
            *out = (s32)u;
            return true;
        case KEY('s', 'i', '6', '4'):
            *out = (s64)u;
            return true;
        case KEY('f', 'l', 't', ' '): {
            float f;
            memcpy(&f, b, 4);
            *out = (s64)f;
            return true;
        }
        default:
            return false;
    }
}

static void batt_read(void)
{
    s64 v, cur = 0;
    bool have_cur = false;
    /* A Mac without a battery (iMac, Mac mini) has no B0FC/B0RM: no battery, always on AC. */
    if (!key_int(KEY('B', '0', 'F', 'C'), &v) && !key_int(KEY('B', '0', 'R', 'M'), &v)) {
        if (page[F_PRESENT] || !page[F_AC]) {
            page[F_PRESENT] = 0;
            page[F_AC] = 1;
            page[F_STATE] = 0;
            page[F_SEQ]++;
            batt_notify();
        }
        return;
    }
    page[F_PRESENT] = 1;
    if (key_int(KEY('B', '0', 'R', 'M'), &v) && v >= 0)
        page[F_REMAIN] = v;
    if (key_int(KEY('B', '0', 'F', 'C'), &v) && v > 0)
        page[F_FULL] = v;
    if (key_int(KEY('B', '0', 'D', 'C'), &v) && v > 0)
        page[F_DESIGN] = v;
    if (key_int(KEY('B', '0', 'A', 'V'), &v) && v > 0)
        page[F_VOLT] = v;
    if (key_int(KEY('B', '0', 'C', 'T'), &v) && v >= 0)
        page[F_CYCLES] = v;
    if (key_int(KEY('B', 'U', 'I', 'C'), &v) && v >= 0 && v <= 100)
        page[F_PCT] = v;
    if (key_int(KEY('B', '0', 'A', 'C'), &v)) { /* average current, mA: negative while discharging */
        cur = v;
        have_cur = true;
    }
    if (!page[F_DVOLT])
        page[F_DVOLT] = page[F_VOLT] ? page[F_VOLT] : 11000;
    if (!page[F_DESIGN])
        page[F_DESIGN] = page[F_FULL];
    /* AC: the charger's input present (CHIS), else "not discharging" */
    bool ac;
    if (key_int(KEY('C', 'H', 'I', 'S'), &v))
        ac = v != 0;
    else
        ac = have_cur && cur >= 0;
    page[F_AC] = ac;
    u32 state = 0;
    if (have_cur && cur < 0)
        state |= 1; /* discharging */
    else if (have_cur && cur > 0)
        state |= 2; /* charging */
    if (page[F_FULL] && page[F_REMAIN] * 100 < page[F_FULL] * 5 && !(state & 2))
        state |= 4; /* critical: under 5 % and not charging */
    page[F_STATE] = state;
    page[F_RATE] = have_cur ? (u32)(cur < 0 ? -cur : cur) : 0;
    page[F_SEQ]++;
    /* Tell Windows (Mu's GED -> Notify BAT0/ADP1) when the state, AC or the charge in whole percent moved. */
    static u32 last_state = ~0u, last_ac = ~0u, last_pm = ~0u;
    u32 pm = page[F_FULL] ? page[F_REMAIN] * 100 / page[F_FULL] : 0;
    if (state != last_state || page[F_AC] != last_ac || pm != last_pm) {
        last_state = state;
        last_ac = page[F_AC];
        last_pm = pm;
        batt_notify();
    }
    if (reads_logged++ < 3)
        printf("battery: %u/%u mAh (design %u), %u mV, %d mA, %u cycles, AC %u, SMC %u%%, state %#x\n",
               page[F_REMAIN], page[F_FULL], page[F_DESIGN], page[F_VOLT], (int)cur, page[F_CYCLES], page[F_AC],
               page[F_PCT], page[F_STATE]);
}

static bool handle_batt(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);
    u64 off = addr - HV_BATT_BASE;
    if (!write)
        *val = off / 4 < F_N ? page[off / 4] : 0;
    return true;
}

void hv_map_battery_t8132(void)
{
    if (chip_id != T8132 || batt_ready)
        return;
    page[F_LID] = 1; /* open unless the SMC says otherwise: a "closed" lid would let Windows act on it */
    if (hv_map_hook(HV_BATT_BASE, handle_batt, HV_BATT_SIZE) < 0) {
        printf("battery: cannot map the page at %#lx\n", (unsigned long)HV_BATT_BASE);
        return;
    }
    batt_smc = smc_shared();
    if (!batt_smc) {
        printf("battery: no SMC session; Windows will see no battery\n");
        return; /* the page stays all zeros: BAT0 reports "not present" */
    }
    batt_ready = true;
    batt_read();
    s64 v;
    if (key_int(KEY('M', 'S', 'L', 'D'), &v))
        page[F_LID] = v ? 0 : 1;
    int nt = smc_write_flag(batt_smc, KEY('N', 'T', 'A', 'P'), true);
    printf("battery: page at %#lx, SMC session up; lid %s, notifications %s\n", (unsigned long)HV_BATT_BASE,
           page[F_LID] ? "open" : "closed", nt ? "NOT enabled" : "on");
}

void hv_battery_tick(void)
{
    if (!batt_ready || smp_id() != boot_cpu_idx)
        return;
    u64 f = mrs(CNTFRQ_EL0), now = mrs(CNTPCT_EL0);
    if (!f || now - last_poll < f / 20)
        return;
    last_poll = now;
    smc_poll(batt_smc);
    u32 ev;
    bool notify = false, reread = false;
    while (smc_next_event(batt_smc, &ev)) {
        u32 type = ev >> 16, d1 = (ev >> 8) & 0xff, d2 = ev & 0xff;
        if (type == 0x7203) { /* lid */
            u32 open = d1 ? 0 : 1;
            if (open != page[F_LID]) {
                page[F_LID] = open;
                page[F_LIDSEQ]++;
                notify = true;
                printf("battery: lid %s\n", open ? "opened" : "closed");
            }
        } else if (type == 0x7201) { /* buttons */
            if ((d1 == 0x06 || d1 == 0x01) && d2) {
                page[F_BTNSEQ]++;
                notify = true;
                printf("battery: power button pressed\n");
            }
        } else if ((type >> 8) == 0x71) {
            reread = true; /* charger / battery event: read the keys now instead of within 5 s */
        }
    }
    /* the host's "power button" (aura_ctl power): the same event Windows gets from the real one */
    static bool host_btn_seen;
    static u32 host_btn;
    struct hostsvc_shared *hs = hv_hostsvc_shared();
    if (hs) {
        if (!host_btn_seen) {
            host_btn = hs->power_button;
            host_btn_seen = true;
        } else if (hs->power_button != host_btn) {
            host_btn = hs->power_button;
            page[F_BTNSEQ]++;
            notify = true;
            printf("battery: power button pressed (from the host)\n");
        }
    }
    if (notify)
        batt_notify();
    if (reread || now - last_read >= 5 * f) {
        last_read = now;
        batt_read();
    }
}
