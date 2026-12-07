/* SPDX-License-Identifier: MIT */

#include "hv_hostsvc.h"
#include "hv.h"
#include "hv_xhci.h"
#include "malloc.h"
#include "mtp_handoff.h"
#include "string.h"
#include "utils.h"

static struct hostsvc_shared hostsvc_state = {
    .magic = HOSTSVC_MAGIC,
    .version = HOSTSVC_VERSION,
};

struct hostsvc_shared *hv_hostsvc_shared(void)
{
    if (!hostsvc_state.tpfw_buf) {
        /* The trackpad firmware lands here (host fills it before hv.init(), the MTP bring-up maps it). */
        void *buf = memalign(SZ_16K, HOSTSVC_TPFW_CAP);
        if (buf) {
            memset(buf, 0, HOSTSVC_TPFW_CAP);
            hostsvc_state.tpfw_buf = (u64)buf;
            hostsvc_state.tpfw_cap = HOSTSVC_TPFW_CAP;
        }
    }
    return &hostsvc_state;
}

bool hv_hostsvc_disk_io(struct exc_info *ctx, u32 disk, bool write, u64 off, void *buf, u64 len)
{
    struct hostsvc_req req = {
        .op = write ? HOSTSVC_OP_DISK_WRITE : HOSTSVC_OP_DISK_READ,
        .status = HOSTSVC_ST_POISON,
        .disk = disk,
        .off = off,
        .len = len,
        .buf = (u64)buf,
    };

    hv_exc_proxy(ctx, START_HV, HV_HOSTSVC, &req);
    return req.status == HOSTSVC_ST_OK && req.result == len;
}

bool hv_hostsvc_disk_writev(struct exc_info *ctx, u32 disk, const void *ents, u32 count, void *buf, u64 total)
{
    struct hostsvc_req req = {
        .op = HOSTSVC_OP_DISK_WRITEV,
        .status = HOSTSVC_ST_POISON,
        .disk = disk,
        .count = count,
        .off = (u64)ents,
        .len = total,
        .buf = (u64)buf,
    };

    hv_exc_proxy(ctx, START_HV, HV_HOSTSVC, &req);
    return req.status == HOSTSVC_ST_OK && req.result == total;
}

struct hostsvc_shared *hv_hostsvc_before_interrupt(void)
{
    struct hostsvc_shared *s = &hostsvc_state;
    u64 base;
    u32 w, h, stride;

    if (hv_fb_describe(&base, &w, &h, &stride)) {
        /* The host reads the shadow with plain loads through the proxy: make the guest's latest
         * writes visible in DRAM first. */
        hv_fb_flush_shadow();
        s->fb_base = base;
        s->fb_width = w;
        s->fb_height = h;
        s->fb_stride_bytes = stride;
        s->fb_valid = 1;
    } else {
        s->fb_valid = 0;
    }
    s->counter = mrs(CNTPCT_EL0);
    s->cntfrq = mrs(CNTFRQ_EL0);
    s->events++;
    return s;
}

void hv_hostsvc_after_interrupt(void)
{
    struct hostsvc_shared *s = &hostsvc_state;
    u32 n = s->nkeys;

    if (n > HOSTSVC_MAX_KEYS) {
        s->keys_dropped += n - HOSTSVC_MAX_KEYS;
        n = HOSTSVC_MAX_KEYS;
    }
    s->nkeys = 0;
    for (u32 i = 0; i < n; i++)
        hv_xhci_key_report(s->keys[i]);
    if (n)
        printf("HV: host injected %u key report(s)\n", n);

    u32 m = s->nmouse;
    if (m > HOSTSVC_MAX_MOUSE) {
        s->keys_dropped += m - HOSTSVC_MAX_MOUSE;
        m = HOSTSVC_MAX_MOUSE;
    }
    s->nmouse = 0;
    for (u32 i = 0; i < m; i++)
        hv_xhci_mouse_report(s->mouse[i]);
    if (m)
        printf("HV: host injected %u mouse report(s)\n", m);

    u32 cmd = s->led_cmd;
    s->led_cmd = HOSTSVC_LED_NONE;
    if (cmd == HOSTSVC_LED_SET)
        hv_windows_mtp_kbd_led_host(false, (u8)s->led_bits, 0);
    else if (cmd == HOSTSVC_LED_PULSE)
        hv_windows_mtp_kbd_led_host(true, 0x02, s->led_ms);
}
