/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_HOSTSVC_H
#define HV_WINDOWS_HOSTSVC_H

#include "types.h"

struct exc_info;

/*
 * Host services for the Windows personality: what the Mac on the other end of the proxy cable can do
 * for the guest while it runs.
 *
 *   1. Disk backing.  The emulated USB mass-storage disks (hv_xhci.c) can be backed by image files on
 *      the Mac.  A disk read/write is a synchronous EL2 -> host request carried by one HV_HOSTSVC event
 *      (the HV_XFER pattern): hv_exc_proxy() rendezvouses every vCPU, suspends the HV watchdog and
 *      charges the round trip to stolen time, so the guest never sees the wall-clock cost.
 *
 *   2. Control channel.  The host cannot talk to the proxy while the guest runs unless EL2 stops to
 *      listen: any byte arriving on the proxy port makes hv_tick() raise HV_USER_INTERRUPT.  In
 *      Windows mode that event used to abort the guest.  It now carries a pointer to the shared block
 *      below; the host uses the event to read the screen and to queue key reports, which EL2 delivers
 *      to the emulated keyboard when the event returns.
 *
 * `struct hostsvc_shared` is the one ABI object.  The host finds it with P_HV_WINDOWS_HOSTSVC and
 * mirrors the layout in proxyclient/aura/hv/hostsvc.py -- keep them in step, bump HOSTSVC_VERSION.
 */

#define HOSTSVC_MAGIC 0x43565348u /* 'HSVC' little-endian */
#define HOSTSVC_VERSION 5
#define HOSTSVC_MAX_DISKS 2
#define HOSTSVC_MAX_KEYS 24
#define HOSTSVC_MAX_MOUSE 16
#define HOSTSVC_DISK_RO 0x1u
#define HOSTSVC_DISK_CDROM 0x2u /* present as a DVD-ROM drive (ISO image, 2048-byte blocks) */

/* EL2 -> host request ops (struct hostsvc_req.op) */
#define HOSTSVC_OP_DISK_READ 1  /* host fills [buf, buf+len) with image bytes at off */
#define HOSTSVC_OP_DISK_WRITE 2 /* host stores [buf, buf+len) at off */
#define HOSTSVC_OP_DISK_WRITEV 3 /* gather write: off = EL2 address of `count` {u64 off, u64 len} entries, buf holds
                                   the runs back to back (len bytes in all) */

#define HOSTSVC_ST_OK 0u
#define HOSTSVC_ST_IO 5u
/* EL2 pre-fills this; a host that died mid-request reads as "failed", never as "done". */
#define HOSTSVC_ST_POISON 0xdead0001u

struct hostsvc_req {
    u32 op;
    u32 status;
    u32 disk;
    u32 count; /* HOSTSVC_OP_DISK_WRITEV: number of entries */
    u64 off;
    u64 len;
    u64 buf; /* EL2 address of the bounce buffer (identity mapped) */
    u64 result;
};

struct hostsvc_shared {
    u32 magic;
    u32 version;

    /* host -> EL2, written before the guest starts */
    u64 disk_bytes[HOSTSVC_MAX_DISKS]; /* 0 = no host disk in this slot */
    u32 disk_flags[HOSTSVC_MAX_DISKS];

    /* EL2 -> host, refreshed before every control event */
    u64 fb_base; /* the guest's BGRA shadow; EL2 has just cleaned its cache lines to the PoC */
    u32 fb_width;
    u32 fb_height;
    u32 fb_stride_bytes;
    u32 fb_valid;
    u64 counter;
    u64 cntfrq;
    u32 events;
    u32 keys_dropped;

    /* host -> EL2, consumed when the control event returns */
    u32 nkeys;
    u32 flags;
    u8 keys[HOSTSVC_MAX_KEYS][8]; /* HID boot-keyboard reports */

    /* v2, host -> EL2, consumed when the control event returns */
    u32 nmouse;
    u32 led_cmd;  /* HOSTSVC_LED_*: act on the real keyboard's LEDs */
    u32 led_bits; /* HOSTSVC_LED_SET: HID LED bits (bit0 NumLock, bit1 CapsLock, bit2 ScrollLock) */
    u32 led_ms;   /* HOSTSVC_LED_PULSE: how long Caps Lock stays lit */
    u8 mouse[HOSTSVC_MAX_MOUSE][4]; /* HID mouse reports {buttons, dx, dy, wheel} */

    /* v3, host -> EL2, written before the MTP bring-up (hv.init()): the trackpad's multitouch firmware blob
     * (tools/make_tpmtfw.py output without its 32-byte HIDF header). The MTP reads it by DMA after
     * CMD_SEND_FIRMWARE, so mtp_handoff.c maps it into the MTP's DART. */
    u64 tpfw_buf; /* EL2 buffer, 16 KiB aligned, tpfw_cap bytes: EL2 allocates it, the host fills it */
    u32 tpfw_cap;
    u32 tpfw_len;       /* blob length; 0 = no firmware supplied */
    u32 tpfw_iface_off; /* blob offset of the interface-number placeholder byte */
    u32 tpfw_pad;

    /* v4, host -> EL2, live: trackpad speed. Device units (~95 per mm) per mouse count (bigger = slower) and per
     * wheel notch; 0 = the built-in default. */
    u32 tp_div;
    u32 tp_wheel_div;
    u32 power_button; /* host -> EL2, live: each increment is one press of the power button (hv_battery.c) */
    u32 tp_spare;
};

#define HOSTSVC_TPFW_CAP (192u << 10)

#define HOSTSVC_LED_NONE 0
#define HOSTSVC_LED_SET 1   /* hold led_bits (the guest's next LED report overrides it) */
#define HOSTSVC_LED_PULSE 2 /* light Caps Lock for led_ms, then back to the guest's state */

struct hostsvc_shared *hv_hostsvc_shared(void);

/* Synchronous disk I/O against the host image for `disk`. Returns true only if the host said OK. */
bool hv_hostsvc_disk_io(struct exc_info *ctx, u32 disk, bool write, u64 off, void *buf, u64 len);

/* One request that writes `count` runs ({u64 off, u64 len} entries in `ents`, data back to back in `buf`, `total`
 * bytes) to the host image.  Returns true only if the host stored all of it. */
bool hv_hostsvc_disk_writev(struct exc_info *ctx, u32 disk, const void *ents, u32 count, void *buf, u64 total);

/* Bracket the HV_USER_INTERRUPT event raised from hv_tick_host_io(). */
struct hostsvc_shared *hv_hostsvc_before_interrupt(void);
void hv_hostsvc_after_interrupt(void);

#endif
