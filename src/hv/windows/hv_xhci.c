/* SPDX-License-Identifier: MIT */
/*
 * Emulated xHCI host controller for the Windows guest, driven with Windows' inbox
 * usbxhci/usbhub3 drivers (no injected driver).  aura traps the controller's MMIO window
 * (hv_map_hook, the hv_virtio.c pattern), emulates the register file and the xHCI rings in
 * guest RAM, and presents TWO USB devices:
 *
 *   port 1  USB-HID boot keyboard (hidusb/kbdhid) -- fed by the DockChannel/MTP reader as HID
 *           reports on its interrupt-IN endpoint; Windows' LED requests (Caps Lock) are
 *           forwarded to the real keyboard.
 *   port 2  USB mass-storage disk (usbstor/disk, Bulk-Only Transport + SCSI) backed by a RAM
 *           buffer (first milestone: proves Windows can see and use a disk; a host-backed
 *           store replaces the buffer next).  Set XHCI_ENABLE_MSC to 0 for the keyboard-only
 *           (one port, one slot) controller of the earlier builds.
 *
 * Windows' usbxhci completes every transfer with an EVENT DATA TRB (type 7) appended to the TD,
 * not with IOC on the data TRBs; each TD must be answered with a Transfer Event whose pointer is
 * that TRB's own param (a driver cookie) with the ED bit set.
 *
 * References: xHCI 1.2 spec (register layout, TRB rings), USB Mass Storage Bulk-Only Transport
 * 1.0, SPC/SBC (SCSI), QEMU hw/usb/hcd-xhci.c.
 */

#include "hv_xhci.h"
#include "hv_ptp_desc.h"
#include "hv_vnvme.h"
#include "nvme.h"
#include "heapblock.h"
#include "hv_hostsvc.h"
#include "mtp_handoff.h"

#include "aic.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "string.h"
#include "utils.h"

/* Present the mass-storage disk on port 2 (0 = keyboard-only controller). */
#define XHCI_ENABLE_MSC 1

/* ---- Capability registers (read-only; base + 0x00) ---------------------- */
#define XHCI_CAPLENGTH 0x00 /* [7:0] caplength, [31:16] HCIVERSION */
#define XHCI_HCSPARAMS1 0x04
#define XHCI_HCSPARAMS2 0x08
#define XHCI_HCSPARAMS3 0x0c
#define XHCI_HCCPARAMS1 0x10
#define XHCI_DBOFF 0x14
#define XHCI_RTSOFF 0x18
#define XHCI_HCCPARAMS2 0x1c

#define XHCI_CAPLEN 0x20         /* operational regs start here */
#define XHCI_HCIVERSION 0x0110   /* xHCI 1.1 */
#define XHCI_RTSOFF_VAL 0x0600   /* runtime registers (past operational + the port register sets) */
#define XHCI_DBOFF_VAL 0x0800    /* doorbell array */
#define XHCI_XECP_DWORDS 0x400   /* extended-capabilities, dwords from base = 0x1000 bytes */
#define XHCI_MMIO_SIZE 0x2000
#define XHCI_PEND_MAX 4096 /* software overflow queue for events (see struct xhci_dev) */

/* ---- Operational registers (base + CAPLEN) ------------------------------ */
#define XHCI_USBCMD 0x00
#define XHCI_USBSTS 0x04
#define XHCI_PAGESIZE 0x08
#define XHCI_DNCTRL 0x14
#define XHCI_CRCR 0x18 /* 64-bit */
#define XHCI_DCBAAP 0x30 /* 64-bit */
#define XHCI_CONFIG 0x38
#define XHCI_PORTREGS 0x400 /* port register sets, 0x10 bytes each: PORTSC, PORTPMSC, PORTLI, PORTHLPMC */

#define USBCMD_RS BIT(0)
#define USBCMD_HCRST BIT(1)
#define USBCMD_INTE BIT(2)
#define USBCMD_HSEE BIT(3)

#define USBSTS_HCH BIT(0)   /* HCHalted */
#define USBSTS_HSE BIT(2)   /* host system error */
#define USBSTS_EINT BIT(3)  /* event interrupt */
#define USBSTS_PCD BIT(4)   /* port change detect */
#define USBSTS_CNR BIT(11)  /* controller not ready */

#define CRCR_RCS BIT(0)     /* ring cycle state */
#define CRCR_CRR BIT(3)     /* command ring running */
#define CRCR_PTR_MASK (~0x3fULL)

/* PORTSC */
#define PORTSC_CCS BIT(0)   /* current connect status */
#define PORTSC_PED BIT(1)   /* port enabled/disabled */
#define PORTSC_PR BIT(4)    /* port reset */
#define PORTSC_PLS_SHIFT 5
#define PORTSC_PLS_MASK (0xfULL << PORTSC_PLS_SHIFT)
#define PORTSC_PP BIT(9)    /* port power */
#define PORTSC_SPEED_SHIFT 10
#define PORTSC_SPEED_FS (1 << PORTSC_SPEED_SHIFT)   /* full speed */
#define PORTSC_SPEED_HS (3 << PORTSC_SPEED_SHIFT)   /* high speed */
#define PORTSC_CSC BIT(17)  /* connect status change */
#define PORTSC_PEC BIT(18)
#define PORTSC_PRC BIT(21)  /* port reset change */
/* write-1-to-clear change bits */
#define PORTSC_RW1C (PORTSC_CSC | PORTSC_PEC | PORTSC_PRC)
/* bits the guest may set (RW); the rest are RO/RW1C handled explicitly */
#define PORTSC_RW (PORTSC_PP | PORTSC_PR)

/* ---- Runtime registers (base + RTSOFF) ---------------------------------- */
#define XHCI_MFINDEX 0x00
#define XHCI_IR0 0x20       /* interrupter 0 */
#define IR_IMAN 0x00
#define IR_IMOD 0x04
#define IR_ERSTSZ 0x08
#define IR_ERSTBA 0x10      /* 64-bit */
#define IR_ERDP 0x18        /* 64-bit */
#define IMAN_IP BIT(0)      /* interrupt pending */
#define IMAN_IE BIT(1)      /* interrupt enable */

/* ---- TRB (Transfer Request Block), 16 bytes ----------------------------- */
struct xhci_trb {
    u64 param;
    u32 status;
    u32 control;
};

#define TRB_C BIT(0)        /* cycle bit */
#define TRB_TYPE_SHIFT 10
#define TRB_TYPE(c) (((c) >> TRB_TYPE_SHIFT) & 0x3f)
#define TRB_SET_TYPE(t) ((t) << TRB_TYPE_SHIFT)

#define TRB_LINK 6
#define TRB_ENABLE_SLOT 9
#define TRB_DISABLE_SLOT 10
#define TRB_ADDRESS_DEVICE 11
#define TRB_CONFIGURE_ENDPOINT 12
#define TRB_EVALUATE_CONTEXT 13
#define TRB_STOP_ENDPOINT 15
#define TRB_SET_TR_DEQUEUE 16
#define TRB_RESET_DEVICE 17
#define TRB_NOOP_CMD 23
#define TRB_TRANSFER_EVENT 32
#define TRB_CMD_COMPLETION 33
#define TRB_PORT_STATUS_CHANGE 34
#define TRB_HOST_CONTROLLER_EVENT 37

#define TRB_NORMAL 1
#define TRB_SETUP_STAGE 2
#define TRB_DATA_STAGE 3
#define TRB_STATUS_STAGE 4
#define TRB_EVENT_DATA 7      /* Event Data TRB: completion carries its param as the event cookie */
#define TRB_EV_ED BIT(2)      /* Transfer Event control: ED = event param is Event Data, not a TRB ptr */
#define TRB_IOC BIT(5)        /* interrupt on completion */
#define TRB_CH BIT(4)         /* chain: the TD continues in the next TRB */
#define TRB_ISP BIT(2)        /* interrupt on short packet */
#define TRB_IDT BIT(6)        /* immediate data: the TRB's param field IS the data */
#define TRB_DIR_IN BIT(16)    /* data-stage direction: 1 = device->host */
/* completion codes */
#define CC_SUCCESS 1
#define CC_SHORT_PACKET 13

struct xhci_erst_entry {
    u64 base;
    u32 size;
    u32 rsvd;
};

/* A producer/consumer transfer ring as seen by this (consumer) emulation. */
struct xhci_ring {
    u64 ptr;   /* dequeue pointer (guest physical == EL2 identity map) */
    bool cs;   /* consumer cycle state */
};

enum xhci_dev_kind { DEV_NONE = 0, DEV_KBD, DEV_MSC, DEV_MOUSE };

/* The trackpad device's touchpad state (port 2; see the descriptors below) */
static u8 ptp_input_mode;       /* feature 5: 0 mouse, 3 touchpad (any other value = mouse) */
static u8 ptp_select = 3;       /* feature 6: bit 0 surface switch, bit 1 button switch */

/* Port 1 = keyboard, port 2 = mouse, ports 3.. = mass-storage disks (at most HOSTSVC_MAX_DISKS). */
#define XHCI_MAX_SLOTS 4
#define XHCI_MAX_PORTS 4
#define XHCI_PORT_KBD 1
#define XHCI_PORT_MOUSE 2
#define XHCI_PORT_DISK0 3
#define DCI_EP0 1
/* Device context index = 2*epnum + (IN ? 1 : 0): EP1 IN = 3, EP2 OUT = 4. */
#define DCI_KBD_INT_IN 3
#define DCI_MSC_BULK_IN 3
#define DCI_MSC_BULK_OUT 4

/* ---- Mass storage (Bulk-Only Transport) state --------------------------- */
#define MSC_BLOCK 512u
#define MSC_DISK_BYTES (32ULL << 20) /* first milestone: 32 MiB RAM disk */

enum msc_phase { MSC_IDLE = 0, MSC_DATA_IN, MSC_DATA_OUT, MSC_STATUS };

struct vdisk;

struct msc_state {
    struct vdisk *vd;  /* the disk this device presents */
    enum msc_phase phase;
    u32 tag;           /* dCBWTag, echoed in the CSW */
    u32 host_len;      /* dCBWDataTransferLength */
    bool dir_in;       /* bmCBWFlags bit 7 */
    u8 status;         /* bCSWStatus: 0 good, 1 failed */
    bool from_disk;    /* DATA_IN data comes from the disk (else resp[]) */
    bool to_disk;      /* DATA_OUT data goes to the disk */
    bool zero_fill;    /* unsupported command: pad the data phase with zeros */
    u64 disk_off;      /* current byte offset into the disk */
    u32 data_left;     /* device-side data bytes still to move */
    u32 moved;         /* data bytes actually moved this command (CSW residue = host_len - moved) */
    u8 resp[64];
    u32 resp_len, resp_pos;
    u8 sense_key, asc, ascq;
};

/*
 * One virtual disk behind a mass-storage device.  Either a RAM disk (the fallback when the host
 * attached no image) or an image file on the Mac, reached through hv_hostsvc_disk_io().
 *
 * Host-backed disks sit behind two small structures, because one proxy round trip costs ~10 ms plus
 * the transfer: Windows' usbstor hands the controller a transfer as one TRB per physical page (4 KiB)
 * and an RPC per TRB would crawl.
 *   - reads: a direct-mapped cache of 64 KiB lines, filled by one RPC per run of missing lines, with
 *     read-ahead when the access pattern is sequential;
 *   - writes: a write-behind buffer that gathers one SCSI WRITE's TRBs and is flushed to the host
 *     before the command's CSW is returned, so a "good" status always means the host has the data.
 */
#define VD_LINE (64u << 10)
#define VD_LINES 128u    /* 8 MiB of read cache per disk */
#define VD_RA_LINES 8u   /* sequential read-ahead: 512 KiB per RPC */
/*
 * Write-back cache for host-backed writable disks: 4 KiB pages, direct-mapped by page number, up to 16 MiB
 * (less if the heap is short: the allocator panics rather than failing).  A guest
 * WRITE is acknowledged as soon as it is in the cache; dirty pages go to the Mac in runs of up to 1 MiB when the
 * guest goes quiet (a few hundred ms), at least every 2 s, on SYNCHRONIZE CACHE, on a slot collision and when the
 * cache is three-quarters full.  Reads see dirty data (overlaid on the clean read cache).  A reset of the Air loses
 * what is still dirty -- fine for the throw-away install this was built for.
 */
#define WP_SHIFT 12
#define WP_SIZE (1u << WP_SHIFT)
#define WP_PAGES_MAX 4096u   /* 16 MiB */
#define WP_PAGES_FLOOR 256u  /* 1 MiB: what the old write-behind buffer took; the disk is never dropped for want of cache */
#define WP_RUN_MAX 256u      /* longest run sent to the Mac in one RPC: 1 MiB */
#define WP_HEAP_RESERVE (64u << 20) /* heap that must stay free after the cache: the next disk's read cache, the
                                     * 21 MiB framebuffer shadow and the MTP/DART state allocated later */

/* One run of a gathered write-back flush: `len` bytes for image offset `off`, taken from the staging buffer in order. */
struct wg_ent {
    u64 off;
    u64 len;
};

struct vdisk {
    u32 idx;   /* host disk index (HOSTSVC ABI) */
    bool host; /* image on the Mac; else RAM */
    u64 ans_lba0;   /* nonzero: disk bytes [ans_off, ans_off + ans_blocks * 4 KiB) live on the internal SSD */
    u64 ans_blocks; /*   from this 4 KiB LBA on (hv_xhci_set_ans_disk); the rest stays on the Mac */
    u64 ans_off;
    bool ro;
    bool cdrom; /* presents itself as a DVD-ROM drive (an ISO), 2048-byte blocks */
    u32 block;  /* logical block size: 512 for a disk, 2048 for the DVD */
    u64 bytes;
    u8 *ram;
    u8 *rc_data;
    u64 *rc_tag; /* cached line number + 1; 0 = empty */
    u64 last_end;
    u8 *wp_data; /* wp_pages * WP_SIZE */
    u64 *wp_tag; /* page number + 1; 0 = clean slot */
    u32 wp_pages, wp_dirty;
    u8 *wg_stage;           /* wp_pages * WP_SIZE: dirty runs copied back to back, sent to the host in ONE request */
    struct wg_ent *wg_ents; /* wp_pages entries */
    u32 *wg_slot, *wg_pages; /* per entry: first cache slot and page count, to retire the run after the host took it */
    bool wg_off;             /* the host refused a gathered write once: use one request per run from now on */
    u64 wp_last_write, wp_last_flush;
    u64 rd_rpc, wr_rpc, rd_bytes, wr_bytes;
    u64 rd_ticks, wr_ticks; /* time spent in host RPCs (CNTPCT ticks) */
    u64 stat_next, stat_rd_rpc, stat_wr_rpc; /* periodic console report */
};

static struct vdisk vdisks[HOSTSVC_MAX_DISKS];
static u32 nvdisks;

struct xhci_slot {
    bool enabled;
    bool addressed;
    enum xhci_dev_kind kind;
    u8 port;                   /* root-hub port number, 1-based */
    u64 dev_ctx;               /* output device context (DCBAAP[slot]) */
    struct xhci_ring ep[32];   /* transfer rings by DCI; [DCI_EP0] is the control ring */
    u64 setup;                 /* last EP0 Setup-stage packet */
    struct msc_state msc;
};

struct xhci_dev {
    u64 base;
    int irq;
    u32 nslots;
    u32 nports;

    /* operational register state */
    u32 usbcmd;
    u32 usbsts;
    u32 dnctrl;
    u64 crcr;      /* command ring control + dequeue pointer */
    u64 dcbaap;    /* device context base-address array pointer */
    u32 config;
    u32 portsc[XHCI_MAX_PORTS];

    /* runtime / interrupter 0 */
    u32 iman;
    u32 imod;
    u32 erstsz;
    u64 erstba;
    u64 erdp;

    /* command ring dequeue cursor */
    u64 cmd_ring;
    bool cmd_ccs;  /* consumer cycle state */

    /* event ring producer cursor */
    u64 er_ptr;    /* current segment base */
    u32 er_size;   /* entries in current segment */
    u32 er_idx;    /* producer index within segment */
    bool er_pcs;   /* producer cycle state */

    /* Events that did not fit because the guest had not yet advanced ERDP (an xHC must never overwrite events the
     * guest has not consumed: a lost transfer event is a lost I/O completion).  Drained when ERDP moves. */
    struct xhci_pending_ev {
        u64 param;
        u32 status, control;
    } pend[XHCI_PEND_MAX];
    u32 pend_head, pend_count;
    u32 pend_peak;      /* statistics */
    u64 pend_queued;
    u64 pend_dropped;

    struct xhci_slot slot[XHCI_MAX_SLOTS + 1]; /* indexed by slot id (1-based) */

    bool verbose;
};

/* Only one controller for now. */
static struct xhci_dev *the_xhci;

/* Read the 64-bit ERST entry 0 to (re)load the event-ring producer state. */
static void xhci_load_event_ring(struct xhci_dev *x)
{
    if (!x->erstba || !x->erstsz)
        return;
    struct xhci_erst_entry *e = (void *)x->erstba;
    x->er_ptr = e->base & ~0x3fULL;
    x->er_size = e->size;
    x->er_idx = 0;
    x->er_pcs = true;
    x->pend_head = x->pend_count = 0;
}

/* Index of the next event TRB the guest will read, from the ERDP it last wrote (0 if ERDP is outside the segment). */
static u32 er_consumer_idx(struct xhci_dev *x)
{
    u64 p = x->erdp & ~0xfULL;
    if (!x->er_ptr || p < x->er_ptr)
        return 0;
    u64 idx = (p - x->er_ptr) / sizeof(struct xhci_trb);
    return idx < x->er_size ? (u32)idx : 0;
}

/* Room for one more event without catching up with the guest's dequeue pointer (one TRB always stays free). */
static bool er_has_room(struct xhci_dev *x)
{
    u32 next = x->er_idx + 1 >= x->er_size ? 0 : x->er_idx + 1;
    return next != er_consumer_idx(x);
}

static void er_put(struct xhci_dev *x, u64 param, u32 status, u32 control)
{
    struct xhci_trb *trb = (struct xhci_trb *)x->er_ptr + x->er_idx;
    trb->param = param;
    trb->status = status;
    trb->control = (control & ~TRB_C) | (x->er_pcs ? TRB_C : 0);
    dc_cvac_range(trb, sizeof(*trb));

    if (++x->er_idx >= x->er_size) {
        x->er_idx = 0;
        x->er_pcs = !x->er_pcs; /* single-segment ERST: wrap + flip cycle */
    }
}

static void er_kick(struct xhci_dev *x, u32 control)
{
    x->usbsts |= USBSTS_EINT;
    if (x->iman & IMAN_IE) {
        x->iman |= IMAN_IP;
        /* Signal the guest for every event; delivery goes through the standalone
         * emulated-GICv3 CPU interface (IRQL/PMR-gated) and Windows drains the
         * whole event ring per interrupt (idempotent). */
        static u32 ev_log_count;
        if (++ev_log_count <= 8)
            printf("xhci: event ctrl=%#x er_idx=%u -> raise GSIV %d (#%u)\n", control, x->er_idx, x->irq,
                   ev_log_count);
        else if (ev_log_count == 9)
            printf("xhci: event raises >8, suppressing per-event log\n");
        hv_windows_raise_device_irq(x->irq);
    }
}

/* Move queued events into the ring while the guest has made room; called when ERDP moves. */
static void xhci_drain_pending(struct xhci_dev *x)
{
    u32 moved = 0, last_control = 0;
    while (x->pend_count && x->er_ptr && x->er_size && er_has_room(x)) {
        struct xhci_pending_ev *e = &x->pend[x->pend_head];
        last_control = e->control;
        er_put(x, e->param, e->status, e->control);
        x->pend_head = (x->pend_head + 1) % XHCI_PEND_MAX;
        x->pend_count--;
        moved++;
    }
    if (moved)
        er_kick(x, last_control);
}

/* Enqueue one event TRB onto the event ring and raise the interrupter.  Never overwrites an event the guest has
 * not consumed: when the ring is full the event waits in a software queue until the guest advances ERDP. */
static void xhci_raise_event(struct xhci_dev *x, u64 param, u32 status, u32 control)
{
    if (!x->er_ptr || !x->er_size)
        return;
    if (x->pend_count || !er_has_room(x)) { /* keep order: nothing may jump the queue */
        if (x->pend_count >= XHCI_PEND_MAX) {
            if (!x->pend_dropped++)
                printf("xhci: event queue overflow, dropping events (guest not consuming the event ring)\n");
        } else {
            struct xhci_pending_ev *e = &x->pend[(x->pend_head + x->pend_count) % XHCI_PEND_MAX];
            e->param = param;
            e->status = status;
            e->control = control;
            x->pend_count++;
            x->pend_queued++;
            if (x->pend_count > x->pend_peak)
                x->pend_peak = x->pend_count;
            if (x->pend_queued <= 3 || (x->pend_queued & 0xff) == 0)
                printf("xhci: event ring full: %u queued (%lu so far; guest ERDP idx %u, producer %u of %u)\n",
                       x->pend_count, (unsigned long)x->pend_queued, er_consumer_idx(x), x->er_idx, x->er_size);
        }
        er_kick(x, control); /* wake the guest so it consumes and moves ERDP */
        return;
    }
    er_put(x, param, status, control);
    er_kick(x, control);
}

/* Transfer Event for slot/endpoint `dci`.  `ed`: param is an Event Data cookie, else a TRB address. */
static void xfer_event(struct xhci_dev *x, u32 sid, u32 dci, u64 param, u32 cc, u32 len, bool ed)
{
    u32 ctrl = TRB_SET_TYPE(TRB_TRANSFER_EVENT) | (dci << 16) | (sid << 24) | (ed ? TRB_EV_ED : 0);
    xhci_raise_event(x, param, (cc << 24) | (len & 0xffffff), ctrl);
}

/* The next TRB the producer has published on `r` (following Link TRBs), or NULL if none yet. */
static struct xhci_trb *ring_peek(struct xhci_ring *r)
{
    for (int guard = 0; guard < 8; guard++) {
        if (!r->ptr)
            return NULL;
        struct xhci_trb *t = (struct xhci_trb *)r->ptr;
        if (((t->control & TRB_C) != 0) != r->cs)
            return NULL;
        if (TRB_TYPE(t->control) != TRB_LINK)
            return t;
        r->ptr = t->param & ~0xfULL;
        if (t->control & BIT(1))
            r->cs = !r->cs;
    }
    return NULL;
}

static void ring_advance(struct xhci_ring *r)
{
    r->ptr += sizeof(struct xhci_trb);
}

/* xHCI 32-byte contexts as 8-dword blocks. Input context: input-control context
 * then slot(DCI0) + endpoint(DCI n) contexts at dword 8*(n+1). The device context
 * has no input-control context: slot(DCI0)+endpoint(DCI n) at dword 8*n. */
static void xhci_copy_ctx(u32 *dst, const u32 *src)
{
    for (int i = 0; i < 8; i++)
        dst[i] = src[i];
}

/* Address Device: copy slot + EP0 contexts from the input context into the
 * slot's device context, latch the EP0 transfer-ring dequeue pointer, bind the
 * emulated device by the root-hub port in the slot context (port 1 keyboard,
 * port 2 disk), mark addressed. (We emulate the device, so BSR/SET_ADDRESS is
 * just accepted.) */
static void xhci_address_device(struct xhci_dev *x, u32 sid, u64 input_ctx)
{
    if (!x->dcbaap || sid == 0 || sid > x->nslots)
        return;
    struct xhci_slot *s = &x->slot[sid];
    u64 *dcbaa = (u64 *)x->dcbaap;
    s->dev_ctx = dcbaa[sid] & ~0x3fULL;
    if (!s->dev_ctx)
        return;
    u32 *in = (u32 *)input_ctx;
    u32 *dc = (u32 *)s->dev_ctx;
    xhci_copy_ctx(dc, in + 8);       /* slot ctx: input DCI0 -> device DCI0 */
    xhci_copy_ctx(dc + 8, in + 16);  /* EP0 ctx:  input DCI1 -> device DCI1 */
    u32 *ep0 = in + 16;
    s->ep[DCI_EP0].ptr = (((u64)ep0[3] << 32) | ep0[2]) & ~0xfULL;
    s->ep[DCI_EP0].cs = ep0[2] & 1;
    s->port = (in[8 + 1] >> 16) & 0xff; /* slot context dword 1 bits 23:16: root hub port number */
    if (s->port == XHCI_PORT_MOUSE && x->nports >= XHCI_PORT_MOUSE) {
        s->kind = DEV_MOUSE;
        ptp_input_mode = 0; /* a reset device starts in mouse mode, both switches on */
        ptp_select = 3;
    }
    else if (s->port >= XHCI_PORT_DISK0 && s->port <= x->nports && s->port - XHCI_PORT_DISK0 < nvdisks)
        s->kind = DEV_MSC;
    else
        s->kind = DEV_KBD;
    if (s->kind == DEV_MSC)
        s->msc.vd = &vdisks[s->port - XHCI_PORT_DISK0];
    dc[3] = (dc[3] & ~0xffu) | sid;               /* USB device address */
    dc[3] = (dc[3] & 0x07ffffffu) | (3u << 27);   /* slot state = Addressed */
    s->addressed = true;
    dc_cvac_range(dc, 64);
    printf("xhci: Address Device slot=%u port=%u -> %s dev_ctx=%#lx ep0_ring=%#lx\n", sid, s->port,
           s->kind == DEV_MSC ? "mass-storage" : s->kind == DEV_MOUSE ? "mouse" : "keyboard",
           (unsigned long)s->dev_ctx,
           (unsigned long)s->ep[DCI_EP0].ptr);
}

/* Configure Endpoint: copy each added endpoint context into the device context
 * and latch each configured endpoint's transfer ring. */
static void xhci_configure_endpoint(struct xhci_dev *x, u32 sid, u64 input_ctx)
{
    if (sid == 0 || sid > x->nslots || !x->slot[sid].dev_ctx)
        return;
    struct xhci_slot *s = &x->slot[sid];
    u32 *in = (u32 *)input_ctx;
    u32 add = in[1];                 /* input control context: add flags */
    u32 *dc = (u32 *)s->dev_ctx;
    for (int dci = 2; dci < 32; dci++) {
        if (!(add & BIT(dci)))
            continue;
        u32 *ep_in = in + 8 * (dci + 1);
        xhci_copy_ctx(dc + 8 * dci, ep_in);
        u32 ep_type = (ep_in[1] >> 3) & 7;  /* 2 bulk-out, 6 bulk-in, 7 interrupt-in */
        s->ep[dci].ptr = (((u64)ep_in[3] << 32) | ep_in[2]) & ~0xfULL;
        s->ep[dci].cs = ep_in[2] & 1;
        dc_cvac_range(dc + 8 * dci, 32);
        printf("xhci: Configure EP slot=%u dci=%d type=%u ring=%#lx\n", sid, dci, ep_type,
               (unsigned long)s->ep[dci].ptr);
    }
}

/* ---- USB-HID boot-keyboard descriptors ---------------------------------- */
static const u8 hid_report_desc[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
    0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    /* Standard boot-keyboard LED output report (Usage Page LEDs: NumLock..Kana, 5 bits + 3 pad).
     * Without it Windows' kbdhid believes the keyboard has no indicator LEDs and never sends
     * the Caps Lock state; with it, every toggle arrives as a HID SET_REPORT(Output) which
     * xhci_run_ep0() forwards to the real keyboard. */
    0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x95, 0x05, 0x75, 0x01, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0xC0,
};
static const u8 kbd_dev_desc[18] = {
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, /* USB 2.00, class per-iface, mps0 64 */
    0xac, 0x05, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, /* VID 05ac PID 0001, 1 config */
};
static const u8 kbd_cfg_desc[] = {
    0x09, 0x02, 0x22, 0x00, 0x01, 0x01, 0x00, 0xa0, 0x32, /* config: total 34, 1 iface, bus-pwr+RWU */
    0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x01, 0x01, 0x00, /* iface: HID, boot, keyboard, 1 EP */
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22,
    (u8)(sizeof(hid_report_desc) & 0xff), (u8)(sizeof(hid_report_desc) >> 8), /* HID: report len */
    0x07, 0x05, 0x81, 0x03, 0x08, 0x00, 0x0a,             /* EP1 IN, interrupt, mps 8, interval 10 */
};

/* ---- USB mass-storage (Bulk-Only, SCSI transparent) descriptors --------- */
static const u8 msc_dev_desc[18] = {
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, /* USB 2.00, class per-iface, mps0 64 */
    0xac, 0x05, 0x02, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, /* VID 05ac PID 0002, no strings, 1 config */
};
static const u8 msc_cfg_desc[] = {
    0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32, /* config: total 32, 1 iface, bus-powered */
    0x09, 0x04, 0x00, 0x00, 0x02, 0x08, 0x06, 0x50, 0x00, /* iface 0: 2 EPs, MSC / SCSI / Bulk-Only */
    0x07, 0x05, 0x81, 0x02, 0x00, 0x02, 0x00,             /* EP1 IN, bulk, mps 512 */
    0x07, 0x05, 0x02, 0x02, 0x00, 0x02, 0x00,             /* EP2 OUT, bulk, mps 512 */
};

/* ---- USB-HID trackpad (port 2): a Windows Precision Touchpad with a mouse collection -------------- */
/*
 * Report descriptor: hv_ptp_desc.h (tools/gen_ptp_desc.py).  Input report 1 is the relative mouse
 * {buttons, dx, dy, wheel}: the trackpad reports through it until Windows selects touchpad mode (feature
 * report 5 = 3), and the host service's remote pointer always does.  Input report 2 carries up to five
 * contacts; features 3/4 are the pad's capabilities and certification status, 5/6 the input mode and
 * selective reporting.  Input mode is not kept across a USB reset (Address Device).
 */
static const u8 mouse_dev_desc[18] = {
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, /* USB 2.00, class per-iface, mps0 64 */
    0xac, 0x05, 0x05, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, /* VID 05ac PID 0005, 1 config */
};
static const u8 mouse_cfg_desc[] = {
    0x09, 0x02, 0x22, 0x00, 0x01, 0x01, 0x00, 0xa0, 0x32, /* config: total 34, 1 iface, bus-pwr+RWU */
    0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, /* iface: HID (no boot protocol), 1 EP */
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22,
    (u8)(sizeof(ptp_report_desc) & 0xff), (u8)(sizeof(ptp_report_desc) >> 8), /* HID: report len */
    0x07, 0x05, 0x81, 0x03, 0x40, 0x00, 0x01,             /* EP1 IN, interrupt, mps 64, interval 1 */
};
/*
 * The descriptor Windows reads: ptp_report_desc with every contact's X and Y Physical Maximum set to this
 * Mac's trackpad size (hv_xhci_ptp_set_size), which can change only until the descriptor is first served.
 */
static u8 ptp_desc_live[sizeof(ptp_report_desc)];
static bool ptp_desc_copied, ptp_desc_served;

static u8 *ptp_desc(void)
{
    if (!ptp_desc_copied) {
        memcpy(ptp_desc_live, ptp_report_desc, sizeof(ptp_desc_live));
        ptp_desc_copied = true;
    }
    return ptp_desc_live;
}

bool hv_xhci_ptp_set_size(u16 x, u16 y)
{
    if (ptp_desc_served || !x || !y || x > 0x7fff || y > 0x7fff)
        return false;
    u8 *d = ptp_desc();
    u8 copy[sizeof(ptp_desc_live)];
    memcpy(copy, d, sizeof(copy));
    u32 nx = 0, ny = 0;
    /* Walk the short items; Physical Maximum is global tag 0x44 (two data bytes: 0x46). */
    for (u32 i = 0; i < sizeof(copy);) {
        u8 prefix = copy[i], size = prefix & 3;
        if (prefix == 0xfe) /* a long item: never in this descriptor */
            return false;
        size = size == 3 ? 4 : size;
        if (i + 1 + size > sizeof(copy))
            return false;
        if (prefix == 0x46) {
            u16 v = copy[i + 1] | (copy[i + 2] << 8);
            u16 n = v == PTP_PHYS_X ? x : v == PTP_PHYS_Y ? y : v;
            nx += v == PTP_PHYS_X;
            ny += v == PTP_PHYS_Y;
            copy[i + 1] = n;
            copy[i + 2] = n >> 8;
        }
        i += 1 + size;
    }
    if (nx != PTP_MAX_CONTACTS || ny != PTP_MAX_CONTACTS)
        return false;
    memcpy(d, copy, sizeof(copy));
    return true;
}

_Static_assert(PTP_PHYS_X != PTP_PHYS_Y, "the size patch tells X from Y by value");
_Static_assert(HV_PTP_MAX_CONTACTS == PTP_MAX_CONTACTS && HV_PTP_LOG_X == PTP_LOG_X && HV_PTP_LOG_Y == PTP_LOG_Y,
               "hv_xhci.h and hv_ptp_desc.h disagree");

bool hv_xhci_ptp_active(void)
{
    return ptp_input_mode == 3;
}

bool hv_xhci_ptp_surface(void)
{
    return ptp_select & 1;
}

bool hv_xhci_ptp_button(void)
{
    return ptp_select & 2;
}

/* The trackpad's feature and input reports for GET_REPORT (report id first); returns the length. */
static u32 ptp_get_report(u8 type, u8 id, u8 *out)
{
    out[0] = id;
    if (type == 3 && id == PTP_ID_CAPS) {
        out[1] = PTP_MAX_CONTACTS | (0 << 4); /* contact count maximum; pad type 0 = depressible (clickpad) */
        return 2;
    }
    if (type == 3 && id == PTP_ID_HQA) {
        memcpy(out + 1, ptp_hqa_blob, sizeof(ptp_hqa_blob));
        return 1 + sizeof(ptp_hqa_blob);
    }
    if (type == 3 && id == PTP_ID_MODE) {
        out[1] = ptp_input_mode;
        return 2;
    }
    if (type == 3 && id == PTP_ID_SELECT) {
        out[1] = ptp_select;
        return 2;
    }
    if (type == 1 && id == PTP_ID_MOUSE) {
        memset(out + 1, 0, PTP_MOUSE_LEN - 1);
        return PTP_MOUSE_LEN;
    }
    if (type == 1 && id == PTP_ID_TOUCH) {
        memset(out + 1, 0, PTP_TOUCH_LEN - 1);
        return PTP_TOUCH_LEN;
    }
    return 0;
}

/* SET_REPORT(Feature) from the guest: input mode and selective reporting. */
static void ptp_set_report(const u8 *d, u32 len)
{
    if (len < 2)
        return;
    if (d[0] == PTP_ID_MODE) {
        if (d[1] != ptp_input_mode)
            printf("xhci: trackpad input mode %u -> %u (%s)\n", ptp_input_mode, d[1],
                   d[1] == 3 ? "Windows Precision Touchpad" : "mouse");
        ptp_input_mode = d[1];
    } else if (d[0] == PTP_ID_SELECT) {
        if ((d[1] & 3) != ptp_select)
            printf("xhci: trackpad selective reporting: surface %u button %u\n", d[1] & 1, (d[1] >> 1) & 1);
        ptp_select = d[1] & 3;
    }
}

static const u8 str_lang[4] = {0x04, 0x03, 0x09, 0x04};
static const u8 str_empty[2] = {0x02, 0x03};

static void xhci_copy_out(u64 dst, const u8 *src, u32 n)
{
    u8 *d = (u8 *)dst;
    for (u32 i = 0; i < n; i++)
        d[i] = src[i];
    dc_cvac_range((void *)dst, n);
}

/* Fulfil a control-IN data stage from the descriptor tables; returns bytes written. */
static u32 xhci_control_in(struct xhci_slot *s, u64 buf, u32 len)
{
    u8 bmRequestType = s->setup & 0xff;
    u8 bRequest = (s->setup >> 8) & 0xff;
    u16 wValue = (s->setup >> 16) & 0xffff;
    const u8 *d = NULL;
    u32 dlen = 0;
    static const u8 zero2[2] = {0, 0};
    u8 msc_dev[sizeof(msc_dev_desc)];
    if (bRequest == 0x06 && (bmRequestType & 0x60) == 0x00) { /* standard GET_DESCRIPTOR */
        u8 dtype = wValue >> 8, didx = wValue & 0xff;
        bool msc = s->kind == DEV_MSC, mouse = s->kind == DEV_MOUSE;
        switch (dtype) {
            case 0x01:
                if (msc) { /* a distinct PID per disk so Windows keeps their device instances apart */
                    memcpy(msc_dev, msc_dev_desc, sizeof(msc_dev));
                    msc_dev[10] = (u8)(msc_dev_desc[10] + (s->msc.vd ? s->msc.vd->idx : 0));
                    d = msc_dev;
                    dlen = sizeof(msc_dev);
                } else if (mouse) {
                    d = mouse_dev_desc;
                    dlen = sizeof(mouse_dev_desc);
                } else {
                    d = kbd_dev_desc;
                    dlen = sizeof(kbd_dev_desc);
                }
                break;
            case 0x02:
                if (msc) { d = msc_cfg_desc; dlen = sizeof(msc_cfg_desc); }
                else if (mouse) { d = mouse_cfg_desc; dlen = sizeof(mouse_cfg_desc); }
                else { d = kbd_cfg_desc; dlen = sizeof(kbd_cfg_desc); }
                break;
            case 0x03: d = didx ? str_empty : str_lang;
                       dlen = didx ? sizeof(str_empty) : sizeof(str_lang); break;
            case 0x22: /* HID report (keyboard, trackpad) */
                if (mouse) { d = ptp_desc(); dlen = sizeof(ptp_desc_live); ptp_desc_served = true; }
                else if (!msc) { d = hid_report_desc; dlen = sizeof(hid_report_desc); }
                break;
            default: break;
        }
    } else if (bRequest == 0x00 && (bmRequestType & 0x60) == 0x00) { /* standard GET_STATUS */
        d = zero2; dlen = 2;
    } else if (s->kind == DEV_MSC && bmRequestType == 0xa1 && bRequest == 0xfe) { /* BOT GET_MAX_LUN */
        d = zero2; dlen = 1; /* one LUN (LUN 0) */
    } else if (s->kind == DEV_MOUSE && bmRequestType == 0xa1 && bRequest == 0x01) { /* HID GET_REPORT */
        static u8 rep[1 + 256];
        dlen = ptp_get_report(wValue >> 8, wValue & 0xff, rep);
        d = dlen ? rep : NULL;
    }
    if (!d)
        return 0;
    u32 n = len < dlen ? len : dlen;
    xhci_copy_out(buf, d, n);
    return n;
}

/* Walk slot `sid`'s EP0 control-transfer ring: latch Setup, fulfil Data(IN), accept
 * Data(OUT), answer Event Data / IOC TRBs. */
static void xhci_run_ep0(struct xhci_dev *x, u32 sid)
{
    struct xhci_slot *s = &x->slot[sid];
    struct xhci_ring *ring = &s->ep[DCI_EP0];
    if (!ring->ptr)
        return;
    static u32 dbg;
    bool trace = dbg < 6; /* just the first transfers; the flood shortens the USB window */
    u32 td_len = 0;        /* bytes transferred since the last Event Data TRB */
    bool td_short = false; /* a short packet occurred within that span */
    for (int guard = 0; guard < 32; guard++) {
        struct xhci_trb *trb = ring_peek(ring);
        if (!trb)
            break;
        u32 type = TRB_TYPE(trb->control);
        u64 trb_addr = ring->ptr;
        u32 residual = 0;
        if (type == TRB_SETUP_STAGE) {
            s->setup = trb->param; /* 8-byte setup packet, immediate data */
            td_len = 0;            /* new TD: reset the transferred-bytes span */
            td_short = false;
            if (trace)
                printf("xhci: slot%u EP0 setup bmRT=%#lx bReq=%#lx wVal=%#lx wIdx=%#lx wLen=%lu\n", sid,
                       (unsigned long)(s->setup & 0xff), (unsigned long)((s->setup >> 8) & 0xff),
                       (unsigned long)((s->setup >> 16) & 0xffff),
                       (unsigned long)((s->setup >> 32) & 0xffff),
                       (unsigned long)((s->setup >> 48) & 0xffff));
        } else if (type == TRB_DATA_STAGE && (trb->control & TRB_DIR_IN)) {
            u32 want = trb->status & 0x1ffff;
            u32 got = xhci_control_in(s, trb->param, want);
            residual = want - got;
            td_len += got;
            if (got < want)
                td_short = true; /* descriptor smaller than the buffer: normal short packet */
        } else if (type == TRB_DATA_STAGE) {
            /* Host->device data stage.  The only OUT transfer a device here serves is the HID class
             * request SET_REPORT(Output) (bmRequestType 0x21, bRequest 0x09, wValue = type<<8|id
             * with type 2 = Output): the keyboard LED byte (bit0 NumLock, bit1 CapsLock, bit2
             * ScrollLock).  Forward it to the real keyboard. */
            u8 bmrt = s->setup & 0xff, breq = (s->setup >> 8) & 0xff;
            u16 wval = (s->setup >> 16) & 0xffff;
            u32 len = trb->status & 0x1ffff;
            if (s->kind == DEV_MOUSE && bmrt == 0x21 && breq == 0x09 && (wval >> 8) == 3 && len >= 1) {
                u8 fr[8] = {0};
                u32 n = len < sizeof(fr) ? len : sizeof(fr);
                if (trb->control & TRB_IDT)
                    memcpy(fr, &trb->param, n);
                else
                    for (u32 i = 0; i < n; i++)
                        fr[i] = ((volatile u8 *)trb->param)[i];
                ptp_set_report(fr, n);
            } else if (s->kind == DEV_KBD && bmrt == 0x21 && breq == 0x09 && (wval >> 8) == 2 && len >= 1) {
                u8 leds = (trb->control & TRB_IDT) ? (u8)trb->param : *(volatile u8 *)trb->param;
                printf("xhci: SET_REPORT(Output) len=%u leds=%#x (CapsLock=%d NumLock=%d)\n", len,
                       leds, !!(leds & 2), !!(leds & 1));
                hv_windows_mtp_set_kbd_leds(leds);
            } else {
                printf("xhci: slot%u ep0 OUT data stage bmRT=%#x bReq=%#x wVal=%#x len=%u (ignored)\n",
                       sid, bmrt, breq, wval, len);
            }
        }
        /*
         * Windows' usbxhci does not set IOC on the Setup/Data/Status TRBs; it
         * appends an EVENT DATA TRB (type 7) after the data stage and after the
         * status stage, each with IOC, and waits for a Transfer Event whose
         * pointer field is that TRB's own param (a driver cookie) with the ED
         * bit set.  Answering an Event Data TRB with the TRB's ADDRESS and no ED
         * bit (as a normal transfer TRB) gives Windows an event it cannot match
         * to its request, so the control transfer times out after 5 s and it
         * resets EP0 forever.  So: for an Event Data TRB, report param = the
         * cookie, ED set, length = bytes transferred since the last Event Data
         * (short-packet completion when the span was short); for an ordinary
         * TRB, keep the TRB-pointer form.
         */
        bool ed = (type == TRB_EVENT_DATA);
        if (trb->control & TRB_IOC) {
            u32 cc;
            u64 ev_param;
            u32 ev_len;
            if (ed) {
                cc = td_short ? CC_SHORT_PACKET : CC_SUCCESS;
                ev_param = trb->param; /* the driver's Event Data cookie */
                ev_len = td_len;       /* bytes since the last Event Data TRB */
                td_len = 0;            /* the span ends at this Event Data TRB */
                td_short = false;
            } else {
                cc = (type == TRB_DATA_STAGE && residual) ? CC_SHORT_PACKET : CC_SUCCESS;
                ev_param = trb_addr;
                ev_len = residual;
            }
            xfer_event(x, sid, DCI_EP0, ev_param, cc, ev_len, ed);
            if (trace)
                dbg++;
        }
        ring_advance(ring);
    }
}

/* ======================= keyboard (port 1, interrupt-IN) ======================= */

/* Keyboard report queue: 8-byte boot-keyboard reports from the MTP reader. */
#define KBD_QUEUE 32
static u8 kbd_q[KBD_QUEUE][8];
static u32 kbd_head, kbd_tail;

static struct xhci_slot *kbd_slot(struct xhci_dev *x, u32 *sid_out)
{
    for (u32 i = 1; i <= x->nslots; i++) {
        if (x->slot[i].kind == DEV_KBD && x->slot[i].ep[DCI_KBD_INT_IN].ptr) {
            *sid_out = i;
            return &x->slot[i];
        }
    }
    return NULL;
}

/* Complete posted interrupt-IN TRBs with queued keyboard reports. */
static void xhci_deliver_reports(struct xhci_dev *x)
{
    u32 sid;
    struct xhci_slot *s = kbd_slot(x, &sid);
    if (!s)
        return;
    struct xhci_ring *ring = &s->ep[DCI_KBD_INT_IN];
    while (kbd_head != kbd_tail) {
        struct xhci_trb *trb = ring_peek(ring);
        if (!trb)
            break;                       /* no interrupt TRB posted yet */
        u32 type = TRB_TYPE(trb->control);
        if (type != TRB_NORMAL)
            break;                       /* expect a Normal data TRB first */
        u64 norm_addr = ring->ptr;
        u32 buflen = trb->status & 0x1ffff;
        u32 n = buflen < 8 ? buflen : 8;
        xhci_copy_out(trb->param, kbd_q[kbd_head], n);
        {
            /* Confirm the keystroke actually reached the guest: modifier byte +
             * first two HID keycodes (0 on key-release). First 16 only. */
            static u32 ks_count;
            if (++ks_count <= 16)
                printf("xhci: keystroke #%u -> Windows mod=%#x k0=%#x k1=%#x\n", ks_count,
                       kbd_q[kbd_head][0], kbd_q[kbd_head][2], kbd_q[kbd_head][3]);
        }
        kbd_head = (kbd_head + 1) % KBD_QUEUE;
        u32 cc = (n < buflen) ? CC_SHORT_PACKET : CC_SUCCESS;
        /* Complete the Normal TRB if it carries IOC itself (TRB-pointer form). */
        if (trb->control & TRB_IOC)
            xfer_event(x, sid, DCI_KBD_INT_IN, norm_addr, cc, buflen - n, false);
        ring_advance(ring);
        /* usbxhci appends an Event Data TRB as its completion cookie (as it does
         * on EP0); answer it in Event-Data form (param = cookie, ED set) or the
         * guest cannot match the keystroke's completion. */
        struct xhci_trb *edt = ring_peek(ring);
        if (edt && TRB_TYPE(edt->control) == TRB_EVENT_DATA) {
            if (edt->control & TRB_IOC)
                xfer_event(x, sid, DCI_KBD_INT_IN, edt->param, cc, n, true);
            ring_advance(ring);
        }
    }
}

/* Trackpad-device report queue: report id 1 {buttons, dx, dy, wheel} from the host service and the trackpad in
 * mouse mode, report id 2 (contacts) in touchpad mode. */
#define MOUSE_QUEUE 64
static u8 mouse_q[MOUSE_QUEUE][PTP_TOUCH_LEN];
static u8 mouse_qlen[MOUSE_QUEUE];
static u32 mouse_head, mouse_tail;

static struct xhci_slot *mouse_slot(struct xhci_dev *x, u32 *sid_out)
{
    for (u32 i = 1; i <= x->nslots; i++) {
        if (x->slot[i].kind == DEV_MOUSE && x->slot[i].ep[DCI_KBD_INT_IN].ptr) {
            *sid_out = i;
            return &x->slot[i];
        }
    }
    return NULL;
}

/* Complete posted interrupt-IN TRBs of the mouse with queued reports (same Event Data handling as the keyboard). */
static void xhci_deliver_mouse(struct xhci_dev *x)
{
    u32 sid;
    struct xhci_slot *s = mouse_slot(x, &sid);
    if (!s)
        return;
    struct xhci_ring *ring = &s->ep[DCI_KBD_INT_IN];
    while (mouse_head != mouse_tail) {
        struct xhci_trb *trb = ring_peek(ring);
        if (!trb)
            break;
        if (TRB_TYPE(trb->control) != TRB_NORMAL)
            break;
        u64 norm_addr = ring->ptr;
        u32 buflen = trb->status & 0x1ffff;
        u32 n = buflen < mouse_qlen[mouse_head] ? buflen : mouse_qlen[mouse_head];
        xhci_copy_out(trb->param, mouse_q[mouse_head], n);
        mouse_head = (mouse_head + 1) % MOUSE_QUEUE;
        u32 cc = (n < buflen) ? CC_SHORT_PACKET : CC_SUCCESS;
        if (trb->control & TRB_IOC)
            xfer_event(x, sid, DCI_KBD_INT_IN, norm_addr, cc, buflen - n, false);
        ring_advance(ring);
        struct xhci_trb *edt = ring_peek(ring);
        if (edt && TRB_TYPE(edt->control) == TRB_EVENT_DATA) {
            if (edt->control & TRB_IOC)
                xfer_event(x, sid, DCI_KBD_INT_IN, edt->param, cc, n, true);
            ring_advance(ring);
        }
    }
}

static void xhci_run_interrupt(struct xhci_dev *x, struct xhci_slot *s)
{
    static bool first_kbd = true, first_mouse = true;
    if (s->kind == DEV_MOUSE) {
        if (first_mouse) {
            first_mouse = false;
            printf("xhci: guest polling the mouse interrupt EP -- mouse enumerated\n");
        }
        xhci_deliver_mouse(x);
        return;
    }
    if (first_kbd) {
        first_kbd = false;
        printf("xhci: guest polling interrupt EP -- keyboard enumerated, ready for keystrokes\n");
    }
    xhci_deliver_reports(x);
}

static void mouse_queue(const u8 *r, u32 len)
{
    struct xhci_dev *x = the_xhci;
    if (!x)
        return;
    u32 next = (mouse_tail + 1) % MOUSE_QUEUE;
    if (next == mouse_head)
        return; /* queue full */
    memcpy(mouse_q[mouse_tail], r, len);
    mouse_qlen[mouse_tail] = (u8)len;
    mouse_tail = next;
    xhci_deliver_mouse(x);
}

/* Queue a HID mouse report {buttons, dx, dy, wheel} (input report 1) and deliver it to the guest. */
void hv_xhci_mouse_report(const u8 report[4])
{
    u8 r[PTP_MOUSE_LEN] = {PTP_ID_MOUSE, report[0], report[1], report[2], report[3]};
    mouse_queue(r, sizeof(r));
}

/* Queue a Precision Touchpad frame (input report 2): contacts in order, then scan time (100 us), count, button. */
void hv_xhci_ptp_report(const struct ptp_contact *c, u32 n, bool button)
{
    u8 r[PTP_TOUCH_LEN];
    memset(r, 0, sizeof(r));
    r[0] = PTP_ID_TOUCH;
    if (n > PTP_MAX_CONTACTS)
        n = PTP_MAX_CONTACTS;
    for (u32 i = 0; i < n; i++) {
        u8 *e = r + 1 + 6 * i;
        e[0] = (c[i].confidence ? 1 : 0) | (c[i].tip ? 2 : 0);
        e[1] = c[i].id;
        e[2] = c[i].x & 0xff;
        e[3] = c[i].x >> 8;
        e[4] = c[i].y & 0xff;
        e[5] = c[i].y >> 8;
    }
    u64 t = mrs(CNTPCT_EL0), f = mrs(CNTFRQ_EL0);
    u16 scan = (u16)((t / f) * 10000 + ((t % f) * 10000) / f);
    r[1 + 30] = scan & 0xff;
    r[1 + 31] = scan >> 8;
    r[1 + 32] = (u8)n;
    r[1 + 33] = button ? 1 : 0;
    mouse_queue(r, sizeof(r));
}

/*
 * "Hold Command for recovery options" (windows-boot-air): the UEFI loader asks over the PV interface whether the
 * Mac's Command key is held (PV fn 5) and, if so, asks for recovery (fn 6); EL2 then presses F8 for Windows Boot
 * Manager for a few seconds (hv_xhci_tick), which opens its Advanced Boot Options when the entry's bootmenupolicy is
 * legacy.
 */
#define HID_MOD_CMD  0x88 /* left | right GUI: the Mac keyboard's Command keys */
#define HID_KEY_F8   0x41
static u8 kbd_mod_now;
static bool kbd_cmd_seen;
static u64 rec_f8_until, rec_f8_next;
static bool rec_f8_down;

/* Queue an 8-byte HID boot-keyboard report (modifier, reserved, 6 keycodes) and
 * deliver it to the guest. Called by the DockChannel/MTP keyboard reader. */
void hv_xhci_key_report(const u8 report[8])
{
    kbd_mod_now = report[0];
    if (report[0] & HID_MOD_CMD)
        kbd_cmd_seen = true;
    struct xhci_dev *x = the_xhci;
    if (!x)
        return;
    u32 next = (kbd_tail + 1) % KBD_QUEUE;
    if (next == kbd_head)
        return;                          /* queue full: drop the oldest-blocking report */
    for (int i = 0; i < 8; i++)
        kbd_q[kbd_tail][i] = report[i];
    kbd_tail = next;
    xhci_deliver_reports(x);
}

/* ===================== mass storage (port 2, Bulk-Only) ===================== */
#if XHCI_ENABLE_MSC

/* The exception context of the MMIO access being served; hv_exc_proxy() needs one for host RPCs. */
static struct exc_info *vd_ctx;

/*
 * Disks served from the internal SSD (windows-boot-air): the host names a range of a GPT partition
 * before the guest starts (P_XHCI_ANS_DISK). The disk's bytes [0, bytes) are 4 KiB LBAs
 * ans_lba0.. of namespace 1, through aura's own ANS backend (nvme.c), synchronously at EL2; nvme.c
 * fences every write to that partition. The image file on the Mac stays as it was: no RPC goes out
 * for such a disk.
 */
static u64 ans_cfg_lba0[HOSTSVC_MAX_DISKS], ans_cfg_blocks[HOSTSVC_MAX_DISKS], ans_cfg_off[HOSTSVC_MAX_DISKS];
static u8 *ans_bounce; /* 1 MiB, 16 KiB aligned: the caches' buffers are not 4 KiB aligned */
#define ANS_CHUNK_BLOCKS NVME_MAX_READ_BLOCKS

bool hv_xhci_set_ans_disk(u32 idx, u64 lba0, u64 blocks, u64 off)
{
    if (idx >= HOSTSVC_MAX_DISKS || !lba0 || !blocks || off % VD_LINE || lba0 < nvme_write_fence_lo() ||
        lba0 + blocks > nvme_write_fence_hi()) {
        printf("xhci: disk %u: SSD range 0x%lx+0x%lx is outside the write fence; refused\n", idx,
               (unsigned long)lba0, (unsigned long)blocks);
        return false;
    }
    if (!ans_bounce)
        ans_bounce = memalign(SZ_16K, ANS_CHUNK_BLOCKS * SZ_4K);
    if (!ans_bounce)
        return false;
    ans_cfg_lba0[idx] = lba0;
    ans_cfg_blocks[idx] = blocks;
    ans_cfg_off[idx] = off;
    printf("xhci: disk %u bytes 0x%lx..0x%lx will be served from the internal SSD, LBAs 0x%lx..0x%lx\n",
           idx, (unsigned long)off, (unsigned long)(off + blocks * SZ_4K - 1), (unsigned long)lba0,
           (unsigned long)(lba0 + blocks - 1));
    return true;
}

/* `off` is relative to the disk's SSD window. */
static bool vd_ans_io(struct vdisk *vd, bool write, u64 off, u8 *buf, u64 len)
{
    if ((off | len) & (SZ_4K - 1) || (off + len) / SZ_4K > vd->ans_blocks) {
        printf("xhci-msc: SSD %s of disk %u not 4 KiB aligned or out of range (off %#lx len %#lx)\n",
               write ? "write" : "read", vd->idx, (unsigned long)off, (unsigned long)len);
        return false;
    }
    while (len) {
        u32 n = len / SZ_4K > ANS_CHUNK_BLOCKS ? ANS_CHUNK_BLOCKS : len / SZ_4K;
        u64 lba = vd->ans_lba0 + off / SZ_4K;
        bool ok;
        if (write) {
            memcpy(ans_bounce, buf, (size_t)n * SZ_4K);
            ok = nvme_write_blocks(1, lba, ans_bounce, n);
        } else {
            ok = nvme_read_blocks(1, lba, ans_bounce, n);
            if (ok)
                memcpy(buf, ans_bounce, (size_t)n * SZ_4K);
        }
        if (!ok) {
            printf("xhci-msc: SSD %s of disk %u failed at LBA 0x%lx (%u blocks)\n",
                   write ? "write" : "read", vd->idx, (unsigned long)lba, n);
            return false;
        }
        off += (u64)n * SZ_4K;
        buf += (size_t)n * SZ_4K;
        len -= (u64)n * SZ_4K;
    }
    return true;
}

static bool vd_rpc(struct vdisk *vd, bool write, u64 off, void *buf, u64 len);

static bool vd_host_rpc(struct vdisk *vd, bool write, u64 off, void *buf, u64 len);

static bool vd_rpc(struct vdisk *vd, bool write, u64 off, void *buf, u64 len)
{
    u64 w0 = vd->ans_off, w1 = vd->ans_off + vd->ans_blocks * SZ_4K;
    if (vd->ans_lba0 && off < w1 && off + len > w0) {
        /* The part before and after the SSD window stays on the Mac. */
        if (off < w0)
            return vd_rpc(vd, write, off, buf, w0 - off) &&
                   vd_rpc(vd, write, w0, (u8 *)buf + (w0 - off), len - (w0 - off));
        if (off + len > w1)
            return vd_rpc(vd, write, off, buf, w1 - off) &&
                   vd_rpc(vd, write, w1, (u8 *)buf + (w1 - off), off + len - w1);
        u64 t0 = mrs(CNTPCT_EL0);
        bool ok = vd_ans_io(vd, write, off - w0, buf, len);
        u64 dt = mrs(CNTPCT_EL0) - t0;
        if (write) {
            vd->wr_ticks += dt;
            vd->wr_rpc++;
            vd->wr_bytes += len;
        } else {
            vd->rd_ticks += dt;
            vd->rd_rpc++;
            vd->rd_bytes += len;
        }
        return ok;
    }
    return vd_host_rpc(vd, write, off, buf, len);
}

static bool vd_host_rpc(struct vdisk *vd, bool write, u64 off, void *buf, u64 len)
{
    if (!vd_ctx)
        return false;
    u64 t0 = mrs(CNTPCT_EL0);
    bool ok = hv_hostsvc_disk_io(vd_ctx, vd->idx, write, off, buf, len);
    u64 dt = mrs(CNTPCT_EL0) - t0;
    if (write)
        vd->wr_ticks += dt;
    else
        vd->rd_ticks += dt;
    if (!ok)
        printf("xhci-msc: host %s of disk %u failed (off %#lx len %#lx)\n", write ? "write" : "read",
               vd->idx, (unsigned long)off, (unsigned long)len);
    if (write) {
        vd->wr_rpc++;
        vd->wr_bytes += len;
    } else {
        vd->rd_rpc++;
        vd->rd_bytes += len;
    }
    return ok;
}

/* Send the staged runs (wg_ents[0..count), data in wg_stage) to the host as one request. */
static bool vd_rpc_writev(struct vdisk *vd, u32 count, u64 total)
{
    bool touches = false;
    for (u32 i = 0; vd->ans_lba0 && i < count; i++)
        touches |= vd->wg_ents[i].off < vd->ans_off + vd->ans_blocks * SZ_4K &&
                   vd->wg_ents[i].off + vd->wg_ents[i].len > vd->ans_off;
    if (touches) {
        u8 *data = vd->wg_stage;
        for (u32 i = 0; i < count; i++) {
            if (!vd_rpc(vd, true, vd->wg_ents[i].off, data, vd->wg_ents[i].len))
                return false;
            data += vd->wg_ents[i].len;
        }
        return true;
    }
    if (!vd_ctx)
        return false;
    u64 t0 = mrs(CNTPCT_EL0);
    bool ok = hv_hostsvc_disk_writev(vd_ctx, vd->idx, vd->wg_ents, count, vd->wg_stage, total);
    vd->wr_ticks += mrs(CNTPCT_EL0) - t0;
    if (!ok)
        printf("xhci-msc: host gathered write of disk %u failed (%u runs, %lu KiB)\n", vd->idx, count,
               (unsigned long)(total >> 10));
    vd->wr_rpc++;
    vd->wr_bytes += total;
    return ok;
}

/* Make line `line` resident, pulling a run of consecutive missing lines in one RPC. */
static bool vd_fill(struct vdisk *vd, u64 line, u32 want)
{
    u64 lines_total = (vd->bytes + VD_LINE - 1) / VD_LINE;
    u32 n = 0;

    while (n < want && line + n < lines_total) {
        u32 slot = (line + n) % VD_LINES;
        if (n && (slot == 0 || vd->rc_tag[slot] == line + n + 1))
            break; /* keep the run contiguous in the cache, and never refetch a resident line */
        n++;
    }
    if (!n)
        return false;

    u32 slot0 = line % VD_LINES;
    u64 len = (u64)n * VD_LINE;
    if (line * VD_LINE + len > vd->bytes)
        len = vd->bytes - line * VD_LINE; /* the image's last line may be partial */
    if (!vd_rpc(vd, false, line * VD_LINE, vd->rc_data + (u64)slot0 * VD_LINE, len))
        return false;
    for (u32 k = 0; k < n; k++)
        vd->rc_tag[slot0 + k] = line + k + 1;
    return true;
}

static void vdisk_copy_to_guest(u64 dst, const u8 *src, u32 n)
{
    memcpy((void *)dst, src, n);
    dc_cvac_range((void *)dst, n);
}

/* Keep the clean read cache coherent with pages that are about to be (or were just) written. */
static void wp_patch_read_cache(struct vdisk *vd, u64 off, const u8 *data, u32 n)
{
    u64 end = off + n;
    for (u64 line = off / VD_LINE; line * VD_LINE < end; line++) {
        u32 slot = line % VD_LINES;
        if (vd->rc_tag[slot] != line + 1)
            continue;
        u64 lo = line * VD_LINE > off ? line * VD_LINE : off;
        u64 hi = (line + 1) * VD_LINE < end ? (line + 1) * VD_LINE : end;
        memcpy(vd->rc_data + (u64)slot * VD_LINE + (lo - line * VD_LINE), data + (lo - off), hi - lo);
    }
}

/* Write `npages` consecutive dirty slots (one run) to the host and mark them clean.  A run the Mac could not take
 * stays dirty, to be tried again by the next flush. */
static bool wp_flush_run(struct vdisk *vd, u32 slot, u32 npages)
{
    u64 off = (vd->wp_tag[slot] - 1) << WP_SHIFT;
    u8 *data = vd->wp_data + (u64)slot * WP_SIZE;
    if (!vd_rpc(vd, true, off, data, (u64)npages * WP_SIZE))
        return false;
    wp_patch_read_cache(vd, off, data, npages * WP_SIZE);
    for (u32 k = 0; k < npages; k++)
        vd->wp_tag[slot + k] = 0;
    vd->wp_dirty -= npages;
    return true;
}

static bool wp_flush_all(struct vdisk *vd)
{
    bool ok = true;
    if (vd->wp_dirty && !vd->wg_off && vd->wg_stage && vd->wg_ents && vd->wg_slot && vd->wg_pages) {
        /* Gather every dirty run into the staging buffer and hand the host the whole lot in one request: a request
         * costs ~10 ms however small, and NTFS leaves hundreds of small runs per flush. */
        u32 n = 0, found = 0, i = 0;
        u64 total = 0;
        while (i < vd->wp_pages && found < vd->wp_dirty) {
            if (!vd->wp_tag[i]) {
                i++;
                continue;
            }
            u32 j = i + 1;
            while (j < vd->wp_pages && j - i < WP_RUN_MAX && vd->wp_tag[j] == vd->wp_tag[j - 1] + 1)
                j++;
            u64 len = (u64)(j - i) * WP_SIZE;
            memcpy(vd->wg_stage + total, vd->wp_data + (u64)i * WP_SIZE, len);
            vd->wg_ents[n].off = (vd->wp_tag[i] - 1) << WP_SHIFT;
            vd->wg_ents[n].len = len;
            vd->wg_slot[n] = i;
            vd->wg_pages[n] = j - i;
            n++;
            total += len;
            found += j - i;
            i = j;
        }
        if (n && vd_rpc_writev(vd, n, total)) {
            for (u32 k = 0; k < n; k++) {
                u32 slot = vd->wg_slot[k], np = vd->wg_pages[k];
                wp_patch_read_cache(vd, vd->wg_ents[k].off, vd->wp_data + (u64)slot * WP_SIZE, np * WP_SIZE);
                for (u32 m = 0; m < np; m++)
                    vd->wp_tag[slot + m] = 0;
                vd->wp_dirty -= np;
            }
            vd->wp_last_flush = mrs(CNTPCT_EL0);
            return true;
        }
        if (n) {
            /* The host did not take the gathered request (an older host script, or a bug): stop using it and send this
             * flush, and every later one, as one request per run.  Rewriting runs the host already stored is harmless. */
            printf("xhci-msc: disk %u: gathered writes refused, falling back to one request per run\n", vd->idx);
            vd->wg_off = true;
        }
    }
    {
        u32 i = 0;
        while (i < vd->wp_pages && vd->wp_dirty) {
            if (!vd->wp_tag[i]) {
                i++;
                continue;
            }
            u32 j = i + 1;
            while (j < vd->wp_pages && j - i < WP_RUN_MAX && vd->wp_tag[j] == vd->wp_tag[j - 1] + 1)
                j++;
            if (!wp_flush_run(vd, i, j - i))
                ok = false;
            i = j;
        }
    }
    vd->wp_last_flush = mrs(CNTPCT_EL0);
    return ok;
}

/* Put the dirty pages that overlap [off, off+n) on top of `dst` (guest memory already holding the clean data). */
static void wp_overlay(struct vdisk *vd, u64 off, u64 dst, u32 n)
{
    if (!vd->wp_dirty)
        return;
    u64 end = off + n;
    for (u64 page = off >> WP_SHIFT; (page << WP_SHIFT) < end; page++) {
        u32 slot = page % vd->wp_pages;
        if (vd->wp_tag[slot] != page + 1)
            continue;
        u64 lo = (page << WP_SHIFT) > off ? (page << WP_SHIFT) : off;
        u64 hi = ((page + 1) << WP_SHIFT) < end ? ((page + 1) << WP_SHIFT) : end;
        vdisk_copy_to_guest(dst + (lo - off), vd->wp_data + (u64)slot * WP_SIZE + (lo - (page << WP_SHIFT)),
                            (u32)(hi - lo));
    }
}

/* How many cache pages the heap can spare.  heapblock never frees and panics when it runs out, so ask first. */
static u32 wp_pick_pages(void)
{
    u64 limit = heapblock_limit(), used = heapblock_high_water();
    if (!limit) /* no limit configured: nothing to run out of */
        return WP_PAGES_MAX;
    u64 spare = limit > used ? limit - used : 0;
    spare = spare > WP_HEAP_RESERVE ? spare - WP_HEAP_RESERVE : 0;
    u64 pages = spare / (2 * WP_SIZE + sizeof(u64) + sizeof(struct wg_ent) + 2 * sizeof(u32)); /* cache + gather staging */
    pages -= pages % WP_RUN_MAX; /* whole 1 MiB runs */
    if (pages > WP_PAGES_MAX)
        pages = WP_PAGES_MAX;
    return pages > WP_PAGES_FLOOR ? (u32)pages : WP_PAGES_FLOOR;
}

/* Periodic flush, called from hv_tick(): push dirty pages out once the guest has been quiet for ~250 ms, and
 * never leave them longer than ~2 s. */
void hv_xhci_tick(struct exc_info *ctx)
{
    u64 now = mrs(CNTPCT_EL0), f = mrs(CNTFRQ_EL0);
    if (rec_f8_until && now < rec_f8_until && now >= rec_f8_next) {
        /* F8 down, then up on the next turn: Boot Manager polls for the key; the user's own modifiers ride along. */
        u8 rep[8] = {kbd_mod_now, 0, rec_f8_down ? 0 : HID_KEY_F8, 0, 0, 0, 0, 0};
        rec_f8_down = !rec_f8_down;
        u8 mod = kbd_mod_now; /* keep the tracked state the real keyboard's, not ours */
        hv_xhci_key_report(rep);
        kbd_mod_now = mod;
        rec_f8_next = now + f * 75 / 1000;
    } else if (rec_f8_until && now >= rec_f8_until) {
        if (rec_f8_down) {
            u8 rep[8] = {kbd_mod_now, 0, 0, 0, 0, 0, 0, 0};
            hv_xhci_key_report(rep);
            rec_f8_down = false;
        }
        rec_f8_until = 0;
    }
    for (u32 i = 0; i < nvdisks; i++) {
        struct vdisk *vd = &vdisks[i];
        if (!vd->host)
            continue;
        if (vd->wp_dirty && now - vd->wp_last_flush >= f / 4 &&
            (now - vd->wp_last_write >= f / 4 || now - vd->wp_last_flush >= 2 * f)) {
            vd_ctx = ctx;
            wp_flush_all(vd);
        }
        if (now >= vd->stat_next) {
            vd->stat_next = now + 10 * f;
            if (vd->rd_rpc != vd->stat_rd_rpc || vd->wr_rpc != vd->stat_wr_rpc) {
                printf("xhci-msc: disk%u host I/O so far: %lu reads (%lu KiB), %lu writes (%lu KiB), dirty %u/%u pages, "
                       "rpc time: reads %lu ms, writes %lu ms\n",
                       vd->idx, (unsigned long)vd->rd_rpc, (unsigned long)(vd->rd_bytes >> 10),
                       (unsigned long)vd->wr_rpc, (unsigned long)(vd->wr_bytes >> 10), vd->wp_dirty, vd->wp_pages,
                       (unsigned long)(vd->rd_ticks * 1000 / f), (unsigned long)(vd->wr_ticks * 1000 / f));
                vd->stat_rd_rpc = vd->rd_rpc;
                vd->stat_wr_rpc = vd->wr_rpc;
            }
        }
    }
}


/* Storage backend: RAM, or an image on the Mac behind the read cache / write-behind buffer. */
static bool vdisk_read(struct vdisk *vd, u64 off, u64 guest_dst, u32 n)
{
    if (!vd || off + n > vd->bytes)
        return false;
    if (!vd->host) {
        xhci_copy_out(guest_dst, vd->ram + off, n);
        return true;
    }
    bool seq = off == vd->last_end;
    u64 pos = off;
    u32 left = n;
    while (left) {
        u64 line = pos / VD_LINE;
        u32 slot = line % VD_LINES;
        if (vd->rc_tag[slot] != line + 1 && !vd_fill(vd, line, (seq || left > VD_LINE) ? VD_RA_LINES : 1))
            return false;
        u32 in_line = pos % VD_LINE;
        u32 chunk = VD_LINE - in_line < left ? VD_LINE - in_line : left;
        vdisk_copy_to_guest(guest_dst + (pos - off), vd->rc_data + (u64)slot * VD_LINE + in_line, chunk);
        wp_overlay(vd, pos, guest_dst + (pos - off), chunk);
        pos += chunk;
        left -= chunk;
    }
    vd->last_end = off + n;
    return true;
}

static bool vdisk_write(struct vdisk *vd, u64 off, u64 guest_src, u32 n)
{
    if (!vd || vd->ro || off + n > vd->bytes)
        return false;
    if (!vd->host) {
        memcpy(vd->ram + off, (const void *)guest_src, n);
        return true;
    }
    const u8 *src = (const u8 *)guest_src;
    while (n) {
        u64 page = off >> WP_SHIFT;
        u32 slot = page % vd->wp_pages, po = off & (WP_SIZE - 1);
        u32 chunk = WP_SIZE - po < n ? WP_SIZE - po : n;
        if (vd->wp_tag[slot] != page + 1) {
            if (vd->wp_tag[slot] && !wp_flush_all(vd)) /* slot collision: write everything out, start clean */
                return false;
            if (chunk < WP_SIZE) { /* partial page: start from the current contents */
                u64 line = page * WP_SIZE / VD_LINE;
                u32 lslot = line % VD_LINES;
                if (vd->rc_tag[lslot] != line + 1 && !vd_fill(vd, line, 1))
                    return false;
                memcpy(vd->wp_data + (u64)slot * WP_SIZE,
                       vd->rc_data + (u64)lslot * VD_LINE + ((page * WP_SIZE) % VD_LINE), WP_SIZE);
            }
            vd->wp_tag[slot] = page + 1;
            vd->wp_dirty++;
        }
        memcpy(vd->wp_data + (u64)slot * WP_SIZE + po, src, chunk);
        off += chunk;
        src += chunk;
        n -= chunk;
    }
    vd->wp_last_write = mrs(CNTPCT_EL0);
    if (vd->wp_dirty > vd->wp_pages * 3 / 4 && !wp_flush_all(vd))
        return false;
    return true;
}

static u32 be16(const u8 *p) { return ((u32)p[0] << 8) | p[1]; }
static u32 be32(const u8 *p) { return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3]; }
static u64 be64(const u8 *p) { return ((u64)be32(p) << 32) | be32(p + 4); }
static void put_be32(u8 *p, u32 v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
static void put_be64(u8 *p, u64 v) { put_be32(p, v >> 32); put_be32(p + 4, (u32)v); }

static void msc_set_sense(struct msc_state *m, u8 key, u8 asc, u8 ascq)
{
    m->status = 1; /* command failed */
    m->sense_key = key;
    m->asc = asc;
    m->ascq = ascq;
}

/* Put `n` bytes of response data in resp[] (bounded to the host's allocation length). */
static void msc_resp(struct msc_state *m, const u8 *src, u32 n, u32 alloc)
{
    if (n > sizeof(m->resp))
        n = sizeof(m->resp);
    if (alloc && n > alloc)
        n = alloc;
    memcpy(m->resp, src, n);
    m->resp_len = n;
    m->resp_pos = 0;
}

/* A READ TOC address: an LBA, or minutes/seconds/frames with the 2-second pregap when `msf` is set. */
static void toc_addr(u8 *p, u32 lba, bool msf)
{
    if (!msf) {
        put_be32(p, lba);
        return;
    }
    u32 f = lba + 150;
    p[0] = 0;
    p[1] = (u8)(f / (75 * 60));
    p[2] = (u8)((f / 75) % 60);
    p[3] = (u8)(f % 75);
}

/* Execute one SCSI CDB; sets up the data phase (resp[] data or disk read/write) and status. */
static void msc_scsi(struct msc_state *m, const u8 *cb)
{
    static u32 logged;
    struct vdisk *vd = m->vd;
    u32 bsz = vd && vd->block ? vd->block : MSC_BLOCK;
    u64 blocks_total = vd ? vd->bytes / bsz : 0;
    bool cd = vd && vd->cdrom;
    const char *product = cd ? "Virtual DVD-ROM " : "Virtual Disk    ";
    u8 op = cb[0];
    u64 lba = 0;
    u32 blocks = 0;
    u8 tmp[64] = {0};

    m->status = 0;
    m->from_disk = m->to_disk = m->zero_fill = false;
    m->resp_len = m->resp_pos = 0;
    m->data_left = 0;

    switch (op) {
        case 0x00: /* TEST UNIT READY */
        case 0x1b: /* START STOP UNIT */
        case 0x1e: /* PREVENT/ALLOW MEDIUM REMOVAL */
        case 0x35: /* SYNCHRONIZE CACHE(10) */
        case 0x91: /* SYNCHRONIZE CACHE(16) */
            break;
        case 0x03: { /* REQUEST SENSE: fixed-format sense data */
            tmp[0] = 0x70;
            tmp[2] = m->sense_key;
            tmp[7] = 10;
            tmp[12] = m->asc;
            tmp[13] = m->ascq;
            msc_resp(m, tmp, 18, cb[4]);
            m->sense_key = m->asc = m->ascq = 0;
            break;
        }
        case 0x12: { /* INQUIRY */
            u32 alloc = be16(cb + 3);
            if (cb[1] & 1) { /* EVPD: vital product data */
                u8 page = cb[2];
                if (page == 0x00) {
                    static const u8 p00[] = {0x00, 0x00, 0x00, 0x03, 0x00, 0x80, 0x83};
                    msc_resp(m, p00, sizeof(p00), alloc);
                } else if (page == 0x80) { /* unit serial number */
                    u8 p80[] = {0x00, 0x80, 0x00, 0x08, 'A', 'U', 'R', 'A', '0', '0', '0', '1'};
                    p80[11] = (u8)('1' + (vd ? vd->idx : 0));
                    msc_resp(m, p80, sizeof(p80), alloc);
                } else if (page == 0x83) { /* device identification: T10 vendor id + product + serial */
                    u8 p83[4 + 4 + 8 + 16 + 8] = {0x00, 0x83, 0x00, 4 + 8 + 16 + 8, 0x02, 0x01, 0x00, 8 + 16 + 8};
                    memcpy(p83 + 8, "AURA    ", 8);
                    memcpy(p83 + 16, product, 16);
                    memcpy(p83 + 32, "AURA0001", 8);
                    p83[39] = (u8)('1' + (vd ? vd->idx : 0));
                    msc_resp(m, p83, sizeof(p83), alloc);
                } else {
                    msc_set_sense(m, 0x05, 0x24, 0x00); /* ILLEGAL REQUEST: invalid field in CDB */
                }
            } else {
                u8 inq[36] = {0x00, 0x00, 0x06, 0x02, 31};
                if (cd) { /* peripheral device type 5 (CD/DVD), removable medium, SPC-3 */
                    inq[0] = 0x05;
                    inq[1] = 0x80;
                    inq[2] = 0x05;
                }
                memcpy(inq + 8, "AURA    ", 8);
                memcpy(inq + 16, product, 16);
                memcpy(inq + 32, "0001", 4);
                msc_resp(m, inq, sizeof(inq), alloc);
            }
            break;
        }
        case 0x1a: /* MODE SENSE(6): header only, no block descriptors; bit 7 of byte 2 = write-protected */
            tmp[0] = 3;
            tmp[2] = vd && vd->ro ? 0x80 : 0;
            msc_resp(m, tmp, 4, cb[4]);
            break;
        case 0x5a: /* MODE SENSE(10) */
            tmp[1] = 6;
            tmp[3] = vd && vd->ro ? 0x80 : 0;
            msc_resp(m, tmp, 8, be16(cb + 7));
            break;
        case 0x25: /* READ CAPACITY(10) */
            put_be32(tmp, blocks_total - 1 > 0xffffffffULL ? 0xffffffffu : (u32)(blocks_total - 1));
            put_be32(tmp + 4, bsz);
            msc_resp(m, tmp, 8, 0);
            break;
        case 0x9e: /* SERVICE ACTION IN(16): READ CAPACITY(16) */
            if ((cb[1] & 0x1f) == 0x10) {
                put_be64(tmp, blocks_total - 1);
                put_be32(tmp + 8, bsz);
                msc_resp(m, tmp, 32, be32(cb + 10));
            } else {
                msc_set_sense(m, 0x05, 0x20, 0x00);
            }
            break;
        case 0x23: /* READ FORMAT CAPACITIES */
            tmp[3] = 8;
            put_be32(tmp + 4, (u32)blocks_total);
            tmp[8] = 0x02; /* formatted media */
            tmp[9] = bsz >> 16; tmp[10] = (bsz >> 8) & 0xff; tmp[11] = bsz & 0xff;
            msc_resp(m, tmp, 12, be16(cb + 7));
            break;
        case 0xa0: /* REPORT LUNS */
            tmp[3] = 8; /* LUN list length: one 8-byte entry (LUN 0) */
            msc_resp(m, tmp, 16, be32(cb + 6));
            break;
        case 0x43: { /* READ TOC/PMA/ATIP: one data track from LBA 0, then the lead-out */
            u8 toc[20] = {0};
            u32 n = 0;
            bool msf = cb[1] & 2;
            if (cd && (cb[2] & 0x0f) == 0) {
                toc[1] = 18; /* TOC data length, not counting these two bytes */
                toc[2] = toc[3] = 1; /* first / last track */
                toc[5] = 0x14;       /* ADR 1, data track */
                toc[6] = 1;
                toc_addr(toc + 8, 0, msf);
                toc[13] = 0x14;
                toc[14] = 0xaa; /* lead-out */
                toc_addr(toc + 16, (u32)blocks_total, msf);
                n = 20;
            } else if (cd && (cb[2] & 0x0f) == 1) { /* multi-session info: one session at track 1 */
                toc[1] = 10;
                toc[2] = toc[3] = 1;
                toc[5] = 0x14;
                toc[6] = 1;
                toc_addr(toc + 8, 0, msf);
                n = 12;
            }
            if (n)
                msc_resp(m, toc, n, be16(cb + 7));
            else
                msc_set_sense(m, 0x05, 0x24, 0x00); /* ILLEGAL REQUEST: invalid field in CDB */
            break;
        }
        case 0x46: { /* GET CONFIGURATION: DVD-ROM is the current profile */
            u8 cfg[16] = {0};
            if (!cd) {
                msc_set_sense(m, 0x05, 0x20, 0x00);
                break;
            }
            put_be32(cfg, 12);  /* data length: bytes after this field */
            cfg[7] = 0x10;      /* current profile 0x0010 = DVD-ROM */
            cfg[10] = 0x03;     /* feature 0x0000 (profile list), persistent + current */
            cfg[11] = 4;
            cfg[13] = 0x10;     /* profile descriptor: DVD-ROM, current */
            cfg[14] = 1;
            msc_resp(m, cfg, 16, be16(cb + 7));
            break;
        }
        case 0x4a: { /* GET EVENT STATUS NOTIFICATION (polled): media present, no change */
            u8 ev[8] = {0};
            if (!cd || !(cb[1] & 1)) {
                msc_set_sense(m, 0x05, 0x24, 0x00);
                break;
            }
            ev[1] = 6;    /* event data length */
            ev[2] = 4;    /* notification class: media */
            ev[3] = 0x10; /* supported event classes: media */
            ev[5] = 2;    /* media present */
            msc_resp(m, ev, 8, be16(cb + 7));
            break;
        }
        case 0xbb: /* SET CD SPEED */
            break;
        case 0xa8: case 0xaa: lba = be32(cb + 2); blocks = be32(cb + 6); break;   /* READ/WRITE(12) */
        case 0x28: case 0x2a: lba = be32(cb + 2); blocks = be16(cb + 7); break;   /* READ/WRITE(10) */
        case 0x88: case 0x8a: lba = be64(cb + 2); blocks = be32(cb + 10); break;  /* READ/WRITE(16) */
        default:
            msc_set_sense(m, 0x05, 0x20, 0x00); /* ILLEGAL REQUEST: invalid command operation code */
            break;
    }

    if (op == 0x28 || op == 0x88 || op == 0xa8 || op == 0x2a || op == 0x8a || op == 0xaa) {
        bool write = (op == 0x2a || op == 0x8a || op == 0xaa);
        if (lba + blocks > blocks_total) {
            msc_set_sense(m, 0x05, 0x21, 0x00); /* ILLEGAL REQUEST: LBA out of range */
        } else if (write && vd && vd->ro) {
            msc_set_sense(m, 0x07, 0x27, 0x00); /* DATA PROTECT: write protected */
        } else {
            m->disk_off = lba * bsz;
            m->data_left = blocks * bsz;
            m->from_disk = !write;
            m->to_disk = write;
        }
    } else if (m->resp_len) {
        m->data_left = m->resp_len;
    }

    static u32 failed_logged;
    if (logged < 40 || (m->status && failed_logged++ < 100)) {
        logged++;
        printf("xhci-msc: disk%u SCSI op=%#x lba=%lu blocks=%u hostlen=%u %s -> %s\n", vd ? vd->idx : 9, op,
               (unsigned long)lba, blocks, m->host_len, m->dir_in ? "in" : "out",
               m->status ? "FAILED" : "ok");
    }
}

/* A CBW arrived on the bulk-OUT endpoint: parse it, run the command, enter the data/status phase. */
/* The last SCSI commands per disk, kept for msc_dump() (what was the guest doing when the device got reset?). */
struct msc_hist_ent {
    u8 op, status;
    u32 tag, len;
    u64 off;
};
static struct msc_hist_ent msc_hist[HOSTSVC_MAX_DISKS][16];
static u32 msc_hist_n[HOSTSVC_MAX_DISKS];

static void msc_cbw(struct msc_state *m, const u8 *cbw, u32 len)
{
    if (len < 31 || be32(cbw) == 0 || cbw[0] != 'U' || cbw[1] != 'S' || cbw[2] != 'B' || cbw[3] != 'C') {
        printf("xhci-msc: bad CBW (len %u)\n", len);
        m->status = 1;
        m->host_len = 0;
        m->phase = MSC_STATUS;
        return;
    }
    m->tag = cbw[4] | (cbw[5] << 8) | (cbw[6] << 16) | ((u32)cbw[7] << 24);
    m->host_len = cbw[8] | (cbw[9] << 8) | (cbw[10] << 16) | ((u32)cbw[11] << 24);
    m->dir_in = cbw[12] & 0x80;
    m->moved = 0;
    bool sync_failed = false;
    if (m->vd && m->vd->host && (cbw[15] == 0x35 || cbw[15] == 0x91)) {
        sync_failed = !wp_flush_all(m->vd); /* SYNCHRONIZE CACHE: everything dirty goes to the Mac before the CSW */
        if (!sync_failed && m->vd->ans_lba0)
            sync_failed = !nvme_flush(1); /* ...and from the SSD's own cache to flash */
    }
    msc_scsi(m, cbw + 15);
    if (sync_failed)
        msc_set_sense(m, 0x03, 0x0c, 0x00); /* MEDIUM ERROR: write error */
    if (m->vd) {
        u32 di = m->vd - vdisks;
        if (di < HOSTSVC_MAX_DISKS) {
            struct msc_hist_ent *h = &msc_hist[di][msc_hist_n[di]++ & 15];
            h->op = cbw[15];
            h->status = m->status;
            h->tag = m->tag;
            h->len = m->host_len;
            h->off = m->disk_off;
        }
    }

    /* Bytes the device will move: its own data, capped by what the host asked for. */
    if (m->data_left > m->host_len)
        m->data_left = m->host_len;
    if (m->host_len == 0) {
        m->phase = MSC_STATUS;
    } else if (m->dir_in) {
        m->zero_fill = (m->data_left == 0) && m->status; /* failed command: pad with zeros */
        m->phase = MSC_DATA_IN;
    } else {
        m->phase = m->data_left ? MSC_DATA_OUT : MSC_STATUS;
    }
}

/* Supply up to `want` bytes of DATA-IN into the guest buffer at `buf`; returns bytes written. */
static u32 msc_supply(struct msc_state *m, u64 buf, u32 want)
{
    u32 n = want;
    if (m->zero_fill) {
        n = want < m->host_len - m->moved ? want : m->host_len - m->moved;
        u8 *d = (u8 *)buf;
        for (u32 i = 0; i < n; i++)
            d[i] = 0;
        dc_cvac_range((void *)buf, n);
        m->moved += n;
        return n;
    }
    if (n > m->data_left)
        n = m->data_left;
    if (n == 0)
        return 0;
    if (m->from_disk) {
        if (!vdisk_read(m->vd, m->disk_off, buf, n)) {
            msc_set_sense(m, 0x03, 0x11, 0x00); /* MEDIUM ERROR: unrecovered read error */
            m->data_left = 0;
            return 0;
        }
        m->disk_off += n;
    } else {
        xhci_copy_out(buf, m->resp + m->resp_pos, n);
        m->resp_pos += n;
    }
    m->data_left -= n;
    m->moved += n;
    return n;
}

/* One DATA-IN or STATUS (CSW) transfer descriptor on the bulk-IN ring. Returns true if a TD was consumed. */
static bool msc_in_td(struct xhci_dev *x, u32 sid)
{
    struct xhci_slot *s = &x->slot[sid];
    struct msc_state *m = &s->msc;
    struct xhci_ring *r = &s->ep[DCI_MSC_BULK_IN];
    if ((m->phase != MSC_DATA_IN && m->phase != MSC_STATUS) || !r->ptr)
        return false;
    u32 td_len = 0;
    bool td_short = false;
    for (int guard = 0; guard < 64; guard++) {
        struct xhci_trb *t = ring_peek(r);
        if (!t)
            return false; /* TD not fully published yet */
        u32 type = TRB_TYPE(t->control);
        u64 taddr = r->ptr;
        if (type == TRB_NORMAL) {
            u32 want = t->status & 0x1ffff;
            u32 got;
            if (m->phase == MSC_STATUS) {
                u8 csw[13] = {'U', 'S', 'B', 'S'};
                u32 resid = m->host_len - m->moved;
                csw[4] = m->tag; csw[5] = m->tag >> 8; csw[6] = m->tag >> 16; csw[7] = m->tag >> 24;
                csw[8] = resid; csw[9] = resid >> 8; csw[10] = resid >> 16; csw[11] = resid >> 24;
                csw[12] = m->status;
                got = want < 13 ? want : 13;
                xhci_copy_out(t->param, csw, got);
                m->phase = MSC_IDLE;
            } else {
                got = msc_supply(m, t->param, want);
            }
            td_len += got;
            if (got < want)
                td_short = true;
            ring_advance(r);
            if (!(t->control & TRB_CH)) { /* the TD ends on this TRB (no Event Data TRB) */
                if (t->control & TRB_IOC)
                    xfer_event(x, sid, DCI_MSC_BULK_IN, taddr, td_short ? CC_SHORT_PACKET : CC_SUCCESS,
                               want - got, false);
                goto done;
            }
            continue;
        }
        if (type == TRB_EVENT_DATA) {
            if (t->control & TRB_IOC)
                xfer_event(x, sid, DCI_MSC_BULK_IN, t->param, td_short ? CC_SHORT_PACKET : CC_SUCCESS,
                           td_len, true);
            ring_advance(r);
            goto done;
        }
        ring_advance(r); /* unexpected TRB type: skip */
    }
done:
    if (m->phase == MSC_DATA_IN && (m->data_left == 0 && !m->zero_fill ? true : m->moved >= m->host_len))
        m->phase = MSC_STATUS;
    return true;
}

/* One CBW or DATA-OUT transfer descriptor on the bulk-OUT ring. Returns true if a TD was consumed. */
static bool msc_out_td(struct xhci_dev *x, u32 sid)
{
    struct xhci_slot *s = &x->slot[sid];
    struct msc_state *m = &s->msc;
    struct xhci_ring *r = &s->ep[DCI_MSC_BULK_OUT];
    if ((m->phase != MSC_IDLE && m->phase != MSC_DATA_OUT) || !r->ptr)
        return false;
    u32 td_len = 0;
    for (int guard = 0; guard < 64; guard++) {
        struct xhci_trb *t = ring_peek(r);
        if (!t)
            return false; /* TD not fully published yet */
        u32 type = TRB_TYPE(t->control);
        u64 taddr = r->ptr;
        if (type == TRB_NORMAL) {
            u32 want = t->status & 0x1ffff;
            if (m->phase == MSC_IDLE) {
                msc_cbw(m, (const u8 *)t->param, want);
            } else {
                u32 n = want < m->data_left ? want : m->data_left;
                if (n && !vdisk_write(m->vd, m->disk_off, t->param, n)) {
                    msc_set_sense(m, 0x03, 0x0c, 0x00); /* MEDIUM ERROR: write error */
                    m->data_left = 0;
                } else {
                    m->disk_off += n;
                    m->data_left -= n;
                    m->moved += n;
                }
            }
            td_len += want;
            ring_advance(r);
            if (!(t->control & TRB_CH)) {
                if (t->control & TRB_IOC)
                    xfer_event(x, sid, DCI_MSC_BULK_OUT, taddr, CC_SUCCESS, 0, false);
                goto done;
            }
            continue;
        }
        if (type == TRB_EVENT_DATA) {
            if (t->control & TRB_IOC)
                xfer_event(x, sid, DCI_MSC_BULK_OUT, t->param, CC_SUCCESS, td_len, true);
            ring_advance(r);
            goto done;
        }
        ring_advance(r);
    }
done:
    if (m->phase == MSC_DATA_OUT && m->data_left == 0)
        m->phase = MSC_STATUS; /* the data is in the write-back cache (see WP_*) */
    return true;
}

/* Run both bulk rings until neither makes progress (BOT is strictly alternating, but a doorbell can arrive
 * before the other direction's TD is published). */
static void msc_pump(struct xhci_dev *x, u32 sid)
{
    static bool first[HOSTSVC_MAX_DISKS] = {true, true};
    struct vdisk *vd = x->slot[sid].msc.vd;
    if (vd && first[vd - vdisks]) {
        first[vd - vdisks] = false;
        printf("xhci-msc: guest is driving mass-storage disk %u (%lu MiB, %s%s)\n", vd->idx,
               (unsigned long)(vd->bytes >> 20), vd->host ? "image on the Mac" : "RAM",
               vd->ro ? ", read-only" : "");
    }
    for (int i = 0; i < 64; i++) {
        bool a = msc_out_td(x, sid);
        bool b = msc_in_td(x, sid);
        if (!a && !b)
            break;
    }
}

/* Print everything about a mass-storage slot's state; called when the guest resets or restarts one of its endpoints,
 * which a healthy stack does not do. */
static void msc_dump(struct xhci_dev *x, u32 sid, const char *why)
{
    static u32 dumps;
    if (sid < 1 || sid > x->nslots || x->slot[sid].kind != DEV_MSC || dumps >= 12)
        return;
    dumps++;
    struct xhci_slot *s = &x->slot[sid];
    struct msc_state *m = &s->msc;
    printf("xhci-msc: DUMP (%s) slot %u: phase=%d tag=%#x host_len=%u moved=%u data_left=%u status=%u dir_in=%d\n",
           why, sid, (int)m->phase, m->tag, m->host_len, m->moved, m->data_left, m->status, (int)m->dir_in);
    for (int dci = DCI_MSC_BULK_IN; dci <= DCI_MSC_BULK_OUT; dci++) {
        struct xhci_ring *r = &s->ep[dci];
        printf("xhci-msc:   %s ring ptr=%#lx cs=%d", dci == DCI_MSC_BULK_IN ? "IN " : "OUT", (unsigned long)r->ptr,
               (int)r->cs);
        if (r->ptr) {
            struct xhci_trb *t = (struct xhci_trb *)r->ptr;
            printf("  next TRB param=%#lx status=%#x control=%#x (cycle %d)", (unsigned long)t->param, t->status,
                   t->control, (int)(t->control & TRB_C));
        }
        printf("\n");
    }
    printf("xhci-msc:   event ring: producer %u/%u, guest consumer %u, queued %u (peak %u, ever %lu, dropped %lu), "
           "usbsts=%#x iman=%#x\n",
           x->er_idx, x->er_size, er_consumer_idx(x), x->pend_count, x->pend_peak, (unsigned long)x->pend_queued,
           (unsigned long)x->pend_dropped, x->usbsts, x->iman);
    if (m->vd) {
        u32 di = m->vd - vdisks;
        if (di < HOSTSVC_MAX_DISKS)
            for (u32 k = 0; k < 8 && k < msc_hist_n[di]; k++) {
                struct msc_hist_ent *h = &msc_hist[di][(msc_hist_n[di] - 1 - k) & 15];
                printf("xhci-msc:   cmd -%u: op=%#04x tag=%#x len=%u off=%#lx status=%u\n", k, h->op, h->tag, h->len,
                       (unsigned long)h->off, h->status);
            }
    }
}

/*
 * Firmware-phase disk.  Mu has no storage driver of its own, so the small UEFI loader that the RAM disk boots
 * (tools/uefi-loader) cannot see the Windows disk.  It asks for sectors of host disk 0 with an SMCCC
 * vendor-specific-hypervisor HVC instead, and publishes them to Windows Boot Manager as a Block I/O device.  The
 * data goes through the same cache and host RPC as the emulated USB disk, so what the loader wrote is what
 * Windows later reads over USB.  Calls (x0 = PVBLK_FN_BASE + n, results in x0 = 0 / error, x1..):
 *   0 INFO   -> x1 = bytes, x2 = block size (512)
 *   1 READ   x1 = lba, x2 = blocks, x3 = guest PA of the buffer
 *   2 WRITE  same
 *   3 FLUSH
 *   4 LOG    x1 = guest PA of a NUL-terminated string, printed on the host console
 *   5 KEYS   x1 = 1 resets the latch -> x1 bit 0 Command held now, bit 1 Command seen since the reset
 *   6 RECOVERY  press F8 for Windows Boot Manager for 8 s ("hold Command for recovery options")
 */
#define PVBLK_FN_BASE  0xC600A000u
#define PVBLK_FN_COUNT 8u
#define PVBLK_BLOCK    512u
#define PVBLK_MAX_XFER (4u << 20)

bool hv_pvblk_owns(u64 fn)
{
    return (fn >> 32) == 0 && (u32)fn >= PVBLK_FN_BASE && (u32)fn < PVBLK_FN_BASE + PVBLK_FN_COUNT;
}

bool hv_pvblk_hvc(struct exc_info *ctx)
{
    u64 *r = ctx->regs;
    if (!hv_pvblk_owns(r[0]))
        return false;
    u32 fn = (u32)r[0] - PVBLK_FN_BASE;
    static u32 nio;
    struct vdisk *vd = NULL;
    for (u32 i = 0; i < nvdisks; i++)
        if (vdisks[i].idx == 0 && !vdisks[i].cdrom)
            vd = &vdisks[i];

    if (fn == 4) { /* LOG */
        char line[160];
        const char *s = (const char *)r[1];
        u32 n = 0;
        while (n < sizeof(line) - 1 && s[n])
            n++;
        memcpy(line, s, n);
        line[n] = 0;
        printf("uefi-loader: %s\n", line);
        r[0] = 0;
        return true;
    }
    if (fn == 5) { /* KEYS: x1 = 1 resets the latch */
        if (r[1])
            kbd_cmd_seen = kbd_mod_now & HID_MOD_CMD;
        r[1] = ((kbd_mod_now & HID_MOD_CMD) ? 1 : 0) | (kbd_cmd_seen ? 2 : 0);
        r[0] = 0;
        return true;
    }
    if (fn == 6) { /* RECOVERY: F8 for Windows Boot Manager, every 150 ms for 8 s */
        u64 f = mrs(CNTFRQ_EL0);
        rec_f8_until = mrs(CNTPCT_EL0) + 8 * f;
        rec_f8_next = 0;
        printf("uefi-loader: Command held -- pressing F8 for Windows Boot Manager's recovery options\n");
        r[0] = 0;
        return true;
    }
    if (fn <= 3 && hv_natdisk_pv(fn, r))
        return true; /* native mode: the loader reads and writes the native disk (hv_vnvme.c) */
    if (!vd) {
        r[0] = ~0ULL; /* no host disk 0 */
        return true;
    }
    vd_ctx = ctx;
    switch (fn) {
        case 0:
            r[1] = vd->bytes;
            r[2] = PVBLK_BLOCK;
            r[0] = 0;
            return true;
        case 1:
        case 2: {
            bool wr = fn == 2;
            u64 lba = r[1], blocks = r[2], pa = r[3];
            u64 bytes = blocks * PVBLK_BLOCK;
            bool ok = blocks && bytes <= PVBLK_MAX_XFER && lba * PVBLK_BLOCK + bytes <= vd->bytes && pa;
            if (ok)
                ok = wr ? vdisk_write(vd, lba * PVBLK_BLOCK, pa, (u32)bytes) : vdisk_read(vd, lba * PVBLK_BLOCK, pa, (u32)bytes);
            if (nio < 12 || !ok || (nio & 0x3ff) == 0)
                printf("uefi-loader: disk %s lba %#lx blocks %lu pa %#lx -> %s\n", wr ? "write" : "read",
                       (unsigned long)lba, (unsigned long)blocks, (unsigned long)pa, ok ? "ok" : "FAILED");
            nio++;
            r[0] = ok ? 0 : 1;
            return true;
        }
        case 3:
            r[0] = ((vd->wp_dirty && !wp_flush_all(vd)) || (vd->ans_lba0 && !nvme_flush(1))) ? 1 : 0;
            return true;
    }
    r[0] = ~0ULL;
    return true;
}

#else
static void msc_dump(struct xhci_dev *x, u32 sid, const char *why)
{
    (void)x;
    (void)sid;
    (void)why;
}

void hv_xhci_tick(struct exc_info *ctx)
{
    (void)ctx;
}

bool hv_pvblk_owns(u64 fn)
{
    (void)fn;
    return false;
}

bool hv_pvblk_hvc(struct exc_info *ctx)
{
    (void)ctx;
    return false;
}
#endif /* XHCI_ENABLE_MSC */

/* Walk the command ring, execute each command, post a Command Completion event.
 * Bounded so a malformed ring cannot spin the hypervisor. */
static void xhci_run_command_ring(struct xhci_dev *x)
{
    if (!x->cmd_ring)
        return;
    for (int guard = 0; guard < 64; guard++) {
        struct xhci_trb *trb = (struct xhci_trb *)x->cmd_ring;
        if (((trb->control & TRB_C) != 0) != x->cmd_ccs)
            break;                   /* producer has not filled this slot yet */
        u32 type = TRB_TYPE(trb->control);
        if (type == TRB_LINK) {
            x->cmd_ring = trb->param & ~0xfULL;
            if (trb->control & BIT(1))
                x->cmd_ccs = !x->cmd_ccs;
            continue;
        }
        u64 cmd_addr = x->cmd_ring;
        u32 cmd_sid = (trb->control >> 24) & 0xff; /* slot id field of slot-specific commands */
        u32 slot_id = cmd_sid;
        u32 cc = CC_SUCCESS;
        switch (type) {
            case TRB_ENABLE_SLOT: {
                slot_id = 0;
                for (u32 i = 1; i <= x->nslots; i++) {
                    if (!x->slot[i].enabled) {
                        x->slot[i].enabled = true;
                        slot_id = i;
                        break;
                    }
                }
                if (!slot_id)
                    cc = 9; /* No Slots Available Error */
                break;
            }
            case TRB_ADDRESS_DEVICE: xhci_address_device(x, cmd_sid, trb->param & ~0xfULL); break;
            case TRB_CONFIGURE_ENDPOINT: xhci_configure_endpoint(x, cmd_sid, trb->param & ~0xfULL); break;
            case TRB_DISABLE_SLOT:
                if (cmd_sid >= 1 && cmd_sid <= x->nslots)
                    memset(&x->slot[cmd_sid], 0, sizeof(x->slot[cmd_sid]));
                break;
            case TRB_RESET_DEVICE:
                msc_dump(x, cmd_sid, "Reset Device");
                if (cmd_sid >= 1 && cmd_sid <= x->nslots) {
                    struct xhci_slot *s = &x->slot[cmd_sid];
                    for (int d = 2; d < 32; d++)
                        s->ep[d] = (struct xhci_ring){0};
                    s->addressed = false;
                    memset(&s->msc, 0, sizeof(s->msc));
                }
                break;
            case TRB_SET_TR_DEQUEUE: { /* new dequeue pointer + DCS for one endpoint's ring */
                u32 dci = (trb->control >> 16) & 0x1f;
                msc_dump(x, cmd_sid, "Set TR Dequeue");
                if (cmd_sid >= 1 && cmd_sid <= x->nslots && dci >= 1 && dci < 32) {
                    x->slot[cmd_sid].ep[dci].ptr = trb->param & ~0xfULL;
                    x->slot[cmd_sid].ep[dci].cs = trb->param & 1;
                }
                break;
            }
            default: break;          /* Evaluate Context, Stop Endpoint, No-Op, etc.: accept */
        }
        u32 ep_id = (trb->control >> 16) & 0x1f;
        static u32 cmd_logged;
        if (type == TRB_STOP_ENDPOINT) {
            msc_dump(x, slot_id, "Stop Endpoint");
            static u32 stopep_count;
            if (++stopep_count <= 5)
                printf("xhci: command STOP_EP slot=%u ep=%u\n", slot_id, ep_id);
        } else if (cmd_logged++ < 40) {
            printf("xhci: command type=%u slot=%u ep=%u cc=%u\n", type, slot_id, ep_id, cc);
        }
        xhci_raise_event(x, cmd_addr, cc << 24, TRB_SET_TYPE(TRB_CMD_COMPLETION) | (slot_id << 24));
        x->cmd_ring += sizeof(struct xhci_trb);
    }
}

static void xhci_reset(struct xhci_dev *x)
{
    x->usbcmd = 0;
    x->usbsts = USBSTS_HCH | USBSTS_CNR;
    x->crcr = 0;
    x->dcbaap = 0;
    x->config = 0;
    x->iman = 0;
    x->imod = 0;
    x->erstsz = 0;
    x->erstba = 0;
    x->erdp = 0;
    x->cmd_ring = 0;
    x->er_ptr = 0;
    x->pend_head = x->pend_count = 0;
    memset(x->slot, 0, sizeof(x->slot));
    /* USB2 root ports, powered, nothing attached yet. */
    for (u32 p = 0; p < XHCI_MAX_PORTS; p++)
        x->portsc[p] = PORTSC_PP;
    /* Controller becomes ready shortly after reset. */
    x->usbsts &= ~USBSTS_CNR;
}

/* Advertise every port with a (virtual) device already attached, so Windows resets each and
 * enumerates it. Called once the controller is running. */
static void xhci_attach_ports(struct xhci_dev *x)
{
    for (u32 p = 0; p < x->nports; p++) {
        x->portsc[p] |= PORTSC_CCS | PORTSC_CSC | PORTSC_SPEED_HS;
        x->usbsts |= USBSTS_PCD;
        xhci_raise_event(x, ((u64)(p + 1)) << 24, 0,
                         TRB_SET_TYPE(TRB_PORT_STATUS_CHANGE) | (CC_SUCCESS << 24));
    }
}

static bool handle_xhci(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    struct xhci_dev *x = the_xhci;
    vd_ctx = ctx; /* host-backed disk I/O made while serving this access needs the exception context */
    if (!x || (addr & ~(u64)(XHCI_MMIO_SIZE - 1)) != x->base)
        return false;
    u32 off = addr & (XHCI_MMIO_SIZE - 1);
    static bool first_access = true;
    if (first_access) {
        first_access = false;
        printf("xhci: guest first MMIO access (off=%#x) -- usbxhci bound\n", off);
    }

    if (x->verbose)
        printf("xhci: %s off=%#x %s%#lx\n", write ? "W" : "R", off, write ? "<- " : "", write ? *val : 0);

    /* xHCI 64-bit registers (CRCR/DCBAAP/ERSTBA/ERDP) may be accessed with a
     * single 64-bit load/store when AC64=1, which Windows' usbxhci does. Split
     * such an access into two 32-bit halves so the low/high register cases
     * below assemble the full 64-bit value. Without this, a 64-bit store kept
     * only the low dword via (u32)*val, truncating ring pointers (guest RAM is
     * above 4 GiB) so the command-ring deref faulted aura at EL2. */
    if (width == 3) {
        u64 lo = 0, hi = 0;
        if (write) {
            lo = (u32)*val;
            hi = *val >> 32;
            if (!handle_xhci(ctx, addr, &lo, true, 2))
                return false;
            return handle_xhci(ctx, addr + 4, &hi, true, 2);
        }
        if (!handle_xhci(ctx, addr, &lo, false, 2))
            return false;
        if (!handle_xhci(ctx, addr + 4, &hi, false, 2))
            return false;
        *val = (lo & 0xffffffffULL) | (hi << 32);
        return true;
    }

    /* ---- capability registers (read-only) ---- */
    if (!write && off < XHCI_CAPLEN) {
        switch (off) {
            case XHCI_CAPLENGTH: *val = XHCI_CAPLEN | (XHCI_HCIVERSION << 16); return true;
            /* MaxSlots, 1 interrupter, MaxPorts */
            case XHCI_HCSPARAMS1: *val = x->nslots | (1u << 8) | (x->nports << 24); return true;
            case XHCI_HCSPARAMS2: *val = 0; return true;
            case XHCI_HCSPARAMS3: *val = 0; return true;
            /* AC64 (64-bit), xECP at XHCI_XECP_DWORDS */
            case XHCI_HCCPARAMS1: *val = BIT(0) | (XHCI_XECP_DWORDS << 16); return true;
            case XHCI_DBOFF: *val = XHCI_DBOFF_VAL; return true;
            case XHCI_RTSOFF: *val = XHCI_RTSOFF_VAL; return true;
            case XHCI_HCCPARAMS2: *val = 0; return true;
            default: *val = 0; return true;
        }
    }

    /* ---- extended capabilities: Supported Protocol (USB 2.0, ports 1..nports) ---- */
    if (!write && off >= (XHCI_XECP_DWORDS * 4) && off < (XHCI_XECP_DWORDS * 4) + 0x10) {
        u32 x0 = off - XHCI_XECP_DWORDS * 4;
        switch (x0) {
            case 0x0: *val = 0x02 | (0 << 8) | (0 << 16) | (2 << 24); return true; /* cap id 2, next 0, ver 2.0 */
            case 0x4: *val = 0x20425355; return true; /* "USB " */
            case 0x8: *val = (1u) | (x->nports << 8); return true; /* compatible port offset 1, count */
            case 0xc: *val = 0; return true;
            default: *val = 0; return true;
        }
    }

    /* ---- operational registers (base + CAPLEN) ---- */
    if (off >= XHCI_CAPLEN && off < XHCI_RTSOFF_VAL) {
        u32 o = off - XHCI_CAPLEN;

        /* port register sets: PORTSC at +0 of each 0x10-byte set; the rest read as zero */
        if (o >= XHCI_PORTREGS && o < XHCI_PORTREGS + 0x10 * XHCI_MAX_PORTS) {
            u32 port = (o - XHCI_PORTREGS) / 0x10;
            u32 reg = (o - XHCI_PORTREGS) % 0x10;
            if (port >= x->nports || reg != 0) {
                if (!write)
                    *val = 0;
                return true;
            }
            if (!write) {
                *val = x->portsc[port];
                return true;
            }
            u32 v = *val;
            x->portsc[port] &= ~(v & PORTSC_RW1C);        /* write-1-to-clear change bits */
            if (v & PORTSC_PR) {                           /* port reset -> enable, signal PRC */
                x->portsc[port] |= PORTSC_PED;
                x->portsc[port] &= ~PORTSC_PR;
                x->portsc[port] |= PORTSC_PRC;
                xhci_raise_event(x, ((u64)(port + 1)) << 24, 0,
                                 TRB_SET_TYPE(TRB_PORT_STATUS_CHANGE) | (CC_SUCCESS << 24));
            }
            x->portsc[port] = (x->portsc[port] & ~PORTSC_PP) | (v & PORTSC_PP);
            return true;
        }

        if (write) {
            switch (o) {
                case XHCI_USBCMD:
                    if ((*val & USBCMD_HCRST) && !(x->usbcmd & USBCMD_HCRST)) {
                        xhci_reset(x);
                        return true;
                    }
                    x->usbcmd = *val & (USBCMD_RS | USBCMD_INTE | USBCMD_HSEE);
                    if (*val & USBCMD_RS) {
                        x->usbsts &= ~USBSTS_HCH;
                        xhci_attach_ports(x);
                    } else {
                        x->usbsts |= USBSTS_HCH;
                    }
                    return true;
                case XHCI_USBSTS:
                    x->usbsts &= ~(*val & (USBSTS_HSE | USBSTS_EINT | USBSTS_PCD));
                    return true;
                case XHCI_DNCTRL: x->dnctrl = *val; return true;
                case XHCI_CRCR: x->crcr = (x->crcr & 0xffffffff00000000ULL) | (u32)*val;
                    x->cmd_ring = x->crcr & CRCR_PTR_MASK; x->cmd_ccs = x->crcr & CRCR_RCS; return true;
                case XHCI_CRCR + 4: x->crcr = (x->crcr & 0xffffffffULL) | (*val << 32);
                    x->cmd_ring = x->crcr & CRCR_PTR_MASK; return true;
                case XHCI_DCBAAP: x->dcbaap = (x->dcbaap & 0xffffffff00000000ULL) | (u32)*val; return true;
                case XHCI_DCBAAP + 4: x->dcbaap = (x->dcbaap & 0xffffffffULL) | (*val << 32); return true;
                case XHCI_CONFIG: x->config = *val; return true;
                default: return true;
            }
        } else {
            switch (o) {
                case XHCI_USBCMD: *val = x->usbcmd; return true;
                case XHCI_USBSTS: *val = x->usbsts; return true;
                case XHCI_PAGESIZE: *val = 1; return true; /* 4 KiB */
                case XHCI_DNCTRL: *val = x->dnctrl; return true;
                case XHCI_CRCR: *val = (u32)x->crcr; return true;
                case XHCI_CRCR + 4: *val = x->crcr >> 32; return true;
                case XHCI_DCBAAP: *val = (u32)x->dcbaap; return true;
                case XHCI_DCBAAP + 4: *val = x->dcbaap >> 32; return true;
                case XHCI_CONFIG: *val = x->config; return true;
                default: *val = 0; return true;
            }
        }
    }

    /* ---- runtime registers (base + RTSOFF) ---- */
    if (off >= XHCI_RTSOFF_VAL && off < XHCI_DBOFF_VAL) {
        u32 r = off - XHCI_RTSOFF_VAL;
        if (write) {
            switch (r) {
                case XHCI_IR0 + IR_IMAN:
                    /* IP is write-1-to-clear; IE is RW */
                    if (*val & IMAN_IP) {
                        x->iman &= ~IMAN_IP;
                    }
                    x->iman = (x->iman & ~IMAN_IE) | (*val & IMAN_IE);
                    return true;
                case XHCI_IR0 + IR_IMOD: x->imod = *val; return true;
                case XHCI_IR0 + IR_ERSTSZ: x->erstsz = *val; return true;
                case XHCI_IR0 + IR_ERSTBA: x->erstba = (x->erstba & 0xffffffff00000000ULL) | (u32)*val; return true;
                case XHCI_IR0 + IR_ERSTBA + 4: x->erstba = (x->erstba & 0xffffffffULL) | (*val << 32);
                    xhci_load_event_ring(x); return true;
                case XHCI_IR0 + IR_ERDP:
                    x->erdp = (x->erdp & 0xffffffff00000000ULL) | (u32)*val;
                    xhci_drain_pending(x);
                    return true;
                case XHCI_IR0 + IR_ERDP + 4:
                    x->erdp = (x->erdp & 0xffffffffULL) | (*val << 32);
                    xhci_drain_pending(x);
                    return true;
                default: return true;
            }
        } else {
            switch (r) {
                case XHCI_MFINDEX: *val = 0; return true;
                case XHCI_IR0 + IR_IMAN: *val = x->iman; return true;
                case XHCI_IR0 + IR_IMOD: *val = x->imod; return true;
                case XHCI_IR0 + IR_ERSTSZ: *val = x->erstsz; return true;
                case XHCI_IR0 + IR_ERSTBA: *val = (u32)x->erstba; return true;
                case XHCI_IR0 + IR_ERSTBA + 4: *val = x->erstba >> 32; return true;
                case XHCI_IR0 + IR_ERDP: *val = (u32)x->erdp; return true;
                case XHCI_IR0 + IR_ERDP + 4: *val = x->erdp >> 32; return true;
                default: *val = 0; return true;
            }
        }
    }

    /* ---- doorbell array (base + DBOFF): DB0 = command ring, DBn = slot n (target DCI in low byte) ---- */
    if (off >= XHCI_DBOFF_VAL && off < XHCI_MMIO_SIZE) {
        if (write) {
            u32 db = (off - XHCI_DBOFF_VAL) / 4;
            if (db == 0) {
                xhci_run_command_ring(x);
            } else if (db <= x->nslots) {
                u32 target = *val & 0xff;
                struct xhci_slot *s = &x->slot[db];
                if (target == DCI_EP0) {
                    xhci_run_ep0(x, db);
                } else if ((s->kind == DEV_KBD || s->kind == DEV_MOUSE) && target == DCI_KBD_INT_IN) {
                    xhci_run_interrupt(x, s);
                }
#if XHCI_ENABLE_MSC
                else if (s->kind == DEV_MSC && (target == DCI_MSC_BULK_IN || target == DCI_MSC_BULK_OUT)) {
                    msc_pump(x, db);
                }
#endif
            }
        } else {
            *val = 0;
        }
        return true;
    }

    if (!write)
        *val = 0;
    return true;
}

void hv_map_xhci(u64 base, int irq)
{
    struct xhci_dev *x = calloc(1, sizeof(*x));
    x->base = base;
    x->irq = irq;
    x->verbose = false;
    x->nslots = 2;
    x->nports = 2;
#if XHCI_ENABLE_MSC
    /*
     * Disks: every image the host attached (hv_hostsvc.h), else one 32 MiB RAM disk. The host fills
     * the shared block before the guest starts, so the topology is fixed here.
     */
    struct hostsvc_shared *hs = hv_hostsvc_shared();
    nvdisks = 0;
    for (u32 i = 0; i < HOSTSVC_MAX_DISKS; i++) {
        if (!hs->disk_bytes[i])
            continue;
        if (i == 0 && hv_natdisk_is_boot()) {
            printf("xhci: host disk 0 is not attached: Windows boots from the native disk (NVMe)\n");
            continue;
        }
        struct vdisk *vd = &vdisks[nvdisks];
        vd->idx = i;
        vd->host = true;
        vd->cdrom = hs->disk_flags[i] & HOSTSVC_DISK_CDROM;
        vd->ro = (hs->disk_flags[i] & HOSTSVC_DISK_RO) || vd->cdrom;
        vd->block = vd->cdrom ? 2048 : MSC_BLOCK;
        vd->bytes = hs->disk_bytes[i] - hs->disk_bytes[i] % vd->block;
        if (ans_cfg_lba0[i]) {
            if (vd->cdrom || vd->bytes % SZ_4K || ans_cfg_off[i] + ans_cfg_blocks[i] * SZ_4K > vd->bytes) {
                printf("xhci: disk %u (%lu MiB) does not fit its SSD range; served from the Mac\n", i,
                       (unsigned long)(vd->bytes >> 20));
            } else {
                vd->ans_lba0 = ans_cfg_lba0[i];
                vd->ans_blocks = ans_cfg_blocks[i];
                vd->ans_off = ans_cfg_off[i];
            }
        }
        vd->rc_data = calloc(VD_LINES, VD_LINE);
        vd->rc_tag = calloc(VD_LINES, sizeof(u64));
        if (!vd->ro) {
            vd->wp_pages = wp_pick_pages();
            if (vd->wp_pages) {
                vd->wp_data = calloc(vd->wp_pages, WP_SIZE);
                vd->wp_tag = calloc(vd->wp_pages, sizeof(u64));
                vd->wg_stage = calloc(vd->wp_pages, WP_SIZE);
                vd->wg_ents = calloc(vd->wp_pages, sizeof(struct wg_ent));
                vd->wg_slot = calloc(vd->wp_pages, sizeof(u32));
                vd->wg_pages = calloc(vd->wp_pages, sizeof(u32));
            }
            vd->bytes -= vd->bytes % WP_SIZE;
        }
        if (!vd->bytes || !vd->rc_data || !vd->rc_tag || (!vd->ro && (!vd->wp_data || !vd->wp_tag))) {
            printf("xhci: cannot set up host disk %u (%lu MiB); skipping it\n", i,
                   (unsigned long)(vd->bytes >> 20));
            memset(vd, 0, sizeof(*vd));
            continue;
        }
        nvdisks++;
    }
    if (!nvdisks) {
        struct vdisk *vd = &vdisks[0];
        vd->idx = 0;
        vd->block = MSC_BLOCK;
        vd->bytes = MSC_DISK_BYTES;
        vd->ram = calloc(1, vd->bytes);
        if (vd->ram) {
            nvdisks = 1;
        } else {
            printf("xhci: could not allocate the %lu MiB RAM disk; keyboard only\n",
                   (unsigned long)(vd->bytes >> 20));
            memset(vd, 0, sizeof(*vd));
        }
    }
    x->nslots = 2 + nvdisks;
    x->nports = 2 + nvdisks;
#endif
    xhci_reset(x);
    the_xhci = x;
    hv_map_hook(base, handle_xhci, XHCI_MMIO_SIZE);
    printf("xhci: emulated controller at %#lx irq %d (%u port(s): keyboard + mouse + %u disk(s))\n",
           (unsigned long)base, irq, x->nports, nvdisks);
    for (u32 i = 0; i < nvdisks; i++) {
        printf("xhci:   port %u: %s %s %u, %lu MiB%s\n", XHCI_PORT_DISK0 + i,
               vdisks[i].ans_lba0 ? "SSD-backed" : vdisks[i].host ? "host-backed" : "RAM",
               vdisks[i].cdrom ? "DVD-ROM" : "disk", vdisks[i].idx, (unsigned long)(vdisks[i].bytes >> 20),
               vdisks[i].ro ? ", read-only" : "");
        if (vdisks[i].wp_pages)
            printf("xhci:   disk %u write-back cache %u MiB (heap free %lu MiB)\n", vdisks[i].idx,
                   vdisks[i].wp_pages >> 8, (unsigned long)((heapblock_limit() - heapblock_high_water()) >> 20));
    }
}
