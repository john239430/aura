/* SPDX-License-Identifier: MIT */
/*
 * A synthetic PCI NVMe controller for Windows on the J715 (windows-boot-air), so Windows boots from the Air's
 * internal SSD as an ordinary internal NVMe disk -- not as Windows To Go on an emulated USB disk.
 *
 *   PCI     bus 0 device 0 function 0 behind an EL2-trapped ECAM (HV_VNVME_ECAM_BASE, bus 0 only); class
 *           010802 (NVM Express, so stornvme binds); no capabilities, so Windows uses INTA#, which the host
 *           bridge's _PRT routes to GSIV 988. BAR0 (64-bit, 16 KiB) is fixed at HV_VNVME_BAR_BASE, the bridge's
 *           only memory window. Mu publishes MCFG and the PNP0A08 bridge (GenericBoardPkg, NTASI_ENABLE_VNVME).
 *   NVMe    1.4, one namespace of 512-byte LBAs: the native disk below. Admin and I/O commands run
 *           synchronously when the guest rings a submission doorbell; completions are posted and the
 *           interrupt raised at once. Up to 8 I/O queue pairs, 128 KiB per command, volatile write cache
 *           (FLUSH and FUA reach the SSD).
 *   Disk    512-byte sectors in regions set up by the host (P_NATDISK_*): on the internal SSD (namespace 1,
 *           4 KiB LBAs, every byte inside nvme.c's write fence) or in EL2 RAM. The UEFI loader's PV disk
 *           (hv_xhci.c, calls 0-3) reads and writes the same disk before Windows starts.
 *
 * Guest RAM is identity mapped at EL2 (as hv_xhci.c relies on); guest memory is read after a clean+invalidate
 * and written followed by a clean, so it does not matter whether Windows maps its buffers cacheable.
 * One lock serialises everything: queue state, the bounce buffers and nvme.c are shared by all CPUs.
 */
#include "hv.h"
#include "hv_vnvme.h"
#include "assert.h"
#include "malloc.h"
#include "memory.h"
#include "nvme.h"
#include "smp.h"
#include "string.h"
#include "utils.h"
#ifdef ENABLE_VGIC_MODULE
#include "hv_vgic.h"
#endif

static DECLARE_SPINLOCK(vnvme_lock);

/* ---------------------------------------------------------------- the native disk */

#define NAT_SECTOR      512u
#define NAT_MAX_REGIONS 16

struct nat_region {
    u64 first, count; /* 512-byte LBAs */
    u64 ssd_byte;     /* SSD byte address of `first` (namespace 1), if !ram */
    u8 *ram;          /* EL2 RAM backing, count * 512 bytes */
};

static struct nat_region nat_regions[NAT_MAX_REGIONS];
static u32 nat_nregions;
static u64 nat_sectors;
static bool nat_enabled;
static bool nat_boot; /* the boot disk: replaces host disk 0 and serves the loader's PV disk */
static u8 *nat_bounce; /* 1 MiB, 16 KiB aligned: nvme.c's DMA buffer */
static u64 nat_reads, nat_writes, nat_read_bytes, nat_write_bytes, nat_flushes, nat_fua, nat_errors;

void hv_natdisk_reset(void)
{
    nat_nregions = 0;
    nat_sectors = 0;
    nat_enabled = false;
    nat_boot = false;
}

bool hv_natdisk_add(u64 first, u64 count, u64 ssd_byte, u64 ram_pa)
{
    if (nat_enabled || nat_nregions >= NAT_MAX_REGIONS || !count || first + count < first)
        return false;
    for (u32 i = 0; i < nat_nregions; i++) {
        struct nat_region *r = &nat_regions[i];
        if (first < r->first + r->count && r->first < first + count) {
            printf("natdisk: region %#lx+%#lx overlaps region %u; refused\n", (unsigned long)first,
                   (unsigned long)count, i);
            return false;
        }
    }
    if (!ram_pa) {
        u64 lo = nvme_write_fence_lo() * SZ_4K, hi = nvme_write_fence_hi() * SZ_4K;
        if (!lo || ssd_byte < lo || ssd_byte + count * NAT_SECTOR > hi) {
            printf("natdisk: region %#lx+%#lx -> SSD byte %#lx is outside the write fence; refused\n",
                   (unsigned long)first, (unsigned long)count, (unsigned long)ssd_byte);
            return false;
        }
    }
    nat_regions[nat_nregions++] =
        (struct nat_region){first, count, ram_pa ? 0 : ssd_byte, ram_pa ? (u8 *)ram_pa : NULL};
    return true;
}

bool hv_natdisk_enable(u64 sectors, u64 flags)
{
    if (!nat_bounce)
        nat_bounce = memalign(SZ_16K, SZ_1M);
    if (!nat_bounce || !sectors || !nat_nregions)
        return false;
    for (u32 i = 0; i < nat_nregions; i++)
        if (nat_regions[i].first + nat_regions[i].count > sectors)
            return false;
    nat_sectors = sectors;
    nat_enabled = true;
    nat_boot = flags & HV_NATDISK_BOOT;
    printf("natdisk: %lu MiB disk of 512-byte sectors, %u region(s)%s\n", (unsigned long)(sectors >> 11),
           nat_nregions, nat_boot ? ", the boot disk" : ", a second disk (host disk 0 stays the boot disk)");
    for (u32 i = 0; i < nat_nregions; i++) {
        struct nat_region *r = &nat_regions[i];
        if (r->ram)
            printf("natdisk:   LBA %#lx+%#lx: EL2 RAM %p\n", (unsigned long)r->first, (unsigned long)r->count,
                   r->ram);
        else
            printf("natdisk:   LBA %#lx+%#lx: SSD 4K LBA %#lx + %lu\n", (unsigned long)r->first,
                   (unsigned long)r->count, (unsigned long)(r->ssd_byte / SZ_4K),
                   (unsigned long)(r->ssd_byte % SZ_4K));
    }
    return true;
}

bool hv_natdisk_active(void)
{
    return nat_enabled;
}

bool hv_natdisk_is_boot(void)
{
    return nat_enabled && nat_boot;
}

u64 hv_natdisk_sectors(void)
{
    return nat_sectors;
}

/* Bytes [byte, byte + len) of the SSD (namespace 1), any alignment, through the 1 MiB bounce. */
static bool ssd_rw(u64 byte, u8 *buf, u64 len, bool write)
{
    while (len) {
        u64 lba = byte / SZ_4K, head = byte % SZ_4K;
        u32 blocks = (head + len + SZ_4K - 1) / SZ_4K;
        if (blocks > NVME_MAX_READ_BLOCKS)
            blocks = NVME_MAX_READ_BLOCKS;
        u64 n = (u64)blocks * SZ_4K - head;
        if (n > len)
            n = len;
        if (write) {
            /* a partial first or last block: read-modify-write */
            if ((head || (head + n) % SZ_4K) && !nvme_read_blocks(1, lba, nat_bounce, blocks))
                return false;
            memcpy(nat_bounce + head, buf, n);
            if (!nvme_write_blocks(1, lba, nat_bounce, blocks))
                return false;
        } else {
            if (!nvme_read_blocks(1, lba, nat_bounce, blocks))
                return false;
            memcpy(buf, nat_bounce + head, n);
        }
        byte += n;
        buf += n;
        len -= n;
    }
    return true;
}

/* Sectors [lba, lba + count) of the native disk to or from `buf` (EL2-addressable memory). Lock held. */
static bool natdisk_rw(u64 lba, u64 count, u8 *buf, bool write)
{
    if (!nat_enabled || lba + count > nat_sectors || lba + count < lba)
        return false;
    if (write) {
        nat_writes++;
        nat_write_bytes += count * NAT_SECTOR;
    } else {
        nat_reads++;
        nat_read_bytes += count * NAT_SECTOR;
    }
    while (count) {
        struct nat_region *r = NULL;
        u64 next = nat_sectors; /* the first region starting after lba bounds an unmapped run */
        for (u32 i = 0; i < nat_nregions; i++) {
            struct nat_region *c = &nat_regions[i];
            if (lba >= c->first && lba < c->first + c->count) {
                r = c;
                break;
            }
            if (c->first > lba && c->first < next)
                next = c->first;
        }
        u64 n;
        if (!r) {
            n = next - lba < count ? next - lba : count;
            if (!write)
                memset(buf, 0, n * NAT_SECTOR); /* in no region: reads zeros, writes are dropped */
        } else {
            n = r->first + r->count - lba < count ? r->first + r->count - lba : count;
            u64 off = (lba - r->first) * NAT_SECTOR;
            if (r->ram) {
                if (write)
                    memcpy(r->ram + off, buf, n * NAT_SECTOR);
                else
                    memcpy(buf, r->ram + off, n * NAT_SECTOR);
            } else if (!ssd_rw(r->ssd_byte + off, buf, n * NAT_SECTOR, write)) {
                if (nat_errors++ < 32)
                    printf("natdisk: SSD %s failed at LBA %#lx (+%lu)\n", write ? "write" : "read",
                           (unsigned long)lba, (unsigned long)n);
                return false;
            }
        }
        lba += n;
        count -= n;
        buf += n * NAT_SECTOR;
    }
    return true;
}

static bool natdisk_flush(void)
{
    nat_flushes++;
    for (u32 i = 0; i < nat_nregions; i++)
        if (!nat_regions[i].ram)
            return nvme_flush(1); /* only a disk with SSD regions has anything to flush */
    return true;
}

/* Sectors of the native disk for aura's own use (the standalone launch reads its firmware files). */
bool hv_natdisk_read(u64 lba, u64 count, void *buf)
{
    spin_lock(&vnvme_lock);
    bool ok = natdisk_rw(lba, count, buf, false);
    spin_unlock(&vnvme_lock);
    return ok;
}

/* The PV disk the UEFI loader uses (hv_xhci.c): 0 INFO, 1 READ, 2 WRITE (x1 lba, x2 blocks, x3 PA), 3 FLUSH. */
bool hv_natdisk_pv(u32 fn, u64 *r)
{
    static u32 nio;
    if (!nat_enabled || !nat_boot || fn > 3)
        return false;
    spin_lock(&vnvme_lock);
    switch (fn) {
        case 0:
            r[1] = nat_sectors * NAT_SECTOR;
            r[2] = NAT_SECTOR;
            r[0] = 0;
            break;
        case 1:
        case 2: {
            bool wr = fn == 2;
            u64 lba = r[1], blocks = r[2], pa = r[3];
            bool ok = blocks && blocks <= (4u << 20) / NAT_SECTOR && pa;
            if (ok && wr)
                dc_civac_range((void *)pa, blocks * NAT_SECTOR);
            if (ok)
                ok = natdisk_rw(lba, blocks, (u8 *)pa, wr);
            if (ok && !wr)
                dc_cvac_range((void *)pa, blocks * NAT_SECTOR);
            if (nio < 12 || !ok || (nio & 0x3ff) == 0)
                printf("uefi-loader: native disk %s lba %#lx blocks %lu -> %s\n", wr ? "write" : "read",
                       (unsigned long)lba, (unsigned long)blocks, ok ? "ok" : "FAILED");
            nio++;
            r[0] = ok ? 0 : 1;
            break;
        }
        case 3:
            r[0] = natdisk_flush() ? 0 : 1;
            break;
    }
    spin_unlock(&vnvme_lock);
    return true;
}

/* ---------------------------------------------------------------- PCI configuration space */

#define PCI_VENDOR 0x106b /* Apple */
#define PCI_DEVICE 0x7a05 /* synthetic: aura's NVMe front for the internal SSD */
#define BAR_SIZE   0x4000ULL

static u32 pci_command; /* memory space, bus master, INTx disable */
static u8 pci_intline = 0xff;
static bool bar_sizing_lo, bar_sizing_hi;

static u32 cfg_read(u32 reg)
{
    switch (reg) {
        case 0x00:
            return PCI_VENDOR | (PCI_DEVICE << 16);
        case 0x04:
            return pci_command; /* status 0: no capabilities list */
        case 0x08:
            return 0x01080201; /* class 01 subclass 08 prog-if 02 (NVM Express), revision 1 */
        case 0x0c:
            return 0; /* header type 0, single function */
        case 0x10: /* BAR0: 64-bit memory, not prefetchable */
            return bar_sizing_lo ? ((u32)~(BAR_SIZE - 1) | 0x4) : ((u32)HV_VNVME_BAR_BASE | 0x4);
        case 0x14:
            return bar_sizing_hi ? 0xffffffff : (u32)(HV_VNVME_BAR_BASE >> 32);
        case 0x2c:
            return PCI_VENDOR | (PCI_DEVICE << 16); /* subsystem */
        case 0x3c:
            return pci_intline | (0x01u << 8); /* INTA# */
        default:
            return 0;
    }
}

static void cfg_write(u32 off, u32 val, int width)
{
    u32 reg = off & ~3u;
    if (width < 2) { /* a byte or halfword: merge it into the dword */
        u32 shift = (off & 3) * 8, mask = (width == 0 ? 0xffu : 0xffffu) << shift;
        val = (cfg_read(reg) & ~mask) | ((val << shift) & mask);
    }
    switch (reg) {
        case 0x04:
            pci_command = val & 0x0406;
            break;
        case 0x10: /* sizing writes all-ones; any other value restores the fixed address */
            bar_sizing_lo = (val | 0xf) == 0xffffffff;
            break;
        case 0x14:
            bar_sizing_hi = val == 0xffffffff;
            break;
        case 0x3c:
            pci_intline = val & 0xff;
            break;
        default:
            break;
    }
}

static u32 cfg_logged, cfg_other;

static bool handle_ecam(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_VNVME_ECAM_BASE;
    u32 dev = (off >> 15) & 0x1f, fn = (off >> 12) & 7, reg = off & 0xfff;
    bool ours = nat_enabled && dev == 0 && fn == 0; /* no native disk: an empty bus */
    spin_lock(&vnvme_lock);
    if (!ours && cfg_other++ == 0)
        printf("vnvme-cfg: first access to bus 0 (dev %u fn %u reg %#x)\n", dev, fn, reg);
    if (write) {
        if (ours) {
            cfg_write(reg, (u32)*val, width > 2 ? 2 : width);
            if (width == 3)
                cfg_write(reg + 4, (u32)(*val >> 32), 2);
        }
    } else if (!ours) {
        *val = width == 3 ? ~0ULL : width == 2 ? 0xffffffffULL : width == 1 ? 0xffffULL : 0xffULL;
    } else {
        u32 v = cfg_read(reg & ~3u), shift = (reg & 3) * 8;
        if (width == 3)
            *val = v | ((u64)cfg_read((reg & ~3u) + 4) << 32);
        else if (width == 2)
            *val = v;
        else
            *val = (v >> shift) & (width == 1 ? 0xffffu : 0xffu);
    }
    if (ours && cfg_logged < 160) {
        cfg_logged++;
        printf("vnvme-cfg: %s %#05x w%u %#lx\n", write ? "W" : "R", reg, 1u << width, (unsigned long)*val);
    }
    spin_unlock(&vnvme_lock);
    return true;
}

/* ---------------------------------------------------------------- the NVMe controller */

#define NVME_QUEUES 9 /* the admin pair + 8 I/O pairs */
#define NVME_MQES   1023
#define NVME_MDTS   5 /* 2^5 * 4 KiB = 128 KiB per command */
#define MAX_XFER    (SZ_4K << NVME_MDTS)
#define NVME_AERL   3
#define NVME_CAP    (NVME_MQES | (1ULL << 16) /* CQR */ | (20ULL << 24) /* TO 10 s */ | (1ULL << 37) /* NVM */)

struct vq {
    bool valid;
    u64 base;
    u32 size; /* entries */
    u32 head, tail;
    u16 cqid;   /* SQ: its completion queue */
    bool phase; /* CQ: the phase tag being written */
    bool ien;   /* CQ: interrupts enabled */
};

static struct vq sq[NVME_QUEUES], cq[NVME_QUEUES];
static u32 cc, csts, aqa, intms;
static u64 asq, acq;
static u32 aer_held;
static u8 *ctrl_buf; /* 4 KiB: Identify data and log pages */
static u8 *xfer_buf; /* MAX_XFER: one command's data */
static u64 vnvme_cmds, vnvme_irqs;
static u64 intms_since; /* when the current mask was set, while completions wait */
/*
 * One interrupt in flight, like a level-triggered SPI that a real GIC delivers to one CPU at a time. Raising on
 * whichever CPU posted a completion let two CPUs run Windows' NVMe interrupt handler at once (session 100
 * event ring): one masked (INTMS), consumed and unmasked (INTMC), then the other masked, found nothing and
 * returned without unmasking -- completions stranded behind the mask until the 10 s I/O timeout reset the
 * controller. Cleared when the handler masks; a handler that never masks frees it after 20 ms.
 */
static bool irq_inflight;
static u64 inflight_since;

/* The last 64 interrupt-related events, dumped when a queue gets stuck: who masked, unmasked, consumed, raised. */
enum { EV_INTMS = 1, EV_INTMC, EV_CQHD, EV_RAISE, EV_POST, EV_SQTL, EV_FORCE };
static struct {
    u64 t;
    u8 type, cpu;
    u16 q;
    u32 v;
} ev_ring[64];
static u32 ev_pos;

static void ev(u8 type, u16 q, u32 v)
{
    ev_ring[ev_pos % 64] = (typeof(ev_ring[0])){mrs(CNTPCT_EL0), type, (u8)smp_id(), q, v};
    ev_pos++;
}
static u32 vnvme_logged;
static bool vnvme_mapped;

struct nvme_sqe {
    u8 opc, flags;
    u16 cid;
    u32 nsid;
    u64 rsvd;
    u64 mptr;
    u64 prp1, prp2;
    u32 cdw10, cdw11, cdw12, cdw13, cdw14, cdw15;
};
static_assert(sizeof(struct nvme_sqe) == 64, "NVMe submission entry");

struct nvme_cqe {
    u32 dw0, dw1;
    u16 sqhd, sqid;
    u16 cid, status; /* status bit 0: phase tag */
};
static_assert(sizeof(struct nvme_cqe) == 16, "NVMe completion entry");

/* status: SCT << 8 | SC */
#define SC_SUCCESS          0x000
#define SC_INVALID_OPCODE   0x001
#define SC_INVALID_FIELD    0x002
#define SC_DATA_XFER_ERROR  0x004
#define SC_INTERNAL         0x006
#define SC_INVALID_NS       0x00b
#define SC_LBA_RANGE        0x080
#define SC_CQ_INVALID       0x100
#define SC_INVALID_QID      0x101
#define SC_INVALID_QSIZE    0x102
#define SC_AER_LIMIT        0x105
#define SC_INVALID_LOG_PAGE 0x109
#define SC_HELD             0xffff /* not completed now (AER) */

static void guest_read(u64 pa, void *dst, u64 len)
{
    dc_civac_range((void *)pa, len);
    memcpy(dst, (void *)pa, len);
}

static void guest_write(u64 pa, const void *src, u64 len)
{
    memcpy((void *)pa, src, len);
    dc_cvac_range((void *)pa, len);
}

/*
 * Move `len` bytes between `buf` and the command's data pointer (CC.MPS = 4 KiB). PRP1 may start inside a
 * page; PRP2 is the second page, or beyond two pages a PRP list whose last entry chains to the next list
 * page when the list runs past the end of its page.
 */
static bool prp_xfer(const struct nvme_sqe *c, u8 *buf, u64 len, bool to_guest)
{
    if (!c->prp1)
        return false;
    u64 first = SZ_4K - (c->prp1 & (SZ_4K - 1));
    if (first > len)
        first = len;
    if (to_guest)
        guest_write(c->prp1, buf, first);
    else
        guest_read(c->prp1, buf, first);
    u64 done = first;
    if (done == len)
        return true;
    if (len - done <= SZ_4K) {
        if (!c->prp2 || (c->prp2 & (SZ_4K - 1)))
            return false;
        if (to_guest)
            guest_write(c->prp2, buf + done, len - done);
        else
            guest_read(c->prp2, buf + done, len - done);
        return true;
    }
    u64 list = c->prp2;
    if (!list || (list & 7))
        return false;
    while (done < len) {
        u64 left_in_page = (SZ_4K - (list & (SZ_4K - 1))) / 8;
        u64 pages_left = (len - done + SZ_4K - 1) / SZ_4K;
        u64 ent;
        guest_read(list, &ent, 8);
        if (left_in_page == 1 && pages_left > 1) { /* the page's last entry points at the next list page */
            if (!ent || (ent & 7))
                return false;
            list = ent;
            continue;
        }
        list += 8;
        if (!ent || (ent & (SZ_4K - 1)))
            return false;
        u64 n = len - done < SZ_4K ? len - done : SZ_4K;
        if (to_guest)
            guest_write(ent, buf + done, n);
        else
            guest_read(ent, buf + done, n);
        done += n;
    }
    return true;
}

static void put_str(u8 *dst, const char *s, u32 n)
{
    memset(dst, ' ', n);
    for (u32 i = 0; i < n && s[i]; i++)
        dst[i] = s[i];
}

static const u8 ns_nguid[16] = {0x61, 0x75, 0x72, 0x61, 0x2d, 0x4a, 0x37, 0x31,
                                0x35, 0x2d, 0x53, 0x53, 0x44, 0x2d, 0x30, 0x31}; /* "aura-J715-SSD-01" */
static const char subnqn[] = "nqn.2026-12.local.aura:j715-internal-ssd";

static u16 admin_identify(const struct nvme_sqe *c)
{
    u32 cns = c->cdw10 & 0xff;
    memset(ctrl_buf, 0, SZ_4K);
    switch (cns) {
        case 0x00: /* namespace */
            if (c->nsid != 1)
                return SC_INVALID_NS;
            *(u64 *)(ctrl_buf + 0) = nat_sectors;  /* NSZE */
            *(u64 *)(ctrl_buf + 8) = nat_sectors;  /* NCAP */
            *(u64 *)(ctrl_buf + 16) = nat_sectors; /* NUSE */
            ctrl_buf[25] = 0;                      /* NLBAF: one format */
            ctrl_buf[26] = 0;                      /* FLBAS: format 0 */
            memcpy(ctrl_buf + 104, ns_nguid, 16);  /* NGUID */
            *(u32 *)(ctrl_buf + 128) = 9u << 16;   /* LBAF0: 512-byte data, no metadata */
            break;
        case 0x01:                                              /* controller */
            *(u16 *)(ctrl_buf + 0) = PCI_VENDOR;                /* VID */
            *(u16 *)(ctrl_buf + 2) = PCI_VENDOR;                /* SSVID */
            put_str(ctrl_buf + 4, "AURA-J715-0001", 20);        /* SN */
            put_str(ctrl_buf + 24, "Apple SSD (aura NVMe)", 40); /* MN */
            put_str(ctrl_buf + 64, "1.0", 8);                   /* FR */
            ctrl_buf[77] = NVME_MDTS;                           /* MDTS */
            *(u16 *)(ctrl_buf + 78) = 1;                        /* CNTLID */
            *(u32 *)(ctrl_buf + 80) = 0x00010400;               /* VER 1.4 */
            ctrl_buf[111] = 1;                                  /* CNTRLTYPE: I/O controller */
            ctrl_buf[258] = 3;                                  /* ACL */
            ctrl_buf[259] = NVME_AERL;                          /* AERL */
            ctrl_buf[260] = 0x03;                               /* FRMW: 1 slot, slot 1 read-only */
            *(u16 *)(ctrl_buf + 266) = 343;                     /* WCTEMP, kelvin */
            *(u16 *)(ctrl_buf + 268) = 373;                     /* CCTEMP */
            ctrl_buf[512] = 0x66;                               /* SQES: 64 bytes */
            ctrl_buf[513] = 0x44;                               /* CQES: 16 bytes */
            *(u32 *)(ctrl_buf + 516) = 1;                       /* NN */
            ctrl_buf[525] = 0x01;                               /* VWC present: Windows sends FLUSH */
            memcpy(ctrl_buf + 768, subnqn, sizeof(subnqn) - 1); /* SUBNQN */
            *(u16 *)(ctrl_buf + 2048) = 500;                    /* PSD0 MP: 5.00 W */
            break;
        case 0x02: /* active namespace list */
            if (c->nsid < 1)
                *(u32 *)ctrl_buf = 1;
            break;
        case 0x03: /* namespace identification descriptors: the NGUID */
            if (c->nsid != 1)
                return SC_INVALID_NS;
            ctrl_buf[0] = 2;  /* NIDT: NGUID */
            ctrl_buf[1] = 16; /* NIDL */
            memcpy(ctrl_buf + 4, ns_nguid, 16);
            break;
        default:
            return SC_INVALID_FIELD;
    }
    return prp_xfer(c, ctrl_buf, SZ_4K, true) ? SC_SUCCESS : SC_DATA_XFER_ERROR;
}

static u16 admin_cmd(const struct nvme_sqe *c, u32 *dw0)
{
    u16 qid = c->cdw10 & 0xffff;
    u32 qsize = ((c->cdw10 >> 16) & 0xffff) + 1;
    switch (c->opc) {
        case 0x06: /* IDENTIFY */
            return admin_identify(c);
        case 0x09:   /* SET FEATURES */
        case 0x0a: { /* GET FEATURES */
            u32 fid = c->cdw10 & 0xff;
            if (fid == 0x07) /* number of queues (0-based): what there is, whatever was asked */
                *dw0 = ((NVME_QUEUES - 2) << 16) | (NVME_QUEUES - 2);
            else if (fid == 0x06) /* volatile write cache: enabled */
                *dw0 = 1;
            else if (fid == 0x0c) /* autonomous power state transitions: not supported */
                return SC_INVALID_FIELD;
            else
                *dw0 = 0;
            return SC_SUCCESS;
        }
        case 0x05: /* CREATE I/O COMPLETION QUEUE */
            if (!qid || qid >= NVME_QUEUES || cq[qid].valid)
                return SC_INVALID_QID;
            if (qsize < 2 || qsize > NVME_MQES + 1 || !(c->cdw11 & 1) || !c->prp1)
                return SC_INVALID_QSIZE;
            cq[qid] = (struct vq){true, c->prp1, qsize, 0, 0, 0, true, (c->cdw11 >> 1) & 1};
            return SC_SUCCESS;
        case 0x01: { /* CREATE I/O SUBMISSION QUEUE */
            u16 cqid = c->cdw11 >> 16;
            if (!qid || qid >= NVME_QUEUES || sq[qid].valid)
                return SC_INVALID_QID;
            if (!cqid || cqid >= NVME_QUEUES || !cq[cqid].valid)
                return SC_CQ_INVALID;
            if (qsize < 2 || qsize > NVME_MQES + 1 || !(c->cdw11 & 1) || !c->prp1)
                return SC_INVALID_QSIZE;
            sq[qid] = (struct vq){true, c->prp1, qsize, 0, 0, cqid, false, false};
            return SC_SUCCESS;
        }
        case 0x00: /* DELETE I/O SUBMISSION QUEUE */
            if (!qid || qid >= NVME_QUEUES || !sq[qid].valid)
                return SC_INVALID_QID;
            sq[qid].valid = false;
            return SC_SUCCESS;
        case 0x04: /* DELETE I/O COMPLETION QUEUE */
            if (!qid || qid >= NVME_QUEUES || !cq[qid].valid)
                return SC_INVALID_QID;
            cq[qid].valid = false;
            return SC_SUCCESS;
        case 0x02: { /* GET LOG PAGE */
            u32 lid = c->cdw10 & 0xff;
            u64 numd = ((c->cdw10 >> 16) & 0xffff) | ((u64)(c->cdw11 & 0xffff) << 16);
            u64 len = (numd + 1) * 4;
            if (len > SZ_4K)
                len = SZ_4K;
            memset(ctrl_buf, 0, SZ_4K);
            if (lid == 0x02) {                /* SMART / health information */
                *(u16 *)(ctrl_buf + 1) = 308; /* composite temperature, kelvin */
                ctrl_buf[3] = 100;            /* available spare */
                ctrl_buf[4] = 10;             /* available spare threshold */
            } else if (lid == 0x03) {         /* firmware slot information */
                ctrl_buf[0] = 1;              /* active: slot 1 */
                put_str(ctrl_buf + 8, "1.0", 8);
            } else if (lid != 0x01) { /* 0x01 error information: empty */
                return SC_INVALID_LOG_PAGE;
            }
            return prp_xfer(c, ctrl_buf, len, true) ? SC_SUCCESS : SC_DATA_XFER_ERROR;
        }
        case 0x0c: /* ASYNCHRONOUS EVENT REQUEST: there are no events; held until reset */
            if (aer_held > NVME_AERL)
                return SC_AER_LIMIT;
            aer_held++;
            return SC_HELD;
        case 0x08: /* ABORT: never aborts (commands complete synchronously) */
            *dw0 = 1;
            return SC_SUCCESS;
        default:
            return SC_INVALID_OPCODE;
    }
}

static u16 io_cmd(const struct nvme_sqe *c)
{
    if (c->nsid != 1)
        return SC_INVALID_NS;
    switch (c->opc) {
        case 0x00: /* FLUSH */
            return natdisk_flush() ? SC_SUCCESS : SC_INTERNAL;
        case 0x01:   /* WRITE */
        case 0x02: { /* READ */
            u64 slba = c->cdw10 | ((u64)c->cdw11 << 32);
            u32 nlb = (c->cdw12 & 0xffff) + 1;
            u64 len = (u64)nlb * NAT_SECTOR;
            if (len > MAX_XFER)
                return SC_INVALID_FIELD;
            if (slba + nlb > nat_sectors || slba + nlb < slba)
                return SC_LBA_RANGE;
            if (c->opc == 0x02) {
                if (!natdisk_rw(slba, nlb, xfer_buf, false))
                    return SC_INTERNAL;
                return prp_xfer(c, xfer_buf, len, true) ? SC_SUCCESS : SC_DATA_XFER_ERROR;
            }
            if (!prp_xfer(c, xfer_buf, len, false))
                return SC_DATA_XFER_ERROR;
            if (!natdisk_rw(slba, nlb, xfer_buf, true))
                return SC_INTERNAL;
            if (c->cdw12 & BIT(30)) { /* FUA: on the media before completion */
                nat_fua++;
                if (!natdisk_flush())
                    return SC_INTERNAL;
            }
            return SC_SUCCESS;
        }
        default:
            return SC_INVALID_OPCODE;
    }
}

static bool irq_allowed(void)
{
    if ((intms & 1) || (pci_command & BIT(10)) || irq_inflight)
        return false;
#ifdef ENABLE_VGIC_MODULE
    /* Never before Windows has enabled the line: a pending SPI with no handler connected is bugcheck 0x12
     * (session 96). The tick raises it again once the line is enabled and completions are still waiting. */
    if (!hv_vgic3_spi_enabled(HV_VNVME_GSIV))
        return false;
#endif
    return true;
}

static void raise_irq(void)
{
#ifdef ENABLE_VGIC_MODULE
    static bool route_logged;
    if (!route_logged) {
        u64 r = 0;
        int cpu = hv_vgic3_spi_route_cpu(HV_VNVME_GSIV, &r);
        route_logged = true;
        printf("vnvme: Windows routes INTA# (GSIV %u) to %s %d (IROUTER %#lx)\n", HV_VNVME_GSIV,
               cpu >= 0 ? "CPU" : "any CPU, 1-of-N:", cpu, (unsigned long)r);
    }
#endif
    ev(EV_RAISE, 0, intms);
    irq_inflight = true;
    inflight_since = mrs(CNTPCT_EL0);
    vnvme_irqs++;
    hv_windows_raise_device_irq_any(HV_VNVME_GSIV);
}

static u32 enables, admin_relog; /* controller enables so far; admin commands still to log after a re-enable */

static bool post_cqe(u16 cqid, u16 sqid, u16 cid, u16 status, u32 dw0)
{
    struct vq *q = &cq[cqid];
    if (!q->valid)
        return false;
    if ((q->tail + 1) % q->size == q->head && vnvme_logged++ < 64)
        printf("vnvme: CQ %u full (head %u tail %u)\n", cqid, q->head, q->tail);
    struct nvme_cqe e = {dw0, 0, (u16)sq[sqid].head, sqid, cid, (u16)((status << 1) | (q->phase ? 1 : 0))};
    guest_write(q->base + (u64)q->tail * sizeof(e), &e, sizeof(e));
    ev(EV_POST, cqid, q->tail);
    if (++q->tail >= q->size) {
        q->tail = 0;
        q->phase = !q->phase;
    }
    return true;
}

static void run_sq(u16 sqid)
{
    struct vq *q = &sq[sqid];
    bool posted = false;
    while (q->valid && q->head != q->tail) {
        struct nvme_sqe c;
        guest_read(q->base + (u64)q->head * sizeof(c), &c, sizeof(c));
        if (++q->head >= q->size)
            q->head = 0;
        u32 dw0 = 0;
        u16 st = sqid ? io_cmd(&c) : admin_cmd(&c, &dw0);
        vnvme_cmds++;
        if (!sqid && (vnvme_logged < 64 || admin_relog)) {
            /* also after a re-enable (Windows' crash-dump writer: session 106l, 2026-12-06, its first admin
             * command's completion was never consumed) */
            if (admin_relog)
                admin_relog--;
            else
                vnvme_logged++;
            printf("vnvme: admin opc %#x cid %#x cdw10 %#x cdw11 %#x prp1 %#lx -> %#x\n", c.opc, c.cid, c.cdw10,
                   c.cdw11, (unsigned long)c.prp1, st);
        } else if (st != SC_SUCCESS && st != SC_HELD && vnvme_logged++ < 64) {
            printf("vnvme: q%u opc %#x cid %u lba %#lx -> status %#x\n", sqid, c.opc, c.cid,
                   (unsigned long)(c.cdw10 | ((u64)c.cdw11 << 32)), st);
        }
        if (st == SC_HELD)
            continue;
        posted |= post_cqe(q->cqid, sqid, c.cid, st, dw0);
    }
    if (posted && cq[q->cqid].ien && irq_allowed())
        raise_irq();
}

static void ctrl_reset(void)
{
    memset(sq, 0, sizeof(sq));
    memset(cq, 0, sizeof(cq));
    csts = 0;
    intms = 0;
    aer_held = 0;
    irq_inflight = false;
}

/* The qword-aligned register containing `off` (all NVMe registers are dwords or aligned qwords). */
static u64 reg_read(u32 off)
{
    switch (off) {
        case 0x00:
            return NVME_CAP;
        case 0x08:
            return 0x00010400 | ((u64)intms << 32); /* VS, INTMS */
        case 0x10:
            return intms | ((u64)cc << 32); /* INTMC, CC */
        case 0x18:
            return (u64)csts << 32; /* reserved, CSTS */
        case 0x20:
            return (u64)aqa << 32; /* NSSR, AQA */
        case 0x28:
            return asq;
        case 0x30:
            return acq;
        default:
            return 0;
    }
}

static void reg_write32(u32 off, u32 v)
{
    switch (off) {
        case 0x0c: /* INTMS */
            ev(EV_INTMS, 0, v);
            if (!(intms & 1) && (v & 1))
                intms_since = mrs(CNTPCT_EL0);
            intms |= v;
            if (v & 1)
                irq_inflight = false; /* the handler has taken it */
            break;
        case 0x10: /* INTMC: unmasking re-signals completions the guest has not consumed yet */
            ev(EV_INTMC, 0, v);
            intms &= ~v;
            for (u32 q = 0; q < NVME_QUEUES; q++)
                if (cq[q].valid && cq[q].ien && cq[q].head != cq[q].tail && irq_allowed()) {
                    raise_irq();
                    break;
                }
            break;
        case 0x14: { /* CC */
            u32 old = cc;
            cc = v;
            if ((cc & 1) && !(old & 1)) { /* enable: the admin queues from AQA / ASQ / ACQ */
                ctrl_reset();
                if (enables++)
                    admin_relog = 32;
                sq[0] = (struct vq){true, asq, (aqa & 0xfff) + 1, 0, 0, 0, false, false};
                cq[0] = (struct vq){true, acq, ((aqa >> 16) & 0xfff) + 1, 0, 0, 0, true, true};
                csts = 1; /* RDY */
                printf("vnvme: controller enabled: admin SQ %u, CQ %u entries; %lu MiB namespace\n", sq[0].size,
                       cq[0].size, (unsigned long)(nat_sectors >> 11));
            } else if (!(cc & 1) && (old & 1)) {
                ctrl_reset();
                printf("vnvme: controller disabled (%lu commands so far)\n", (unsigned long)vnvme_cmds);
            }
            if ((cc >> 14) & 3) { /* shutdown notification: flush, then report it complete */
                natdisk_flush();
                csts = (csts & ~0xcu) | 0x8;
                printf("vnvme: shutdown notification; SSD flushed\n");
            }
            break;
        }
        case 0x24:
            aqa = v;
            break;
        case 0x28:
            asq = (asq & ~0xffffffffULL) | v;
            break;
        case 0x2c:
            asq = (asq & 0xffffffffULL) | ((u64)v << 32);
            break;
        case 0x30:
            acq = (acq & ~0xffffffffULL) | v;
            break;
        case 0x34:
            acq = (acq & 0xffffffffULL) | ((u64)v << 32);
            break;
        default:
            break;
    }
}

static void doorbell(u32 off, u32 v)
{
    u32 d = (off - 0x1000) / 4, qid = d / 2;
    if (qid >= NVME_QUEUES)
        return;
    if (d & 1) { /* CQ head */
        ev(EV_CQHD, qid, v);
        if (cq[qid].valid && v < cq[qid].size)
            cq[qid].head = v;
    } else if (sq[qid].valid && v < sq[qid].size && (csts & 1)) { /* SQ tail */
        ev(EV_SQTL, qid, v);
        sq[qid].tail = v;
        run_sq(qid);
    }
}

static bool handle_bar(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u32 off = addr - HV_VNVME_BAR_BASE;
    static u32 bar_logged;
    spin_lock(&vnvme_lock);
    if (bar_logged < 80 && (off < 0x1000 || bar_logged < 40)) {
        bar_logged++;
        printf("vnvme-bar: %s %#05x w%u%s%#lx\n", write ? "W" : "R", off, 1u << width, write ? " <- " : " ",
               write ? (unsigned long)*val : 0UL);
    }
    if (off >= 0x1000) {
        if (write)
            doorbell(off & ~3u, (u32)*val);
        else
            *val = 0;
    } else if (write) {
        if (width == 3) {
            reg_write32(off, (u32)*val);
            reg_write32(off + 4, (u32)(*val >> 32));
        } else {
            reg_write32(off & ~3u, (u32)*val);
        }
    } else {
        u64 q = reg_read(off & ~7u);
        if (width == 3)
            *val = q;
        else
            *val = (q >> ((off & 7) * 8)) & (width == 2 ? 0xffffffffULL : width == 1 ? 0xffffULL : 0xffULL);
    }
    spin_unlock(&vnvme_lock);
    return true;
}

/*
 * The ECAM is always mapped (T8132 Windows): a firmware built with the host bridge (mu-build --with vnvme)
 * then also boots without a native disk, and Windows finds an empty bus instead of an unmapped address.
 */
void hv_map_vnvme(void)
{
    if (vnvme_mapped)
        return;
    if (hv_map_hook(HV_VNVME_ECAM_BASE, handle_ecam, HV_VNVME_ECAM_SIZE) < 0) {
        printf("vnvme: cannot map the ECAM\n");
        return;
    }
    if (!nat_enabled) {
        printf("vnvme: no native disk; the PCI bus at %#lx is empty\n", (unsigned long)HV_VNVME_ECAM_BASE);
        return;
    }
    ctrl_buf = memalign(SZ_16K, SZ_4K);
    xfer_buf = memalign(SZ_16K, MAX_XFER);
    if (!ctrl_buf || !xfer_buf) {
        nat_enabled = false;
        printf("vnvme: out of memory; no NVMe controller\n");
        return;
    }
    if (hv_map_hook(HV_VNVME_BAR_BASE, handle_bar, BAR_SIZE) < 0) {
        nat_enabled = false;
        printf("vnvme: cannot map BAR0\n");
        return;
    }
    vnvme_mapped = true;
    printf("vnvme: PCI 00:00.0 NVMe: ECAM %#lx, BAR0 %#lx, INTA# GSIV %u, %lu MiB namespace\n",
           (unsigned long)HV_VNVME_ECAM_BASE, (unsigned long)HV_VNVME_BAR_BASE, HV_VNVME_GSIV,
           (unsigned long)(nat_sectors >> 11));
}

/*
 * From hv_tick (boot CPU), every 2 ms. An INTx line stays asserted while completions are unconsumed; the raise
 * above is an edge, so a completion whose interrupt was lost (posted before Windows enabled the line, say) would
 * wait forever. Re-raise when a CQ has held unconsumed entries, unchanged, for a whole check. (Every 100 ms until
 * 2026-12-07: each lost interrupt then cost a disk request 100-200 ms, and Windows showed the SSD ~98% busy.)
 * Every 10 s: totals.
 */
void hv_vnvme_tick(void)
{
    static u64 last, last_report, last_total;
    static u32 seen_head[NVME_QUEUES], seen_tail[NVME_QUEUES];
    if (!vnvme_mapped || smp_id() != boot_cpu_idx)
        return;
    u64 f = mrs(CNTFRQ_EL0), now = mrs(CNTPCT_EL0);
    if (!f || now - last < f / 500)
        return;
    last = now;
    spin_lock(&vnvme_lock);
    bool stuck = false;
    for (u32 q = 0; q < NVME_QUEUES; q++) {
        struct vq *c = &cq[q];
        if (c->valid && c->ien && c->head != c->tail && c->head == seen_head[q] && c->tail == seen_tail[q])
            stuck = true;
        seen_head[q] = c->head;
        seen_tail[q] = c->tail;
    }
#ifdef ENABLE_VGIC_MODULE
    if (stuck && !hv_vgic3_spi_enabled(HV_VNVME_GSIV))
        stuck = false;
#endif
    if (irq_inflight && now - inflight_since > f / 50) { /* 20 ms and no handler masked: let it be raised again */
        irq_inflight = false;
        for (u32 q = 0; q < NVME_QUEUES; q++) /* ... but only for completions that are really waiting */
            if (cq[q].valid && cq[q].ien && cq[q].head != cq[q].tail)
                stuck = true;
    }
    /* Safety valve: completions waiting behind a mask for > 50 ms get their interrupt anyway (see the ring). */
    bool waiting = false;
    for (u32 q = 0; q < NVME_QUEUES; q++)
        if (cq[q].valid && cq[q].ien && cq[q].head != cq[q].tail)
            waiting = true;
    if (waiting && (intms & 1) && now - intms_since > f / 20 && !(pci_command & BIT(10))
#ifdef ENABLE_VGIC_MODULE
        && hv_vgic3_spi_enabled(HV_VNVME_GSIV)
#endif
    ) {
        static u32 forced;
        ev(EV_FORCE, 0, intms);
        if (forced++ < 8)
            printf("vnvme: completions masked for > 50 ms: interrupt delivered anyway (%u)\n", forced);
        intms_since = now;
        vnvme_irqs++;
        hv_windows_raise_device_irq_any(HV_VNVME_GSIV);
    }
    static bool was_allowed;
    bool allowed = irq_allowed();
    if (allowed && !was_allowed) /* the line was just enabled: deliver whatever waits */
        for (u32 q = 0; q < NVME_QUEUES; q++)
            if (cq[q].valid && cq[q].ien && cq[q].head != cq[q].tail)
                stuck = true;
    was_allowed = allowed;
    if (stuck && allowed) {
        static u32 rearms;
        if (rearms++ < 16)
            printf("vnvme: unconsumed completions for a whole tick: interrupt raised again\n");
        raise_irq();
    }
    /* Diagnostics: a CQ whose entries nobody has consumed for a second -- dump it as memory holds it. */
    static u32 dumps;
    for (u32 q = 0; q < NVME_QUEUES && dumps < 8; q++) {
        static u64 since[NVME_QUEUES], next_dump[NVME_QUEUES];
        static u32 since_head[NVME_QUEUES];
        struct vq *c = &cq[q];
        if (!c->valid || c->head == c->tail) {
            since[q] = 0;
            continue;
        }
        if (!since[q] || c->head != since_head[q]) { /* waiting, and the guest has not consumed any since */
            since[q] = now;
            since_head[q] = c->head;
        }
        if (now - since[q] < f || now < next_dump[q])
            continue;
        next_dump[q] = now + 30 * f; /* at most every 30 s per queue */
        dumps++;
        u32 e[4];
        u64 pa = c->base + (u64)c->head * 16;
        dc_civac_range((void *)pa, 16);
        memcpy(e, (void *)pa, 16);
        static const char *const evn[] = {"?", "INTMS", "INTMC", "CQHD", "RAISE", "POST", "SQTL", "FORCE"};
        for (u32 i = 0; i < 64; i++) {
            u32 k = (ev_pos + i) % 64;
            if (!ev_ring[k].type)
                continue;
            printf("vnvme-ev: -%lu us cpu%u %s q%u %#x\n", (unsigned long)((now - ev_ring[k].t) / (f / 1000000)),
                   ev_ring[k].cpu, evn[ev_ring[k].type < 8 ? ev_ring[k].type : 0], ev_ring[k].q, ev_ring[k].v);
        }
        printf("vnvme: CQ %u stuck: head %u tail %u phase %u ien %u intms %#x cmd %#x; entry@%#lx = %08x %08x %08x %08x"
#ifdef ENABLE_VGIC_MODULE
               "; GSIV %u %s"
#endif
               "\n",
               q, c->head, c->tail, c->phase, c->ien, intms, pci_command, (unsigned long)pa, e[0], e[1], e[2], e[3]
#ifdef ENABLE_VGIC_MODULE
               , HV_VNVME_GSIV, hv_vgic3_spi_enabled(HV_VNVME_GSIV) ? "enabled" : "NOT enabled"
#endif
        );
    }
    if (now - last_report >= 10 * f && nat_reads + nat_writes != last_total) {
        last_report = now;
        last_total = nat_reads + nat_writes;
        printf("natdisk: %lu reads (%lu MiB), %lu writes (%lu MiB), %lu flushes (%lu FUA), %lu commands, "
               "%lu irqs, %lu errors\n",
               (unsigned long)nat_reads, (unsigned long)(nat_read_bytes >> 20), (unsigned long)nat_writes,
               (unsigned long)(nat_write_bytes >> 20), (unsigned long)nat_flushes, (unsigned long)nat_fua,
               (unsigned long)vnvme_cmds, (unsigned long)vnvme_irqs, (unsigned long)nat_errors);
    }
    spin_unlock(&vnvme_lock);
}
