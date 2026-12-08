/* SPDX-License-Identifier: MIT */
/* Based on public aurora-silicon/m1n1 src/mtp_handoff.c at
 * 69534d4899e20108d2c7a085565a7097509fa17f. J813-only, explicit and one-shot.
 * Windows owns DockChannel; Aura retains only the RTKit mailbox and DART.
 */
#include "mtp_handoff.h"
#include "hv_hostsvc.h"
#include "hv_gpu.h"
#include "hv_xhci.h"
#include "hv_cppc.h"
#include "hv_vnvme.h"
#include "hv_battery.h"
#include "hv_wlan.h"
#include "adt.h"
#include "asc.h"
#include "dapf.h"
#include "dart.h"
#include "exception.h"
#include "heapblock.h"
#include "hv.h"
#include "smc.h"
#include "iova.h"
#include "memory.h"
#include "pmgr.h"
#include "rtkit.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_PATH         "/arm-io/mtp"
#define DART_PATH        "/arm-io/dart-mtp"
#define DOCK_PATH        "/arm-io/dockchannel-mtp"
#define MTP_STAGE_DVA    0x1800000ULL
#define MTP_STAGE_SIZE   0x100000ULL
#define MTP_RESERVE_SIZE 0x200000ULL
#define MTP_SRAM_SIZE    0x100000ULL
#define MTP_TIMEOUT      (3 * USEC_PER_SEC)
#define DART_PROTECT     0x200
#define DART_ENABLE      0xc00
#define DART_DISABLE     0xc20
#define DART_TCR         0x1000
#define DART_TTBR        0x1400
#define DART_TLBI        0x80

/* J715 all-aura keyboard: an emulated xHCI in a guest-physical MMIO hole
 * (above arm-io, below DRAM at 0x10000000000) and a free low GSIV. */
#define XHCI_BASE        0xF28000000ULL
#define XHCI_GSIV        991

static struct {
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtkit;
    u64 dart_base;
    bool attempted, owned, ready, failed, stopped;
    u32 busy;
    u64 next_poll;
} mtp;

/*
 * Per-SoC MTP/DockChannel apertures, each read back from that machine's live
 * ADT (scratchpad/adt_mtp*.py).  J813 (Mac17,3) and J715 (Mac16,13) share the
 * RTKit SRAM carveout (0x394c00000, from /arm-io/mtp segment-ranges) and the
 * dart-mtp aperture.  The real MMIO windows are the ranges-translated 0x394
 * addresses adt_get_reg returns (identical to J813; the raw ADT reg cells read
 * 0x194 but /arm-io ranges maps them up).  Only the guest-RAM staging base
 * differs per SoC.  Selection is runtime-gated on chip_id + board_id.
 */
struct mtp_soc {
    u32 chip;
    u32 board;
    u64 mtp_sram;  /* RTKit SRAM phys window = segment-ranges[0].physical */
    u64 mtp_data;  /* dockchannel-mtp reg[3]; RX_COUNT lives at +0x2c */
    u64 mtp_reg0;  /* /arm-io/mtp reg[0] (ascwrap) */
    u64 dock_reg1; /* dockchannel-mtp reg[1] */
    u64 dock_reg2; /* dockchannel-mtp reg[2] */
    u64 dart_reg0; /* dart-mtp reg[0] */
    u64 dart_reg1; /* dart-mtp reg[1] */
    u64 mtp_stage; /* RTKit DMA staging + guest handoff base, in guest RAM */
};

static const struct mtp_soc mtp_socs[] = {
    {T8142, 0x24, 0x394c00000ULL, 0x394b34000ULL, 0x394600000ULL,
     0x394b14000ULL, 0x394b30000ULL, 0x394800000ULL, 0x394810000ULL, 0x10020000000ULL},
    {T8132, 0x2e, 0x394c00000ULL, 0x394b34000ULL, 0x394600000ULL,
     0x394b14000ULL, 0x394b30000ULL, 0x394800000ULL, 0x394810000ULL, 0x10060000000ULL},
    /* J713 (Mac16,12) and J604 (Mac16,1): the same apertures in Apple's 15.6.1 device trees; untested. */
    {T8132, 0x2c, 0x394c00000ULL, 0x394b34000ULL, 0x394600000ULL,
     0x394b14000ULL, 0x394b30000ULL, 0x394800000ULL, 0x394810000ULL, 0x10060000000ULL},
    {T8132, 0x22, 0x394c00000ULL, 0x394b34000ULL, 0x394600000ULL,
     0x394b14000ULL, 0x394b30000ULL, 0x394800000ULL, 0x394810000ULL, 0x10060000000ULL},
};
static const struct mtp_soc *mtp_profile;

static const struct mtp_soc *mtp_soc_select(void)
{
    for (u32 i = 0; i < ARRAY_SIZE(mtp_socs); i++)
        if (mtp_socs[i].chip == chip_id && mtp_socs[i].board == board_id)
            return &mtp_socs[i];
    return NULL;
}

static bool prop32(int node, const char *name, u32 *value)
{
    u32 size;
    const void *p = adt_getprop(adt, node, name, &size);
    if (!p || size != sizeof(*value))
        return false;
    memcpy(value, p, sizeof(*value));
    return true;
}

static bool reg(const char *path, int index, u64 *base, u64 *size)
{
    int nodes[8];
    return adt_path_offset_trace(adt, path, nodes) >= 0 &&
           adt_get_reg(adt, nodes, "reg", index, base, size) == 0 && *size &&
           *base <= UINT64_MAX - *size;
}

static bool overlaps(u64 base, u64 size, u64 other, u64 length)
{
    return size && length && base < other + length && other < base + size;
}

static bool memory_valid(void)
{
    u64 end = mtp_profile->mtp_stage + MTP_RESERVE_SIZE;
    if (cur_boot_args.mem_size < MTP_RESERVE_SIZE ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        mtp_profile->mtp_stage < cur_boot_args.phys_base ||
        end > cur_boot_args.phys_base + cur_boot_args.mem_size ||
        heapblock_high_water() > mtp_profile->mtp_stage)
        return false;
    u64 adt_pa =
        (uintptr_t)cur_boot_args.devtree - cur_boot_args.virt_base + cur_boot_args.phys_base;
    if (adt_pa > UINT64_MAX - cur_boot_args.devtree_size ||
        overlaps(mtp_profile->mtp_stage, MTP_RESERVE_SIZE, adt_pa, cur_boot_args.devtree_size))
        return false;
    int mm = adt_path_offset(adt, "/chosen/memory-map");
    if (mm < 0)
        return false;
    const char *names[] = {"SEPFW", "TrustCache", "preoslog"};
    for (unsigned i = 0; i < ARRAY_SIZE(names); i++) {
        u32 length;
        const void *p = adt_getprop(adt, mm, names[i], &length);
        if (!p)
            continue;
        u64 range[2];
        if (length != sizeof(range))
            return false;
        memcpy(range, p, sizeof(range));
        if (range[0] > UINT64_MAX - range[1] ||
            overlaps(mtp_profile->mtp_stage, MTP_RESERVE_SIZE, range[0], range[1]))
            return false;
    }
    return true;
}

static bool resources_valid(void)
{
    u32 length, value, phandle;
    mtp_profile = mtp_soc_select();
    int chosen = adt_path_offset(adt, "/chosen");
    int node = adt_path_offset(adt, MTP_PATH);
    int dart = adt_path_offset(adt, DART_PATH);
    int mapper = adt_path_offset(adt, DART_PATH "/mapper-mtp");
    int transport = adt_path_offset(adt, DOCK_PATH "/mtp-transport");
    if (!mtp_profile || chosen < 0 || node < 0 || dart < 0 || mapper < 0 ||
        transport < 0 || !prop32(chosen, "chip-id", &value) || value != mtp_profile->chip ||
        !prop32(chosen, "board-id", &value) || value != mtp_profile->board ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, node, "iop,ascwrap-v6") ||
        !adt_is_compatible(adt, mapper, "iommu-mapper") || !prop32(mapper, "reg", &value) ||
        value != 0 || !prop32(mapper, "AAPL,phandle", &phandle) ||
        !prop32(node, "iommu-parent", &value) || value != phandle ||
        !prop32(transport, "iommu-parent", &value) || value != phandle)
        return false;
    u64 base, size;
    if (!reg(DOCK_PATH, 1, &base, &size) || base != mtp_profile->dock_reg1 || size < 0x1000 ||
        !reg(DOCK_PATH, 2, &base, &size) || base != mtp_profile->dock_reg2 || size < 0x1000 ||
        !reg(DOCK_PATH, 3, &base, &size) || base != mtp_profile->mtp_data || size != 0x1000 ||
        !reg(DART_PATH, 0, &mtp.dart_base, &size) || mtp.dart_base != mtp_profile->dart_reg0 ||
        size != 0xc000 || !reg(DART_PATH, 1, &base, &size) || base != mtp_profile->dart_reg1 ||
        size != 0x4000 || !reg(MTP_PATH, 0, &base, &size) || base != mtp_profile->mtp_reg0 ||
        size != 0x88000)
        return false;
    /* The public pin documents two live firmware segments in this SRAM.
     * Reject a changed/malformed carveout instead of only printing a warning. */
    const u8 *segments = adt_getprop(adt, node, "segment-ranges", &length);
    if (!segments) {
        node = adt_first_child_offset(adt, node);
        if (node >= 0)
            segments = adt_getprop(adt, node, "segment-ranges", &length);
    }
    if (!segments || !length || length % 32 || length > 16 * 32)
        return false;
    u64 last_iova = 0;
    bool found_sram = false;
    for (u32 offset = 0; offset < length; offset += 32) {
        u64 physical, iova, remap;
        u32 bytes;
        memcpy(&physical, segments + offset, 8);
        memcpy(&iova, segments + offset + 8, 8);
        memcpy(&remap, segments + offset + 16, 8);
        memcpy(&bytes, segments + offset + 24, 4);
        if (!bytes || remap != physical || iova < last_iova || iova > UINT64_MAX - bytes ||
            physical > UINT64_MAX - bytes || (!offset && physical != mtp_profile->mtp_sram))
            return false;
        if (physical >= mtp_profile->mtp_sram &&
            physical - mtp_profile->mtp_sram < MTP_SRAM_SIZE) {
            if (bytes > MTP_SRAM_SIZE - (physical - mtp_profile->mtp_sram))
                return false;
            found_sram = true;
        } else {
            /* The captured J813 tree also has a small IOP metadata segment
             * backed by iBoot-owned DRAM. It is not part of the SRAM window. */
            if (physical < cur_boot_args.phys_base ||
                physical + bytes > cur_boot_args.top_of_kernel_data ||
                overlaps(mtp_profile->mtp_stage, MTP_RESERVE_SIZE, physical, bytes))
                return false;
        }
        last_iova = iova + bytes;
    }
    return found_sram && memory_valid();
}

static bool power(const char *path)
{
    int node = adt_path_offset(adt, path);
    u32 length;
    const void *gates = adt_getprop(adt, node, "clock-gates", &length);
    return !gates || !length ||
           (!(length % 4) && pmgr_adt_power_enable(path) >= 0 && pmgr_adt_is_powered(path) == 1);
}

bool hv_windows_mtp_map_guest(void)
{
    if (!hv_windows_mtp_enabled())
        return true;
    if (!__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) ||
        hv_map_hw(MTP_STAGE_DVA, mtp_profile->mtp_stage, MTP_STAGE_SIZE) < 0)
        return false;
    printf("mtp-handoff: stage2 IPA %#lx -> %#lx/+%#lx\n", (unsigned long)MTP_STAGE_DVA,
           (unsigned long)mtp_profile->mtp_stage, (unsigned long)MTP_STAGE_SIZE);
    return true;
}

bool hv_windows_mtp_stop(void)
{
    if (!mtp.owned)
        return true;
    if (mtp.stopped)
        return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    /* All guest CPUs must be drained before this call. Never free backing
     * allocations in this single-session resident, even on a clean stop. */
    if (__atomic_load_n(&mtp.busy, __ATOMIC_ACQUIRE))
        return false;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    asc_cpu_stop(mtp.asc);
    write32(mtp.dart_base + DART_TCR, 0);
    write32(mtp.dart_base + DART_DISABLE, 1);
    write32(mtp.dart_base + DART_TLBI, 1 << 8);
    bool failed = poll32(mtp.dart_base + DART_TLBI, BIT(31), 0, 100) || asc_cpu_running(mtp.asc) ||
                  read32(mtp.dart_base + DART_TCR) != 0;
    sysop("dsb sy");
    exc_guard = saved;
    if (failed || exc_count != before)
        __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    mtp.stopped = !failed && exc_count == before;
    return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
}

/*
 * DEV capture: dump raw DockChannel RX bytes for ~40 s so we can see the MTP's
 * dchid wire traffic (EVENT_INIT descriptors, and input reports once a key is
 * pressed). Reading RX8 pops the FIFO. Offsets relative to the channel data
 * block (mtp_data): RX_COUNT +0x2c, RX8 +0x1c (byte in bits [15:8]).
 */
/* Minimal dchid TX: write one byte to the channel's TX FIFO (TX8 +0x04,
 * gated on TX_FREE +0x14). */
static void mtp_dchid_tx(u64 base, u8 b)
{
    u64 dl = timeout_calculate(USEC_PER_SEC);
    while (read32(base + 0x14) == 0)
        if (timeout_expired(dl))
            return;
    write32(base + 0x04, b);
}

/* Send a comm SET_REPORT feature command {cmd, arg} on dchid channel 0x11,
 * header iface 0 (comm), subheader flags 0x80 (group FEATURE<<6 | SET_REPORT),
 * framed with the trailing u32 checksum (0xffffffff - sum_u32le of the rest). */
static void mtp_dchid_cmd2(u64 base, u8 seq, u8 cmd, u8 arg)
{
    u8 f[24] = {
        8, 0x11, 12, 0, seq, 0, 0, 0,  /* hdr: hdr_len, channel, length=12, seq, iface, pad */
        0x80, 0, 2, 0, 0, 0, 0, 0,     /* sub: flags, unk, len=2, retcode */
        cmd, arg, 0, 0,                /* payload (padded to 4) */
        0, 0, 0, 0,                    /* checksum (below) */
    };
    u32 sum = 0;
    for (int i = 0; i < 20; i += 4)
        sum += f[i] | (f[i + 1] << 8) | (f[i + 2] << 16) | ((u32)f[i + 3] << 24);
    u32 ck = 0xffffffffu - sum;
    f[20] = ck; f[21] = ck >> 8; f[22] = ck >> 16; f[23] = ck >> 24;
    for (int i = 0; i < 24; i++)
        mtp_dchid_tx(base, f[i]);
    printf("mtp-read: sent cmd %#x iface=%u seq=%u ck=%08x\n", cmd, arg, seq, ck);
}

/* Per-interface dchid TX sequence numbers (the Linux driver keeps one per interface and
 * advances it when a command completes). */
static u8 dchid_tx_seq[8];

/* General dchid command frame on the CMD channel (0x11) to interface `iface`:
 *   hdr  = {hdr_len 8, channel 0x11, length = roundup4(len)+8 (u16), seq, iface, pad u16}
 *   sub  = {flags, unk 0, length = len (u16, UNPADDED), retcode u32 = 0}
 *   body = payload zero-padded to 4 bytes
 *   tail = u32 checksum = 0xffffffff - sum of the preceding u32 LE words
 * flags = (report group << 6) | request: FEATURE group = 2 (0x80), OUTPUT group = 1 (0x40),
 * request SET_REPORT = 0. Matches the Linux dockchannel-hid dchid_send(). */
static void mtp_dchid_send(u64 base, u8 iface, u8 flags, const u8 *payload, u8 len)
{
    u8 f[8 + 8 + 32 + 4] = {0};
    u8 padded = (len + 3) & ~3;
    if (len > 32)
        return;
    u8 seq = dchid_tx_seq[iface & 7]++;
    f[0] = 8; f[1] = 0x11; f[2] = padded + 8; f[3] = 0; f[4] = seq; f[5] = iface;
    f[8] = flags; f[10] = len;
    for (u8 i = 0; i < len; i++)
        f[16 + i] = payload[i];
    u32 total = 16 + padded;
    u32 sum = 0;
    for (u32 i = 0; i < total; i += 4)
        sum += f[i] | (f[i + 1] << 8) | (f[i + 2] << 16) | ((u32)f[i + 3] << 24);
    u32 ck = 0xffffffffu - sum;
    f[total] = ck; f[total + 1] = ck >> 8; f[total + 2] = ck >> 16; f[total + 3] = ck >> 24;
    for (u32 i = 0; i < total + 4; i++)
        mtp_dchid_tx(base, f[i]);
}

/*
 * Mirror the guest's keyboard LED state (the HID LED output report Windows' kbdhid sends:
 * bit0 NumLock, bit1 CapsLock, bit2 ScrollLock...) onto the real keyboard, as a dchid
 * SET_REPORT of group OUTPUT to the keyboard interface (2).  The real report layout comes from
 * the keyboard's own HID descriptor, which is logged at startup (see mtp_dchid_trace); until
 * that is confirmed on hardware, variant 0 sends {report id 1, led bits} and variant 1 falls
 * back to {led bits} if the coprocessor's ACK reports an error.
 */
#define KBD_IFACE 2
static u8 kbd_led_variant;
static u8 kbd_led_state; /* what the GUEST last asked for (the self-test flash never changes this) */

/* Send one LED OUTPUT report to the real keyboard in the currently selected format. */
static void kbd_led_send(u8 leds)
{
    u64 base = mtp_profile->mtp_data;
    if (kbd_led_variant == 0) {
        u8 rep[2] = {1, leds};
        mtp_dchid_send(base, KBD_IFACE, 0x40, rep, 2);
    } else {
        u8 rep[1] = {leds};
        mtp_dchid_send(base, KBD_IFACE, 0x40, rep, 1);
    }
}

void hv_windows_mtp_set_kbd_leds(u8 leds)
{
    if (chip_id != T8132 || !mtp_profile || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE))
        return;
    kbd_led_state = leds;
    kbd_led_send(leds);
    printf("mtp-led: guest LED state %#x -> keyboard (variant %u)\n", leds, kbd_led_variant);
}

static u64 kbd_blink_off_at;

void hv_windows_mtp_kbd_led_host(bool pulse, u8 leds, u32 ms)
{
    if (chip_id != T8132 || !mtp_profile || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE))
        return;
    if (pulse) {
        kbd_led_send(leds);
        kbd_blink_off_at = mrs(CNTPCT_EL0) + (u64)ms * mrs(CNTFRQ_EL0) / 1000;
        printf("mtp-led: host pulse: LEDs %#x for %u ms\n", leds, ms);
    } else {
        kbd_blink_off_at = 0;
        kbd_led_state = leds;
        kbd_led_send(leds);
        printf("mtp-led: host sets LEDs %#x\n", leds);
    }
}

/*
 * Visual self-test of the whole LED path, independent of Windows: when the keyboard interface reports
 * READY (two EVENT_READY packets: stm + keyboard) light the Caps Lock LED for ~2 s, then put back
 * whatever the guest wants.  Lets a person at the machine confirm the LED works without having to wait
 * for Windows' own keyboard stack (~25 s later) and press Caps Lock.
 */
static u32 kbd_ready_seen;
static bool kbd_blink_started;

/*
 * Keyboard backlight: channel 0 of /arm-io/fpwm1 (the ADT child kbd-backlight, 25 kHz = 960
 * cycles of the 24 MHz clock, same programming as Linux's pwm-apple).  The PWM only drives the
 * LEDs when TWO power domains are active: fpwm1 itself (ADT clock-gates 0x3c, under SIO) AND the
 * separate PMGR "PMS_FPWM1" domain (device id 0x16 in the ADT pmgr table, no parents).  Measured
 * on the J715: with fpwm1 alone the block accepted CTRL/ON/OFF but the keys stayed dark; adding
 * PMS_FPWM1 lit them.
 */
#define KBL_PMS_FPWM1_ID 0x16
static void kbd_backlight_set(u8 level)
{
    int path[8];
    u64 base = 0;
    if (adt_path_offset(adt, "/arm-io/fpwm1/kbd-backlight") < 0 ||
        adt_path_offset_trace(adt, "/arm-io/fpwm1", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &base, NULL)) {
        printf("mtp-led: no kbd-backlight PWM in this ADT\n");
        return;
    }
    if (pmgr_power_enable(KBL_PMS_FPWM1_ID) < 0 || pmgr_adt_power_enable("/arm-io/fpwm1") < 0) {
        printf("mtp-led: could not power the keyboard backlight PWM\n");
        return;
    }
    u32 on = (u32)level * 960 / 255;
    write32(base + 0x1c, on);          /* ON_CYCLES  */
    write32(base + 0x18, 960 - on);    /* OFF_CYCLES */
    write32(base + 0x00, 0x4021);      /* ENABLE | OUTPUT_ENABLE | UPDATE */
    printf("mtp-led: keyboard backlight level %u/255 (PWM @%#lx on=%u/960)\n", level,
           (unsigned long)base, on);
}

/* Enable STM (the device-info gate; must be ready first) and the keyboard so the
 * coprocessor streams keyboard input reports. CMD_ENABLE_INTERFACE = 0xb4. */
static void mtp_dchid_enable_interfaces(void)
{
    u64 base = mtp_profile->mtp_data;
    mtp_dchid_cmd2(base, 0, 0xb4, 3);  /* stm */
    mtp_dchid_cmd2(base, 1, 0xb4, 2);  /* keyboard */
    /* The trackpad ("multi-touch", interface 1) is enabled later, by mtp_tp_ack(), after the stm device-id reads. */
    printf("mtp-handoff: DockChannel keyboard enabled (stm+kbd)\n");
}

/*
 * Log the dchid packets that are not keystrokes: a one-line summary of the first 80, and the
 * payload of the first few EVENT_INIT (0xf0) packets, which carry each interface's name and its
 * HID report descriptor -- the source of truth for the keyboard's real LED output report id and
 * bit layout.  Packet = hdr(8) + sub(8) + payload; `length` is the header's padded body size.
 */
static void mtp_dchid_trace(const u8 *p, u16 length)
{
    static u32 seen, init_dumped;
    const u8 *sub = p + 8, *payload = p + 16;
    u32 plen = sub[2] | (sub[3] << 8); /* unpadded payload length */
    u32 rc = sub[4] | (sub[5] << 8) | (sub[6] << 16) | ((u32)sub[7] << 24);
    if (plen > (u32)length - 8)
        plen = (u32)length - 8;
    if (seen < 80) {
        seen++;
        printf("mtp-rx: ch=%02x if=%u seq=%u flags=%02x len=%u rc=%x p0=%02x\n", p[1], p[5], p[4],
               sub[0], plen, rc, plen ? payload[0] : 0);
    }
    if (plen && payload[0] == 0xf0 && init_dumped < 8) {
        init_dumped++;
        printf("mtp-init if=%u len=%u:\n", p[5], plen);
        for (u32 i = 0; i < plen && i < 512; i += 32) {
            printf("  %03x:", i);
            for (u32 j = i; j < plen && j < i + 32 && j < 512; j++)
                printf(" %02x", payload[j]);
            printf("\n");
        }
    }
}

/* Continuous DockChannel keyboard reader: drain RX, assemble dchid packets, and
 * forward keyboard input reports (channel 0x12, iface 2, report id 1) to the
 * emulated USB keyboard. Called from the guest-run poll. */
/*
 * Trackpad ("multi-touch", interface 1) firmware, as Linux's dockchannel-hid loads it: the blob (see
 * tools/make_tpmtfw.py) sits in memory the MTP can DMA from; CMD_SEND_FIRMWARE {0x95, 2, 0, iface, u64 iova,
 * u32 size} on the comm interface, then two RESET_INTERFACE commands {0x40, 1, iface, state} with state 0 and
 * 2, then the MTP answers with EVENT_READY for that interface (within ~2 s) and starts streaming its reports.
 */
#define TP_IFACE 1
enum tp_state { TP_IDLE, TP_ID0, TP_ID1, TP_ENABLE, TP_FW_SENT, TP_RESET_PROBE, TP_RESET_SENT, TP_LIVE, TP_FAILED };
static u64 tpfw_iova;
static u32 tpfw_len;
static u8 tp_state;
static u64 tp_deadline;
static u64 tp_dims_at, tp_dims_deadline; /* the trackpad's size report (tp_dims_ask / tp_dims_answer) */
static void tp_dims_answer(const u8 *payload, u32 plen, u32 rc);

static void mtp_tpfw_map(void)
{
    struct hostsvc_shared *hs = hv_hostsvc_shared();
    if (!hs->tpfw_len || !hs->tpfw_buf || hs->tpfw_len > hs->tpfw_cap || hs->tpfw_iface_off >= hs->tpfw_len) {
        printf("mtp-tp: no trackpad firmware from the host (len %u): trackpad stays off\n", hs->tpfw_len);
        return;
    }
    u8 *blob = (u8 *)hs->tpfw_buf;
    blob[hs->tpfw_iface_off] = TP_IFACE; /* the placeholder byte is the interface number */
    u64 mapped = ALIGN_UP((u64)hs->tpfw_len, SZ_16K);
    dc_cvac_range(blob, mapped);
    sysop("dsb sy");
    u64 iova = iova_alloc(mtp.iovad, mapped);
    if (!iova || dart_map(mtp.dart, iova, blob, mapped) < 0) {
        printf("mtp-tp: cannot map the trackpad firmware into the MTP's DART\n");
        return;
    }
    tpfw_iova = iova;
    tpfw_len = hs->tpfw_len;
    printf("mtp-tp: trackpad firmware %u bytes ready at MTP IOVA %#lx\n", tpfw_len, (unsigned long)iova);
}

static void mtp_tp_comm(const u8 *cmd, u8 len)
{
    mtp_dchid_send(mtp_profile->mtp_data, 0, 0x80, cmd, len); /* comm interface, feature SET_REPORT */
}

static void mtp_tpfw_send(void)
{
    u8 cmd[16] = {0x95, 2, 0, TP_IFACE};
    for (int i = 0; i < 8; i++)
        cmd[4 + i] = tpfw_iova >> (8 * i);
    for (int i = 0; i < 4; i++)
        cmd[12 + i] = tpfw_len >> (8 * i);
    mtp_tp_comm(cmd, sizeof(cmd));
    tp_state = TP_FW_SENT;
    tp_deadline = mrs(CNTPCT_EL0) + 2 * mrs(CNTFRQ_EL0);
    printf("mtp-tp: CMD_SEND_FIRMWARE sent (iova %#lx, %u bytes)\n", (unsigned long)tpfw_iova, tpfw_len);
}

/*
 * RESET_INTERFACE (opcode 0x40) is COMM_CR_PWR_REQ_SET in the J715 MTP firmware (AppleMTPFirmwareMac-4340, comm_cr.c;
 * found by disassembling Firmware/J715_MtpFirmware.im4p).  Linux's 4-byte {0x40, 1, iface, state} is refused with
 * kIOReturnBadArgument (0xe00002c2) -- "unexpected payload size".  The firmware wants a 9-byte payload:
 *     [0] 0x40   [1] version = 2   [2] interface   [3] power state (< 4)   [4] transition (< 2)   [5..8] u32 argument
 * The state/transition meanings are unknown, so try the Linux pair (state 0 then 2) with a few transition/argument
 * combinations, one pair every 150 ms, stopping at the first "state 2" command that is acknowledged with retcode 0.
 */
static void mtp_tp_fail(const char *why);

struct tp_variant {
    u8 state0, state1, transition;
    u32 arg;
};
static const struct tp_variant tp_variants[] = {
    {0, 2, 0, 0}, {0, 2, 1, 0}, {0, 2, 0, 500}, {0, 2, 1, 500}, {1, 2, 0, 0}, {0, 3, 0, 0}, {0, 1, 0, 0}, {0, 3, 1, 0},
    {2, 0, 0, 0}, {0, 2, 0, 2000},
};
#define TP_NVARIANTS (sizeof(tp_variants) / sizeof(tp_variants[0]))
static u32 tp_probe_idx;
static u64 tp_probe_at;
static u8 tp_probe_seq[TP_NVARIANTS + 1][2];

static void mtp_tp_pwr_req(u8 state, u8 transition, u32 arg)
{
    u8 cmd[9] = {0x40, 2, TP_IFACE, state, transition, arg, arg >> 8, arg >> 16, arg >> 24};
    mtp_tp_comm(cmd, sizeof(cmd));
}

/*
 * The AFE (the touch controller, "Cumulus") reset is an SMC GPIO: ADT multi-touch function-afe-reset = pKW4
 * [gP1c, 0x10000] (the stm's is gP1d). The function's argument is "assert": key = 0x10000 | 1 holds the AFE in
 * reset, 0x10000 releases it; a working AFE reads gP1c = 0 (session 106m, 2026-12-06, after a power-on; gP1d = 0
 * too). After a warm restart (watchdog or SMC) the AFE keeps running its old firmware, the MTP firmware's
 * bootloader gets no answer on Z2 SPI ("rebooting AFE...") and the power-on ends in event 0xa2 (interface not
 * ready) -- sessions 106f-106l, whose AFE writes had the polarity backwards and left it held. So:
 *   stage 0: variants 0 and 1 with the line untouched (works after a power-on)
 *   stage 1: power method 2 as aurora-silicon's dockchannel-hid does it: OFF announced, AFE reset asserted, 50 ms,
 *            OFF confirmed, ON announced, AFE reset released, ON confirmed; 2.5 s for READY
 *   stage 2: the same pulse written the gpio-macsmc way (CMD_OUTPUT 0x01000000 | level), then variants 0 and 1
 *   then the remaining variants. Every step logs its readbacks.
 */
#define TP_AFE_PATH "/arm-io/dockchannel-mtp/mtp-transport/multi-touch"
#define TP_STM_PATH "/arm-io/dockchannel-mtp/mtp-transport/stm"
#define SMC_GPIO_OUTPUT 0x01000000u
static u32 tp_afe_stage; /* the stage above; 3 = the AFE line is done with */
static u32 tp_last;      /* the variant whose commands were sent last */

static u32 tp_gpio_read(u32 key)
{
    smc_dev_t *smc = smc_shared();
    u32 v = 0xffffffff;
    if (!smc || !key || smc_read(smc, key, &v, 4))
        return 0xffffffff;
    return v;
}

static u32 tp_afe_key(void)
{
    return smc_adt_function_key(TP_AFE_PATH, "function-afe-reset");
}

static void mtp_tp_afe_log(const char *when)
{
    u32 afe = tp_afe_key(), stm = smc_adt_function_key(TP_STM_PATH, "function-stm-reset");
    printf("mtp-tp: AFE line %s: afe-reset %c%c%c%c = %#x, stm-reset %c%c%c%c = %#x\n", when, afe >> 24, afe >> 16,
           afe >> 8, afe, tp_gpio_read(afe), stm >> 24, stm >> 16, stm >> 8, stm, tp_gpio_read(stm));
}

/* stage 1: power method 2, the AFE reset asserted while the interface is off */
static void mtp_tp_method2(void)
{
    mtp_tp_pwr_req(0, 0, 0); /* OFF, announced */
    mdelay(20);
    int a = smc_adt_function_set(TP_AFE_PATH, "function-afe-reset", 1); /* 0x10001: held in reset */
    mdelay(50);
    u32 held = tp_gpio_read(tp_afe_key());
    mtp_tp_pwr_req(0, 1, 0); /* OFF, confirmed */
    mdelay(20);
    mtp_tp_pwr_req(2, 0, 0); /* ON, announced */
    mdelay(20);
    int b = smc_adt_function_set(TP_AFE_PATH, "function-afe-reset", 0); /* 0x10000: released */
    mdelay(5);
    u32 rel = tp_gpio_read(tp_afe_key());
    mtp_tp_pwr_req(2, 1, 0); /* ON, confirmed */
    printf("mtp-tp: AFE stage 1: power method 2, reset asserted (%d, read %#x) then released (%d, read %#x); "
           "2.5 s for READY\n", a, held, b, rel);
}

/* stage 2: the same pulse, written as Linux's gpio-macsmc writes SMC GPIO outputs */
static void mtp_tp_afe_pulse_gpio(void)
{
    smc_dev_t *smc = smc_shared();
    u32 key = tp_afe_key();
    int a = (smc && key) ? smc_write_u32(smc, key, SMC_GPIO_OUTPUT | 1) : -1;
    mdelay(20);
    u32 held = tp_gpio_read(key);
    int b = (smc && key) ? smc_write_u32(smc, key, SMC_GPIO_OUTPUT | 0) : -1;
    mdelay(50);
    printf("mtp-tp: AFE stage 2: reset pulsed as CMD_OUTPUT (1: %d, read %#x; 0: %d, read %#x)\n", a, held, b,
           tp_gpio_read(key));
}

static void mtp_tp_probe_step(void)
{
    if (tp_afe_stage == 1) {
        mtp_tp_method2();
        tp_afe_stage = 2;
        tp_probe_idx = 0;
        tp_probe_at = mrs(CNTPCT_EL0) + (mrs(CNTFRQ_EL0) * 5) / 2;
        tp_deadline = tp_probe_at + 6 * mrs(CNTFRQ_EL0);
        return;
    }
    if (tp_probe_idx == 0 && tp_afe_stage == 0)
        mtp_tp_afe_log("at power-on");
    if (tp_probe_idx == 0 && tp_afe_stage == 2)
        mtp_tp_afe_pulse_gpio();
    if (tp_probe_idx >= TP_NVARIANTS) {
        mtp_tp_afe_log("at failure");
        mtp_tp_fail("no power-request variant was accepted");
        return;
    }
    const struct tp_variant *v = &tp_variants[tp_probe_idx];
    tp_last = tp_probe_idx;
    tp_probe_seq[tp_probe_idx][0] = dchid_tx_seq[0];
    mtp_tp_pwr_req(v->state0, v->transition, v->arg);
    tp_probe_seq[tp_probe_idx][1] = dchid_tx_seq[0];
    mtp_tp_pwr_req(v->state1, v->transition, v->arg);
    printf("mtp-tp: probe %u (AFE stage %u): PWR_REQ states %u then %u, transition %u, arg %u (seq %u,%u)\n",
           tp_probe_idx, tp_afe_stage, v->state0, v->state1, v->transition, v->arg, tp_probe_seq[tp_probe_idx][0],
           tp_probe_seq[tp_probe_idx][1]);
    tp_probe_idx++;
    if (tp_afe_stage != 1 && tp_afe_stage < 3 && tp_probe_idx == 2) {
        tp_afe_stage++;          /* 0 -> 1: method 2 next; 2 -> 3: on with variant 2 */
        if (tp_afe_stage == 1)
            tp_probe_idx = 0;
    }
    tp_probe_at = mrs(CNTPCT_EL0) + (mrs(CNTFRQ_EL0) * 3) / 2; /* 1.5 s for READY before the next variant */
    tp_deadline = tp_probe_at + 6 * mrs(CNTFRQ_EL0);
}

static void mtp_tp_arm(void)
{
    tp_deadline = mrs(CNTPCT_EL0) + 2 * mrs(CNTFRQ_EL0);
}

/* Linux reads the stm interface's device-id (0x10) and serial (0x11) feature reports before it creates
 * the other interfaces; a feature GET_REPORT is flags 0x81 on that interface. */
#define STM_IFACE 3
static void mtp_tp_get(u8 report)
{
    mtp_dchid_send(mtp_profile->mtp_data, STM_IFACE, 0x81, &report, 1);
    mtp_tp_arm();
}

static void mtp_tp_fail(const char *why)
{
    printf("mtp-tp: FAILED: %s (state %u)\n", why, tp_state);
    tp_state = TP_FAILED;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 err = read32(mtp.dart_base + 0x100), lo = read32(mtp.dart_base + 0x170), hi = read32(mtp.dart_base + 0x174);
    exc_guard = saved;
    if (exc_count == before)
        printf("mtp-tp: MTP DART error status %#x, fault address %#x%08x\n", err, hi, lo);
    rtkit_dump_syslog(mtp.rtkit, "trackpad");
    rtkit_dump_oslog(mtp.rtkit, "trackpad", 8192);
}

static void mtp_tp_start(void)
{
    printf("mtp-tp: stm+keyboard up; reading the stm device id like Linux, then bringing up the trackpad\n");
    tp_state = TP_ID0;
    mtp_tp_get(0x10);
}

/* An ACK on the command channel. Walks the sequence Linux's dockchannel-hid uses for the multi-touch
 * interface: stm GET 0x10, GET 0x11, ENABLE_INTERFACE, SEND_FIRMWARE, RESET_INTERFACE 0, RESET_INTERFACE 2. */
static void mtp_tp_ack(const u8 *p, const u8 *payload)
{
    u8 iface = p[5];
    u32 plen = p[10] | (p[11] << 8);
    u32 rc = p[12] | (p[13] << 8) | (p[14] << 16) | ((u32)p[15] << 24);
    u8 op = plen ? payload[0] : 0;

    if (iface == TP_IFACE && op == 0xd9 && tp_dims_deadline) {
        tp_dims_answer(payload, plen, rc);
        return;
    }
    if (iface == STM_IFACE && (tp_state == TP_ID0 || tp_state == TP_ID1) && op == (tp_state == TP_ID0 ? 0x10 : 0x11)) {
        printf("mtp-tp: stm report %#x -> rc=%#x len=%u:", op, rc, plen);
        for (u32 i = 1; i < plen && i < 20; i++)
            printf(" %02x", payload[i]);
        printf("\n");
        if (tp_state == TP_ID0) {
            tp_state = TP_ID1;
            mtp_tp_get(0x11);
        } else {
            u8 en[2] = {0xb4, TP_IFACE};
            tp_state = TP_ENABLE;
            mtp_tp_comm(en, 2);
            mtp_tp_arm();
            printf("mtp-tp: ENABLE_INTERFACE sent for the trackpad (interface %u)\n", TP_IFACE);
        }
        return;
    }
    if (iface != 0)
        return;
    if (op == 0xb4 && tp_state == TP_ENABLE) {
        printf("mtp-tp: ACK for ENABLE rc=%#x\n", rc);
        if (rc)
            mtp_tp_fail("ENABLE refused");
        else
            mtp_tpfw_send();
        return;
    }
    if (op == 0x95 && tp_state == TP_FW_SENT) {
        printf("mtp-tp: ACK for SEND_FIRMWARE rc=%#x\n", rc);
        if (rc) {
            mtp_tp_fail("firmware refused");
            return;
        }
        tp_state = TP_RESET_PROBE;
        tp_probe_idx = 0;
        tp_probe_at = mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 4;
        tp_deadline = tp_probe_at + 8 * mrs(CNTFRQ_EL0);
        printf("mtp-tp: firmware accepted; sending the 9-byte power request (version 2) shortly\n");
        return;
    }
    if (op == 0x40) {
        printf("mtp-tp: ACK for RESET_INTERFACE seq=%u rc=%#x (state %u)\n", p[4], rc, tp_state);
        if (tp_state == TP_RESET_PROBE && p[4] == tp_probe_seq[tp_last][1])
            printf("mtp-tp: variant %u 'second' command answered rc=%#x; waiting 1.5 s for READY\n", tp_last, rc);
    }
}

/*
 * Trackpad frames -> virtual USB mouse.  The multi-touch interface streams frames shaped like Linux's
 * hid-magicmouse MTP parser expects (report id 0x75 or the descriptor's vendor id 0x44, 38-byte header with
 * num_fingers at offset 22 and the click in bit 0 of offset 23, then 30-byte finger records: signed 16-bit x at +4,
 * y at +6 (y grows upward), touch_major at +18, non-zero = touching).  One finger moves the pointer (relative, from
 * successive positions); two fingers scroll; the button is the left click.  Deltas are accumulated across a poll and
 * handed to the mouse as at most a few reports per poll.
 */
#define TP_DIV_DEFAULT 9         /* device units (~95 per mm) per mouse count: ~10 counts/mm */
#define TP_WHEEL_DIV_DEFAULT 220 /* device units of two-finger travel per wheel notch */
static struct {
    bool have;
    int touching;
    s32 x, y;
    u8 buttons;
    s32 acc_dx, acc_dy, acc_wheel;
    u32 frames, moved;
} tp;

static void tp_send(u8 buttons, s32 dx, s32 dy, s32 wheel)
{
    u8 r[4] = {buttons, (u8)(s8)dx, (u8)(s8)dy, (u8)(s8)wheel};
    hv_xhci_mouse_report(r);
}

static void tp_flush(void)
{
    struct hostsvc_shared *hs = hv_hostsvc_shared();
    s32 div = hs->tp_div ? (s32)hs->tp_div : TP_DIV_DEFAULT;
    s32 wdiv = hs->tp_wheel_div ? (s32)hs->tp_wheel_div : TP_WHEEL_DIV_DEFAULT;
    for (int guard = 0; guard < 4; guard++) {
        s32 ox = tp.acc_dx / div, oy = tp.acc_dy / div, ow = tp.acc_wheel / wdiv;
        if (!ox && !oy && !ow)
            return;
        if (ox > 127) ox = 127;
        if (ox < -127) ox = -127;
        if (oy > 127) oy = 127;
        if (oy < -127) oy = -127;
        if (ow > 127) ow = 127;
        if (ow < -127) ow = -127;
        tp.acc_dx -= ox * div;
        tp.acc_dy -= oy * div;
        tp.acc_wheel -= ow * wdiv;
        tp_send(tp.buttons, ox, oy, ow);
        tp.moved++;
    }
}

/*
 * Touchpad mode (Windows selected it on the emulated device): each finger becomes a Precision Touchpad
 * contact.  The frames carry no finger identity usable here, so contacts are tracked by position: each
 * contact still down takes the nearest finger of the new frame (within TP_MATCH units), a contact left
 * without one is reported once more with tip 0 at its last position and freed, and new fingers get free
 * ids.  Coordinates go through tp_geo (tp_map_x/y); on the J715 X + 5900 (0..12400) and 7400 - Y (0..7600): the pad's
 * Y runs -200 (bottom) .. 7400 (top)
 * and grows upward, a touchpad's grows downward.  (Was 200 - Y: everything clamped to the top edge, so the
 * pointer only moved sideways -- session 106, 2026-12-06.)
 */
#define TP_MATCH 2500 /* device units (~26 mm) a finger may move between frames and keep its contact */

/*
 * The trackpad's surface in its own units (x grows right, y grows up), mapped onto the touchpad's fixed
 * logical range (HV_PTP_LOG_X x HV_PTP_LOG_Y). The J715's, measured (sessions 106-107), map one to one.
 * Another MacBook's trackpad has another size: it reports it in feature report 0xd9 (tp_dims_answer), which
 * replaces these and the descriptor's physical size while Windows has not yet read the touchpad.
 */
static struct {
    s32 x_min, x_max, y_min, y_max;
} tp_geo = {-5900, 6500, -200, 7400};
static struct {
    bool down;
    u8 id;
    s32 x, y;
} ptp[HV_PTP_MAX_CONTACTS];
static bool ptp_mode, ptp_btn;
static u8 ptp_next_id;

static u16 ptp_clamp(s32 v, s32 max)
{
    return (u16)(v < 0 ? 0 : v > max ? max : v);
}

static u16 tp_map_x(s32 x)
{
    return ptp_clamp((s32)((s64)(x - tp_geo.x_min) * HV_PTP_LOG_X / (tp_geo.x_max - tp_geo.x_min)), HV_PTP_LOG_X);
}

static u16 tp_map_y(s32 y)
{
    return ptp_clamp((s32)((s64)(tp_geo.y_max - y) * HV_PTP_LOG_Y / (tp_geo.y_max - tp_geo.y_min)), HV_PTP_LOG_Y);
}

/*
 * The trackpad's own size: feature report 0xd9 on its interface, asked once 200 ms after it is READY (when the
 * enable report has had its answer). Read as {id, le32 width, le32 height (0.01 mm), s16 x_min, y_min, x_max,
 * y_max (its units)}, the dimensions report Linux's MacBook trackpad driver reads; the raw answer is always
 * logged. Used only when every number is plausible and Windows has not read the touchpad yet. The J715 keeps
 * its measured geometry whatever the answer (it is logged against it).
 */
static void tp_dims_ask(void)
{
    u8 r = 0xd9;
    tp_dims_at = 0;
    tp_dims_deadline = mrs(CNTPCT_EL0) + 2 * mrs(CNTFRQ_EL0);
    mtp_dchid_send(mtp_profile->mtp_data, TP_IFACE, 0x81, &r, 1); /* feature GET_REPORT */
    printf("mtp-tp: asked the trackpad for its size (feature report 0xd9)\n");
}

static void tp_dims_answer(const u8 *payload, u32 plen, u32 rc)
{
    tp_dims_deadline = 0;
    printf("mtp-tp: size report rc=%#x len=%u:", rc, plen);
    for (u32 i = 0; i < plen && i < 40; i++)
        printf(" %02x", payload[i]);
    printf("\n");
    if (rc || plen < 17)
        return;
    u32 w = payload[1] | (payload[2] << 8) | (payload[3] << 16) | ((u32)payload[4] << 24);
    u32 h = payload[5] | (payload[6] << 8) | (payload[7] << 16) | ((u32)payload[8] << 24);
    s32 x0 = (s16)(payload[9] | (payload[10] << 8)), y0 = (s16)(payload[11] | (payload[12] << 8));
    s32 x1 = (s16)(payload[13] | (payload[14] << 8)), y1 = (s16)(payload[15] | (payload[16] << 8));
    printf("mtp-tp: read as %u x %u (0.01 mm), x %d..%d, y %d..%d\n", w, h, x0, x1, y0, y1);
    bool sane = w >= 6000 && w <= 25000 && h >= 4000 && h <= 15000 && x1 - x0 >= 5000 && x1 - x0 <= 30000 &&
                y1 - y0 >= 3000 && y1 - y0 <= 20000 && x0 < 0 && x1 > 0 && y0 <= 0 && y1 > 0;
    if (!sane) {
        printf("mtp-tp: not a plausible size: keeping the J715's geometry\n");
        return;
    }
    if (board_id == 0x2e) {
        printf("mtp-tp: J715: keeping the measured geometry (x %d..%d, y %d..%d); the report %s it\n", tp_geo.x_min,
               tp_geo.x_max, tp_geo.y_min, tp_geo.y_max,
               x0 == tp_geo.x_min && x1 == tp_geo.x_max && y0 == tp_geo.y_min && y1 == tp_geo.y_max ? "matches"
                                                                                                  : "differs from");
        return;
    }
    u16 px = (u16)((w * 10 + 127) / 254), py = (u16)((h * 10 + 127) / 254); /* 0.01 mm -> 0.01 inch */
    if (!hv_xhci_ptp_set_size(px, py)) {
        printf("mtp-tp: Windows has already read the touchpad: keeping the J715's geometry this boot\n");
        return;
    }
    tp_geo.x_min = x0;
    tp_geo.x_max = x1;
    tp_geo.y_min = y0;
    tp_geo.y_max = y1;
    printf("mtp-tp: touchpad fitted to this trackpad: %u.%02u x %u.%02u in, x %d..%d, y %d..%d\n", px / 100, px % 100,
           py / 100, py % 100, x0, x1, y0, y1);
}

static void tp_ptp_frame(const u8 *r, u32 n, u8 buttons)
{
    s32 fx[16], fy[16];
    bool used[16] = {false};
    u32 nf = 0;
    for (u32 i = 0; i < n && nf < 16; i++) {
        const u8 *f = r + 38 + 30 * i;
        if (!(f[18] | f[19])) /* touch_major == 0: not touching */
            continue;
        fx[nf] = (s16)(f[4] | (f[5] << 8));
        fy[nf] = (s16)(f[6] | (f[7] << 8));
        /* the pad's real coordinate range, logged as it widens (a few lines per session) */
        static s32 rx0 = 32767, rx1 = -32768, ry0 = 32767, ry1 = -32768;
        static u32 range_logs;
        if (fx[nf] < rx0 - 300 || fx[nf] > rx1 + 300 || fy[nf] < ry0 - 300 || fy[nf] > ry1 + 300) {
            rx0 = min(rx0, fx[nf]);
            rx1 = max(rx1, fx[nf]);
            ry0 = min(ry0, fy[nf]);
            ry1 = max(ry1, fy[nf]);
            if (range_logs++ < 24)
                printf("mtp-tp: pad range so far x %d..%d y %d..%d\n", rx0, rx1, ry0, ry1);
        }
        nf++;
    }
    if (!hv_xhci_ptp_surface())
        nf = 0; /* surface reporting off (touchpad disabled in Windows): every contact lifts */

    struct ptp_contact out[HV_PTP_MAX_CONTACTS];
    u32 no = 0;
    for (u32 k = 0; k < HV_PTP_MAX_CONTACTS; k++) {
        if (!ptp[k].down)
            continue;
        int best = -1;
        s64 bestd = (s64)TP_MATCH * TP_MATCH;
        for (u32 f = 0; f < nf; f++) {
            if (used[f])
                continue;
            s64 dx = fx[f] - ptp[k].x, dy = fy[f] - ptp[k].y;
            if (dx * dx + dy * dy < bestd) {
                bestd = dx * dx + dy * dy;
                best = (int)f;
            }
        }
        if (best >= 0) {
            used[best] = true;
            ptp[k].x = fx[best];
            ptp[k].y = fy[best];
        } else {
            ptp[k].down = false; /* lifted: one last report at the last position, tip 0 */
        }
        out[no].id = ptp[k].id;
        out[no].tip = ptp[k].down;
        out[no].confidence = true;
        out[no].x = tp_map_x(ptp[k].x);
        out[no].y = tp_map_y(ptp[k].y);
        no++;
    }
    for (u32 f = 0; f < nf && no < HV_PTP_MAX_CONTACTS; f++) {
        if (used[f])
            continue;
        u32 k = 0;
        while (k < HV_PTP_MAX_CONTACTS && ptp[k].down)
            k++;
        if (k == HV_PTP_MAX_CONTACTS)
            break;
        /* a fresh id (0..15), distinct from every contact in this frame, lifting ones included */
        for (int tries = 0; tries < 16; tries++) {
            u8 id = ptp_next_id++ & 15;
            bool taken = false;
            for (u32 j = 0; j < no; j++)
                taken |= out[j].id == id;
            if (!taken) {
                ptp[k].id = id;
                break;
            }
        }
        ptp[k].down = true;
        ptp[k].x = fx[f];
        ptp[k].y = fy[f];
        out[no].id = ptp[k].id;
        out[no].tip = true;
        out[no].confidence = true;
        out[no].x = tp_map_x(fx[f]);
        out[no].y = tp_map_y(fy[f]);
        no++;
    }
    bool btn = (buttons & 1) && hv_xhci_ptp_button();
    if (no || btn != ptp_btn)
        hv_xhci_ptp_report(out, no, btn);
    ptp_btn = btn;
}

static void tp_frame(const u8 *r, u32 len)
{
    if (len < 38 || (len - 38) % 30)
        return;
    u32 nrec = (len - 38) / 30, n = r[22];
    if (n > nrec)
        n = nrec;
    if (n > 16)
        n = 16;
    u8 buttons = r[23] & 1;
    bool want_ptp = hv_xhci_ptp_active();
    if (want_ptp != ptp_mode) {
        /* switching collections: release everything on the old one, start the new one clean */
        if (want_ptp) {
            tp_flush();
            if (tp.buttons)
                tp_send(0, 0, 0, 0);
        }
        memset(&tp, 0, sizeof(tp));
        memset(ptp, 0, sizeof(ptp));
        ptp_btn = false;
        ptp_mode = want_ptp;
        printf("mtp-tp: trackpad now reports as a %s\n", want_ptp ? "Precision Touchpad" : "mouse");
    }
    if (ptp_mode) {
        tp.frames++;
        tp_ptp_frame(r, n, buttons);
        return;
    }
    int touching = 0;
    s32 sx = 0, sy = 0;
    for (u32 i = 0; i < n; i++) {
        const u8 *f = r + 38 + 30 * i;
        if (!(f[18] | f[19])) /* touch_major == 0: not touching */
            continue;
        sx += (s16)(f[4] | (f[5] << 8));
        sy += (s16)(f[6] | (f[7] << 8));
        touching++;
    }
    tp.frames++;
    if (touching) {
        s32 cx = sx / touching, cy = sy / touching;
        if (tp.have && tp.touching == touching) {
            if (touching == 1) {
                tp.acc_dx += cx - tp.x;
                tp.acc_dy += tp.y - cy; /* the pad's y grows upward; the screen's downward */
            } else if (touching == 2) {
                tp.acc_wheel += cy - tp.y; /* natural scrolling: fingers up -> content up */
            }
        }
        tp.x = cx;
        tp.y = cy;
        tp.have = true;
        tp.touching = touching;
    } else {
        tp.have = false;
        tp.touching = 0;
    }
    if (buttons != tp.buttons) {
        tp_flush();
        tp.buttons = buttons;
        tp_send(buttons, 0, 0, 0);
    }
}

static u8 dchid_rx[4096];
static u32 dchid_rxlen;
static void mtp_dchid_poll(void)
{
    if (chip_id != T8132 || !mtp_profile || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE))
        return;
    u64 base = mtp_profile->mtp_data;
    if (tp_state == TP_RESET_PROBE && mrs(CNTPCT_EL0) >= tp_probe_at)
        mtp_tp_probe_step();
    if (tp_state >= TP_ID0 && tp_state <= TP_RESET_SENT && mrs(CNTPCT_EL0) >= tp_deadline)
        mtp_tp_fail("timed out");
    if (tp_dims_at && tp_state == TP_LIVE && mrs(CNTPCT_EL0) >= tp_dims_at)
        tp_dims_ask();
    if (tp_dims_deadline && mrs(CNTPCT_EL0) >= tp_dims_deadline) {
        tp_dims_deadline = 0;
        printf("mtp-tp: no answer to the size report: keeping the J715's geometry\n");
    }
    if (kbd_blink_off_at && mrs(CNTPCT_EL0) >= kbd_blink_off_at) {
        kbd_blink_off_at = 0;
        kbd_led_send(kbd_led_state);
        printf("mtp-led: self-test flash over; LED back to guest state %#x\n", kbd_led_state);
    }
    while (read32(base + 0x2c) && dchid_rxlen < sizeof(dchid_rx))
        dchid_rx[dchid_rxlen++] = read32(base + 0x1c) >> 8;

    u32 off = 0;
    while (dchid_rxlen - off >= 16) {
        u8 *p = dchid_rx + off;
        if (p[0] != 8) { /* resync on hdr_len = 8 */
            off++;
            continue;
        }
        u16 length = p[2] | (p[3] << 8);
        u32 pktlen = 8u + length + 4u;
        if (length < 8 || pktlen > sizeof(dchid_rx)) {
            off++;
            continue;
        }
        if (dchid_rxlen - off < pktlen)
            break; /* wait for the rest of the packet */
        const u8 *payload = p + 16;  /* after hdr(8) + subhdr(8) */
        if (p[1] == 0x12 && p[5] == 2 && payload[0] == 1) {
            /* keyboard input report id 1: [modifier, reserved, 6 keycodes] */
            hv_xhci_key_report(payload + 1);
        } else if (p[1] == 0x12 && p[5] == 1 && payload[0] != 0xf0 && payload[0] != 0xf1) {
            /* trackpad ("multi-touch", iface 1): report id 2 is its relative-pointer collection
             * {buttons, dx, dy, 4 pad bytes}; id 0x3f / 0x44 are the raw multitouch frames. */
            static u32 tp_logged;
            u32 plen = p[10] | (p[11] << 8); /* unpadded payload length */
            if (tp_logged < 24 || (payload[0] != 0x44 && payload[0] != 0x75 && tp_logged < 60)) {
                tp_logged++;
                printf("mtp-tp: report id %#x len %u b1=%#x b2=%#x b3=%#x\n", payload[0], plen, payload[1],
                       payload[2], payload[3]);
            }
            if (payload[0] == 2) {
                u8 mouse[4] = {payload[1], payload[2], payload[3], 0};
                if (!hv_xhci_ptp_active())
                    hv_xhci_mouse_report(mouse);
            } else if (payload[0] == 0x44 || payload[0] == 0x75) {
                tp_frame(payload, plen);
            }
        } else {
            mtp_dchid_trace(p, length);
            if (p[1] == 0x12 && payload[0] == 0xf1) {
                static u32 ready_logged;
                if (ready_logged < 12) {
                    ready_logged++;
                    printf("mtp-tp: EVENT_READY bytes %02x %02x %02x %02x\n", payload[0], payload[1], payload[2],
                           payload[3]);
                }
                if (payload[1] == TP_IFACE && (tp_state == TP_RESET_SENT || tp_state == TP_RESET_PROBE)) {
                    tp_state = TP_LIVE;
                    printf("mtp-tp: *** trackpad interface READY -- firmware accepted ***\n");
                    {
                        /* Linux sends nothing to MTP trackpads, but its SPI/USB siblings enable multi-touch with
                         * feature report 0x02 = 1; try it once and log what the device says. */
                        u8 en[2] = {0x02, 0x01};
                        mtp_dchid_send(mtp_profile->mtp_data, TP_IFACE, 0x80, en, 2);
                    }
                    tp_dims_at = mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 5; /* then its size (tp_dims_ask) */
                }
            }
            if (p[1] == 0x12 && payload[0] == 0xa2 && (p[10] | (p[11] << 8)) >= 2) /* the firmware's "interface not ready" */
                printf("mtp-tp: firmware reports interface %u NOT ready (0xa2)\n", payload[1]);
            if (p[1] == 0x12 && payload[0] == 0xa0) { /* EVENT_GPIO_CMD: the MTP asks the AP to drive a GPIO */
                static u32 gpio_logged;
                if (gpio_logged < 8) {
                    gpio_logged++;
                    printf("mtp-tp: EVENT_GPIO_CMD (not answered):");
                    for (u32 i = 0; i < 16 && i < length - 8u; i++)
                        printf(" %02x", payload[i]);
                    printf("\n");
                }
            }
            if (p[1] == 0x11)
                mtp_tp_ack(p, payload);
            if (p[1] == 0x12 && payload[0] == 0xf1 && ++kbd_ready_seen == 2 && tpfw_iova && tp_state == TP_IDLE)
                mtp_tp_start(); /* stm + keyboard are up */
            if (p[1] == 0x12 && payload[0] == 0xf1 && kbd_ready_seen == 2 && !kbd_blink_started) {
                kbd_blink_started = true;
                kbd_led_send(0x02); /* Caps Lock */
                kbd_blink_off_at = mrs(CNTPCT_EL0) + 2 * mrs(CNTFRQ_EL0);
                printf("mtp-led: keyboard ready -> self-test: Caps Lock LED ON for 2 s\n");
            }
            /* ACK to our keyboard LED command: a nonzero retcode means the report format was
             * refused, so retry once in the other format. */
            if (p[1] == 0x11 && p[5] == KBD_IFACE && p[8] == 0x40) {
                u32 rc = p[12] | (p[13] << 8) | (p[14] << 16) | ((u32)p[15] << 24);
                if (rc && kbd_led_variant == 0) {
                    kbd_led_variant = 1;
                    printf("mtp-led: LED report refused (retcode %#x); switching to no-report-id\n",
                           rc);
                    hv_windows_mtp_set_kbd_leds(kbd_led_state);
                }
            }
        }
        off += pktlen;
    }
    tp_flush();
    if (off) { /* keep the partial tail */
        for (u32 i = off; i < dchid_rxlen; i++)
            dchid_rx[i - off] = dchid_rx[i];
        dchid_rxlen -= off;
    }
}

bool hv_windows_mtp_prepare(void)
{
    if (!hv_windows_mtp_enabled())
        return true;
    if (mtp.attempted)
        return false;
    mtp.attempted = true;
    printf("mtp-handoff: phase1 resource and memory admission\n");
    if (!resources_valid()) {
        printf("mtp-handoff: resource or reserved-memory admission failed\n");
        return false;
    }
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    printf("mtp-handoff: phase2 power admission\n");
    if (!power(MTP_PATH) || !power(DART_PATH) || !power(DOCK_PATH) || exc_count != before)
        goto fail;
    printf("mtp-handoff: phase3 inherited ASC/DART state\n");
    mtp.asc = asc_init(MTP_PATH);
    if (!mtp.asc || asc_cpu_running(mtp.asc) || exc_count != before ||
        read32(mtp.dart_base + DART_PROTECT) & 1 || read32(mtp.dart_base + DART_TTBR) & 1 ||
        read32(mtp.dart_base + DART_ENABLE) & 1 || (read32(mtp.dart_base + DART_TCR) & ~1U) ||
        (read32(mtp.dart_base + DART_TLBI) & BIT(31)) || exc_count != before) {
        printf("mtp-handoff: inherited ASC/DART is active, locked or unreadable\n");
        goto fail;
    }
    mtp.owned = true;
    printf("mtp-handoff: phase4 DAPF and DART setup\n");
    /* J813 programs the MTP DART's DAPF through the generic path. The generic
     * dapf_init() refuses to program a T8132 DAPF ("preserving filter state"),
     * so on J715 use the explicit halted-DART T8132 programmer. The DAPF is reg
     * index 1 (ADT "instance" tags: TRAD/DART, FPAD/DAPF, FPAG/PS_PROT). */
    int dr = (chip_id == T8132) ? dapf_init_t8132_halted(DART_PATH, 1)
                                : dapf_init(DART_PATH, 1);
    if (dr < 0) {
        printf("mtp-dbg p4: dapf_init fail (chip %#x ret %d)\n", (unsigned)chip_id, dr);
        goto fail;
    }
    if (!power(DART_PATH)) { printf("mtp-dbg p4: power(DART) fail\n"); goto fail; }
    if (exc_count != before) { printf("mtp-dbg p4: fault after dapf/power\n"); goto fail; }
    mtp.dart = dart_init_adt(DART_PATH, 0, 0, false);
    if (!mtp.dart) { printf("mtp-dbg p4: dart_init_adt NULL\n"); goto fail; }
    if (dart_is_locked(mtp.dart)) { printf("mtp-dbg p4: dart locked\n"); goto fail; }
    if (exc_count != before) { printf("mtp-dbg p4: fault after dart_init\n"); goto fail; }
    {
        u32 tcr = read32(mtp.dart_base + DART_TCR);
        u32 ttbr = read32(mtp.dart_base + DART_TTBR);
        u32 tlbi = read32(mtp.dart_base + DART_TLBI);
        printf("mtp-dbg p4: dart_base=%#lx TCR=%#x TTBR=%#x TLBI=%#x fault=%d\n",
               (unsigned long)mtp.dart_base, tcr, ttbr, tlbi, exc_count != before);
        if (tcr != 1 || !(ttbr & 1) || (tlbi & BIT(31)) || exc_count != before) {
            printf("mtp-dbg p4: dart state bad\n");
            goto fail;
        }
    }
    mtp.iovad = iovad_init(SZ_32M, SZ_32M + 0x10000000ULL);
    if (!mtp.iovad) { printf("mtp-dbg p4: iovad_init fail\n"); goto fail; }
    printf("mtp-handoff: phase5 reserved staging and DMA mapping\n");
    memset((void *)mtp_profile->mtp_stage, 0, MTP_RESERVE_SIZE);
    dc_cvac_range((void *)mtp_profile->mtp_stage, MTP_RESERVE_SIZE);
    if (dart_map(mtp.dart, MTP_STAGE_DVA, (void *)mtp_profile->mtp_stage, MTP_STAGE_SIZE) < 0)
        { printf("mtp-dbg p5: dart_map fail\n"); goto fail; }
    if (exc_count != before || (read32(mtp.dart_base + DART_TLBI) & BIT(31)))
        { printf("mtp-dbg p5: fault/tlbi after map\n"); goto fail; }
    for (u64 offset = 0; offset < MTP_STAGE_SIZE; offset += SZ_16K)
        if ((u64)dart_translate_silent(mtp.dart, MTP_STAGE_DVA + offset) != mtp_profile->mtp_stage + offset)
            goto fail;
    printf("mtp-handoff: phase6 fixed-pool RTKit boot\n");
    mtp.rtkit = rtkit_init("mtp-handoff", mtp.asc, mtp.dart, mtp.iovad, NULL, false);
    if (!mtp.rtkit) { printf("mtp-dbg p6: rtkit_init NULL\n"); goto fail; }
    if (!rtkit_set_phys_window(mtp.rtkit, mtp_profile->mtp_sram, MTP_SRAM_SIZE)) {
        printf("mtp-dbg p6: set_phys_window fail\n"); goto fail;
    }
    if (!rtkit_set_buffer_pool(mtp.rtkit, mtp_profile->mtp_stage + MTP_STAGE_SIZE, MTP_STAGE_SIZE)) {
        printf("mtp-dbg p6: set_buffer_pool fail\n"); goto fail;
    }
    if (!rtkit_set_early_ap_power(mtp.rtkit, true)) {
        printf("mtp-dbg p6: set_early_ap_power fail\n"); goto fail;
    }
    if (!rtkit_boot_timed(mtp.rtkit, MTP_TIMEOUT)) {
        struct rtkit_rejection rej;
        if (rtkit_get_first_rejection(mtp.rtkit, &rej))
            printf("mtp-dbg p6: boot fail reason=%u msg0=%#lx msg1=%#lx\n",
                   (unsigned)rej.reason, (unsigned long)rej.msg0, (unsigned long)rej.msg1);
        else
            printf("mtp-dbg p6: rtkit_boot_timed fail (no rejection)\n");
        goto fail;
    }
    if (exc_count != before) { printf("mtp-dbg p6: fault during boot\n"); goto fail; }
    u64 deadline = timeout_calculate(MTP_TIMEOUT);
    u32 count = 0;
    printf("mtp-handoff: phase7 non-consuming DockChannel readiness\n");
    do {
        int serviced = rtkit_service_quiet(mtp.rtkit, 4);
        if (exc_count != before) {
            printf("mtp-handoff: phase7 RTKit MMIO fault\n");
            goto fail;
        }
        if (serviced < 0) {
            struct rtkit_rejection rejection;
            if (rtkit_get_first_rejection(mtp.rtkit, &rejection))
                printf("mtp-handoff: phase7 RTKit rejected reason=%u msg0=%#lx msg1=%#lx\n",
                       (unsigned)rejection.reason, (unsigned long)rejection.msg0,
                       (unsigned long)rejection.msg1);
            else
                printf("mtp-handoff: phase7 RTKit service state failure\n");
            goto fail;
        }
        count = read32(mtp_profile->mtp_data + 0x2c); /* RX_COUNT only; never consume INIT. */
        if (exc_count != before) {
            printf("mtp-handoff: phase7 DockChannel MMIO fault\n");
            goto fail;
        }
        if (count)
            break;
    } while (!timeout_expired(deadline));
    if (!count) {
        printf("mtp-handoff: phase7 readiness timeout\n");
        goto fail;
    }
    __atomic_store_n(&mtp.ready, true, __ATOMIC_RELEASE);
    if (chip_id == T8132) {
        /* J715 all-aura keyboard: enable the DockChannel keyboard and present an
         * emulated USB keyboard to the guest. aura keeps the live coprocessor (no
         * handoff -> no guest-memory corruption / 0x109); the guest-run poll reads
         * keystrokes and feeds them to the emulated controller. */
        mtp_dchid_enable_interfaces();
        dchid_tx_seq[0] = 2; /* the two enable commands used comm seq 0..1 */
        mtp_tpfw_map();
        hv_map_xhci(XHCI_BASE, XHCI_GSIV);
        hv_map_cppc_t8132(); /* the _CPC register page: Windows drives the CPU clusters' clocks */
        hv_map_vnvme();      /* native mode: the internal SSD as a PCI NVMe disk (hv_vnvme.c) */
        hv_map_battery_t8132(); /* battery / AC status from the SMC for Mu's ACPI battery (hv_battery.c) */
        hv_map_wlan_t8132();    /* Wi-Fi/BT module: rail, link, BARs, MSI, DART windows for Windows' drivers */
        hv_map_gpu_t8132(); /* EXPERIMENTAL: MMIO-only GPU remap, see hv_gpu.c */
        kbd_backlight_set(128); /* ~50%: the keys light up as soon as Windows starts */
        exc_guard = saved;
        printf("mtp-handoff: chip 0x8132 all-aura keyboard ready (xhci @ %#lx gsiv %d)\n",
               (unsigned long)XHCI_BASE, XHCI_GSIV);
        return true;
    }
    if (!hv_windows_mtp_map_guest() || exc_count != before)
        goto fail;
    exc_guard = saved;
    struct rtkit_notification_counts notifications = {0};
    rtkit_get_notification_counts(mtp.rtkit, &notifications);
    printf("mtp-handoff: phase7 notifications app=%lu debug=%lu oslog=%lu\n",
           (unsigned long)notifications.app, (unsigned long)notifications.debug,
           (unsigned long)notifications.oslog_notifications);
    printf("mtp-handoff: chip %#x ready, preserved DockChannel RX=%u, DART SID0, pool %#lx/+%#lx\n",
           (unsigned)chip_id, count, (unsigned long)(mtp_profile->mtp_stage + MTP_STAGE_SIZE),
           (unsigned long)MTP_STAGE_SIZE);
    return true;
fail:
    exc_guard = saved;
    hv_windows_mtp_stop();
    __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    printf("mtp-handoff: failed; allocations retained, fresh Aura required\n");
    return false;
}

void hv_windows_mtp_poll(void)
{
    if (!__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) || !mtp.rtkit ||
        __atomic_exchange_n(&mtp.busy, 1, __ATOMIC_ACQUIRE))
        return;
    u64 now = hv_host_counter();
    if (now >= mtp.next_poll) {
        mtp.next_poll = now + mrs(CNTFRQ_EL0) / 100;
        if (rtkit_service_quiet(mtp.rtkit, 4) < 0) {
            __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
            __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
        }
        mtp_dchid_poll(); /* read the built-in keyboard -> emulated USB keyboard */
    }
    __atomic_store_n(&mtp.busy, 0, __ATOMIC_RELEASE);
}

void hv_windows_mtp_report(void)
{
    if (__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) && hv_windows_mtp_enabled()) {
        printf("mtp-handoff: RTKit service failed; aborting guest\n");
        hv_windows_abort_guest();
    }
}
