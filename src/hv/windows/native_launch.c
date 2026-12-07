/* SPDX-License-Identifier: MIT */
/*
 * Standalone Windows launch: see native_launch.h and BOOT-WITHOUT-MAC.md. Each step names the host code it
 * replaces (proxyclient/aura/windows.py HardwareSession, hv/__init__.py HV, natdisk.py); values are the
 * J715 native-SSD profile's (profiles/j715-loader-win-hacr-native*.json), which J713 and J604 share
 * (hv_windows_t8132_laptop).
 */
#include "native_launch.h"
#include "hv.h"
#include "hv_hostsvc.h"
#include "hv_vnvme.h"
#include "hv_wlan.h"
#include "adt.h"
#include "adt_rewrite.h"
#include "boot_options.h"
#include "fat32_ro.h"
#include "fb.h"
#include "heapblock.h"
#include "iodev.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "pmgr.h"
#include "soc.h"
#include "smc.h"
#include "spmi.h"
#include "string.h"
#include "uartproxy.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"
#include "tinf/tinf.h"

#define NL_AURA_HEAP_RESERVE (128ULL << 20) /* windows.py AURA_HEAP_RESERVE: aura's heap may grow this far */
#define NL_PROXY_HEAP        (128ULL << 20) /* windows.py PROXY_HEAP_SIZE: the host's heap; our scratch area here */
#define NL_BOOTARGS_SIZE     0x4000

/* windows.py CONFIG_MTP: the profile's MTP handoff (keyboard, trackpad) */
#define NL_CONFIG_MTP 0x0010

static const struct {
    const char *name;
    u64 base, from_top, size;
    bool optional; /* skipped, not refused, where this Mac's RAM ends below it */
} nl_reserved[] = {
    /* profiles/j715-loader-win-hacr-native.json reserved_memory */
    {"mu-boot-handoff", 0x10220000000ULL, 0, 0x404000, false},
    {"mu-uefi-workspace", 0, 0x8000000, 0x8000000, false},
    /* 16 GiB into RAM: absent on a 16 GB Mac, where Mu (Agx16Carveout.h) reserves nothing either */
    {"agx16-gpu-carveout", 0x10400000000ULL, 0, 0x40000000, true},
};

/* A reserved range this boot keeps: false for an optional one that lies past the end of RAM. */
static bool nl_reserved_kept(size_t i, u64 mem_top)
{
    u64 b = nl_reserved[i].base ? nl_reserved[i].base : mem_top - nl_reserved[i].from_top;
    return !nl_reserved[i].optional || b + nl_reserved[i].size <= mem_top;
}

#define say(...) printf("native-launch: " __VA_ARGS__)

/* ---------------------------------------------------------------- the native disk (natdisk.py) */

#define ND_SECTOR         512u
#define ND_BLOCK          4096u
#define ND_TAIL_BLOCKS    262144u /* the last GiB of the partition */
#define ND_BACKUP_SECTORS 2048u

static const u8 guid_basic_data[16] = {0xa2, 0xa0, 0xd0, 0xeb, 0xe5, 0xb9, 0x33, 0x44,
                                       0x87, 0xc0, 0x68, 0xb6, 0xb7, 0x26, 0x99, 0xc7};
static const u8 guid_esp[16] = {0x28, 0x73, 0x2a, 0xc1, 0x1f, 0xf8, 0xd2, 0x11,
                                0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b};

static u32 rd32(const u8 *p)
{
    u32 v;
    memcpy(&v, p, 4);
    return v;
}

static u64 rd64(const u8 *p)
{
    u64 v;
    memcpy(&v, p, 8);
    return v;
}

/* GPT header at head + 512 and its entries (all within head_len bytes from LBA 0); 0 when valid. */
static int gpt_check(const u8 *head, u32 head_len, u64 *alt, u64 *ent_off, u32 *n_ent, u32 *ent_size)
{
    const u8 *h = head + ND_SECTOR;
    if (memcmp(h, "EFI PART", 8))
        return -1;
    u32 hsize = rd32(h + 12), crc = rd32(h + 16);
    if (hsize < 92 || hsize > ND_SECTOR)
        return -2;
    u8 tmp[ND_SECTOR];
    memcpy(tmp, h, hsize);
    memset(tmp + 16, 0, 4);
    if (tinf_crc32(tmp, hsize) != crc)
        return -3;
    *alt = rd64(h + 32);
    u64 ent_lba = rd64(h + 72);
    *n_ent = rd32(h + 80);
    *ent_size = rd32(h + 84);
    u32 ent_crc = rd32(h + 88);
    *ent_off = ent_lba * ND_SECTOR;
    if (*ent_size < 128 || *n_ent > 1024 || *ent_off + (u64)*n_ent * *ent_size > head_len)
        return -4;
    if (tinf_crc32(head + *ent_off, *n_ent * *ent_size) != ent_crc)
        return -5;
    return 0;
}

/*
 * No partition named (an all-zero GUID, as a Stage 2 for someone else's Mac is built): find it. Read only:
 * the SSD's GPT, then the first 32 KiB of each Microsoft Basic Data partition's last GiB, where a native
 * disk keeps its own MBR and GPT (natdisk.py). Exactly one partition may hold a valid one; its unique GUID
 * is what the write fence then takes, as a configured one would be.
 */
static int nl_find_native_disk(u8 guid[16])
{
    static const u8 zero[16];
    if (memcmp(guid, zero, 16))
        return 0;
    u8 *gpt = memalign(SZ_16K, 5 * SZ_4K), *tail = memalign(SZ_16K, 8 * ND_BLOCK);
    int found = 0;
    if (!gpt || !tail || !nvme_read_blocks(1, 1, gpt, 5) || memcmp(gpt, "EFI PART", 8) ||
        rd64(gpt + 72) != 2 || rd32(gpt + 84) != 128 || rd32(gpt + 80) > 128) {
        say("cannot read the SSD's partition table\n");
        found = -1;
        goto out;
    }
    for (u32 i = 0, n = rd32(gpt + 80); i < n; i++) {
        const u8 *e = gpt + SZ_4K + i * 128;
        u64 first = rd64(e + 32), last = rd64(e + 40), alt, ent_off;
        u32 n_ent, ent_size;
        if (memcmp(e, guid_basic_data, 16) || first < 6 || last < first || last - first + 1 <= ND_TAIL_BLOCKS)
            continue;
        if (!nvme_read_blocks(1, last + 1 - ND_TAIL_BLOCKS, tail, 8) ||
            gpt_check(tail, 8 * ND_BLOCK, &alt, &ent_off, &n_ent, &ent_size))
            continue;
        say("Windows' disk is on SSD partition %u (LBAs %#lx..%#lx)\n", i, (unsigned long)first,
            (unsigned long)last);
        if (found++) {
            say("more than one partition holds a Windows disk: build the launcher with its GUID\n");
            found = -1;
            goto out;
        }
        memcpy(guid, e + 16, 16);
    }
    if (!found) {
        say("no partition on the SSD holds a Windows disk\n");
        found = -1;
    }
out:
    free(gpt);
    free(tail);
    return found < 0 ? -1 : 0;
}

/* natdisk.serve_native_disk(): the Windows disk lives on the SSD partition `guid`; its first sectors
 * (MBR, GPT, the small partitions) in the partition's last GiB, C: in the rest. */
static int nl_natdisk(const u8 cfg_guid[16])
{
    u8 guid[16];
    memcpy(guid, cfg_guid, 16);
    if (!nvme_init()) {
        say("NVMe (ANS) did not start\n");
        return -1;
    }
    if (nl_find_native_disk(guid))
        return -1;
    if (!nvme_set_write_fence(guid)) {
        say("no SSD partition with the configured GUID\n");
        return -1;
    }
    u64 lo = nvme_write_fence_lo(), hi = nvme_write_fence_hi();
    if (hi <= lo + ND_TAIL_BLOCKS) {
        say("the SSD partition is too small\n");
        return -1;
    }
    u64 t = hi - ND_TAIL_BLOCKS;
    u8 *buf = memalign(SZ_16K, 8 * ND_BLOCK);
    if (!buf || !nvme_read_blocks(1, t, buf, 8)) {
        say("cannot read the native disk's GPT\n");
        free(buf);
        return -1;
    }
    u64 alt, ent_off;
    u32 n_ent, ent_size;
    int r = gpt_check(buf, 8 * ND_BLOCK, &alt, &ent_off, &n_ent, &ent_size);
    if (r) {
        say("no valid GPT at the tail (%d): set the native disk up from the Mac first\n", r);
        free(buf);
        return -1;
    }
    /* C: = the largest Microsoft Basic Data partition */
    u64 c_first = 0, best = 0;
    for (u32 i = 0; i < n_ent; i++) {
        const u8 *e = buf + ent_off + (u64)i * ent_size;
        if (memcmp(e, guid_basic_data, 16))
            continue;
        u64 first = rd64(e + 32), last = rd64(e + 40);
        if (last >= first && last - first + 1 > best) {
            best = last - first + 1;
            c_first = first;
        }
    }
    free(buf);
    if (!c_first || c_first % 8) {
        say("no 4 KiB-aligned Basic Data partition for C:\n");
        return -1;
    }
    u64 c_sectors = (t - lo) * (ND_BLOCK / ND_SECTOR);
    u64 n = c_first + c_sectors + ND_BACKUP_SECTORS;
    u64 head_blocks = c_first * ND_SECTOR / ND_BLOCK;
    if (head_blocks + ND_BACKUP_SECTORS * ND_SECTOR / ND_BLOCK > ND_TAIL_BLOCKS || alt != n - 1) {
        say("the native disk's GPT does not match its partition (alt %#lx, expected %#lx)\n", (unsigned long)alt,
            (unsigned long)(n - 1));
        return -1;
    }
    hv_natdisk_reset();
    if (!hv_natdisk_add(0, c_first, t * ND_BLOCK, 0) || !hv_natdisk_add(c_first, c_sectors, lo * ND_BLOCK, 0) ||
        !hv_natdisk_add(n - ND_BACKUP_SECTORS, ND_BACKUP_SECTORS, (t + head_blocks) * ND_BLOCK, 0) ||
        !hv_natdisk_enable(n, HV_NATDISK_BOOT)) {
        hv_natdisk_reset();
        say("aura refused the native disk's regions\n");
        return -1;
    }
    say("native disk: %lu MiB, C: at LBA %#lx\n", (unsigned long)(n >> 11), (unsigned long)c_first);
    return 0;
}

/* ---------------------------------------------------------------- firmware files from Windows' disk */

static int nl_disk_read(void *ctx, u64 lba, u32 count, void *buf)
{
    UNUSED(ctx);
    return hv_natdisk_read(lba, count, buf) ? 0 : -1;
}

/* One firmware file into dst (at most cap bytes): read as is, or inflated when it is gzip (the Mu .fd and
 * the loader ramdisk are mostly padding: 31 MB -> 1.1 MB, 67 MB -> 0.1 MB). Returns its length or < 0. */
static s64 nl_read_file(struct fat32 *fs, const struct fat32_file *f, u8 *dst, u64 cap, u8 *scratch, u64 scap)
{
    if (f->size > scap)
        return -1;
    if (fat32_read(fs, f, scratch, f->size) != f->size)
        return -2;
    if (f->size >= 18 && scratch[0] == 0x1f && scratch[1] == 0x8b) {
        unsigned int out = cap > 0xffffffffULL ? 0xffffffffu : (unsigned int)cap, in = f->size;
        if (tinf_gzip_uncompress(dst, &out, scratch, &in) != TINF_OK)
            return -3;
        return out;
    }
    if (f->size > cap)
        return -1;
    memcpy(dst, scratch, f->size);
    return f->size;
}

/*
 * The trackpad's multitouch firmware: tools/make_tpmtfw.py's "HIDF" file (gzip allowed), named TPFW.GZ next to
 * the Mu image. Handed to EL2's MTP bring-up exactly as the Mac's host service does it (hostsvc.py
 * _load_trackpad_firmware): blob into the shared buffer, then its length and interface-byte offset. Optional:
 * without it the trackpad stays off.
 */
static void nl_load_tpfw(struct fat32 *fs, const char *fw_path, u8 *scratch, u64 scap)
{
    static char path[80];
    const char *slash = strrchr(fw_path, '\\');
    size_t dir = slash ? (size_t)(slash - fw_path) + 1 : 0;
    if (dir + sizeof("TPFW.GZ") > sizeof(path))
        return;
    memcpy(path, fw_path, dir);
    strcpy(path + dir, "TPFW.GZ");
    struct fat32_file f;
    if (fat32_find(fs, path, &f)) {
        say("no %s on that partition: the trackpad stays off\n", path);
        return;
    }
    u64 half = scap / 2;
    u8 *file = scratch + half;
    s64 len = nl_read_file(fs, &f, file, half, scratch, half);
    u32 magic, version, hdr_len, blob_len, iface_off;
    if (len < 20) {
        say("%s unreadable (%ld)\n", path, (long)len);
        return;
    }
    memcpy(&magic, file, 4);
    memcpy(&version, file + 4, 4);
    memcpy(&hdr_len, file + 8, 4);
    memcpy(&blob_len, file + 12, 4);
    memcpy(&iface_off, file + 16, 4);
    struct hostsvc_shared *hs = hv_hostsvc_shared();
    if (magic != 0x46444948u /* "HIDF" */ || version != 1 || (u64)hdr_len + blob_len != (u64)len ||
        iface_off >= blob_len) {
        say("%s is not a HIDF trackpad firmware file\n", path);
        return;
    }
    if (!hs->tpfw_buf || blob_len > hs->tpfw_cap) {
        say("%s: %u bytes do not fit EL2's buffer (%u)\n", path, blob_len, hs->tpfw_cap);
        return;
    }
    memcpy((void *)hs->tpfw_buf, file + hdr_len, blob_len);
    hs->tpfw_iface_off = iface_off;
    hs->tpfw_len = blob_len;
    say("trackpad firmware %s: %u bytes handed to the MTP bring-up\n", path, blob_len);
}

/* The first FAT32 partition (ESP or Basic Data) of Windows' disk that has both files; loads them. */
static int nl_load_files(const struct native_launch_cfg *cfg, u8 *image, u64 cap, u64 *image_len, u8 *scratch,
                         u64 scap)
{
    u8 *head = memalign(SZ_16K, 34 * ND_SECTOR);
    if (!head || !hv_natdisk_read(0, 34, head)) {
        free(head);
        return -1;
    }
    u64 alt, ent_off;
    u32 n_ent, ent_size;
    if (gpt_check(head, 34 * ND_SECTOR, &alt, &ent_off, &n_ent, &ent_size)) {
        free(head);
        say("Windows' disk has no readable GPT\n");
        return -1;
    }
    static struct fat32 fs;
    int ret = -1;
    for (u32 i = 0; i < n_ent && ret; i++) {
        const u8 *e = head + ent_off + (u64)i * ent_size;
        if (memcmp(e, guid_basic_data, 16) && memcmp(e, guid_esp, 16))
            continue;
        if (fat32_open(&fs, nl_disk_read, NULL, rd64(e + 32)))
            continue;
        struct fat32_file fw, rd;
        if (fat32_find(&fs, cfg->fw_path, &fw) || fat32_find(&fs, cfg->ramdisk_path, &rd))
            continue;
        if (cfg->append_offset > cap) {
            say("the ramdisk offset is beyond the image space\n");
            break;
        }
        memset(image, 0, cfg->append_offset);
        s64 fwl = nl_read_file(&fs, &fw, image, cfg->append_offset, scratch, scap);
        s64 rdl = fwl < 0 ? -1
                          : nl_read_file(&fs, &rd, image + cfg->append_offset, cap - cfg->append_offset, scratch,
                                         scap);
        if (fwl < 0 || rdl < 0) {
            say("reading %s / %s failed (%ld, %ld)\n", cfg->fw_path, cfg->ramdisk_path, (long)fwl, (long)rdl);
            break;
        }
        *image_len = cfg->append_offset + rdl;
        say("firmware from partition %u of Windows' disk: %s -> %ld bytes, %s -> %ld bytes\n", i + 1, cfg->fw_path,
            (long)fwl, cfg->ramdisk_path, (long)rdl);
        nl_load_tpfw(&fs, cfg->fw_path, scratch, scap);
        ret = 0;
    }
    free(head);
    return ret;
}

/* ---------------------------------------------------------------- ADT (HV.setup_adt, load_raw) */

static const char *nl_usb0_nodes[] = {
    /* HV.setup_adt: the nodes of the port the proxy used (IODEV.USB0), removed in every tested launch */
    "/arm-io/dart-usb0", "/arm-io/atc-phy0", "/arm-io/usb-drd0", "/arm-io/acio0", "/arm-io/acio-cpu0",
    "/arm-io/dart-acio0", "/arm-io/apciec0", "/arm-io/dart-apciec0", "/arm-io/apciec0-piodma",
    "/arm-io/i2c0/hpmBusManager/hpm0", "/arm-io/i2c0/hpmBusManager1/hpm0", "/arm-io/i2c3/hpmBusManager0/hpm0",
    "/arm-io/nub-spmi-a0/hpm0", "/arm-io/atc0-dpxbar", "/arm-io/atc0-dpphy", "/arm-io/atc0-dpin0",
    "/arm-io/atc0-dpin1",
};

struct nl_xform {
    int oslog_idx;
    char oslog_path[128];
};

/* Remove the __OS_LOG segment (HV.load_raw remove_oslog, /arm-io nodes and their nubs) and the proxy
 * port's display endpoint ("atc0" from display-crossbar dfp-endpoints). */
static s32 nl_xform_fn(void *ctx, const char *path, const char *name, const u8 *val, u32 len, u8 *out, u32 cap)
{
    struct nl_xform *x = ctx;
    if (strncmp(path, "/arm-io/", 8))
        return -1;
    if (!strcmp(name, "segment-names") && len < cap) {
        /* "a;b;__OS_LOG;c" */
        u32 idx = 0, o = 0, s = 0;
        int found = -1;
        for (u32 i = 0; i <= len; i++) {
            if (i == len || val[i] == ';' || val[i] == 0) {
                u32 l = i - s;
                if (l == 8 && !memcmp(val + s, "__OS_LOG", 8)) {
                    found = (int)idx;
                } else if (l) {
                    if (o)
                        out[o++] = ';';
                    memcpy(out + o, val + s, l);
                    o += l;
                }
                idx++;
                s = i + 1;
                if (i < len && val[i] == 0)
                    break;
            }
        }
        if (found < 0)
            return -1;
        out[o++] = 0;
        x->oslog_idx = found;
        strncpy(x->oslog_path, path, sizeof(x->oslog_path) - 1);
        return (s32)o;
    }
    if (!strcmp(name, "segment-ranges") && x->oslog_idx >= 0 && !strcmp(path, x->oslog_path)) {
        u32 at = (u32)x->oslog_idx * 32;
        x->oslog_idx = -1;
        if (at + 32 > len || len > cap)
            return -1;
        memcpy(out, val, at);
        memcpy(out + at, val + at + 32, len - at - 32);
        return (s32)(len - 32);
    }
    if (!strcmp(name, "dfp-endpoints") && !strncmp(path, "/arm-io/display-crossbar", 24) && len < cap) {
        /* NUL-separated names */
        u32 o = 0, removed = 0;
        for (u32 s = 0; s < len;) {
            u32 l = (u32)strnlen((const char *)val + s, len - s);
            if (l == 4 && !memcmp(val + s, "atc0", 4)) {
                removed++;
            } else {
                memcpy(out + o, val + s, l);
                out[o + l] = 0;
                o += l + 1;
            }
            s += l + 1;
        }
        return removed ? (s32)o : -1;
    }
    return -1;
}

static u64 nl_mem_size_actual(void)
{
    switch (cur_boot_args.revision) {
        case 1:
            return cur_boot_args.rv1.mem_size_actual;
        case 2:
            return cur_boot_args.rv2.mem_size_actual;
        default:
            return cur_boot_args.rv3.mem_size_actual;
    }
}

static char *nl_cmdline(struct boot_args *ba, u32 *cap)
{
    switch (ba->revision) {
        case 1:
            *cap = CMDLINE_LENGTH_RV1;
            return ba->rv1.cmdline;
        case 2:
            *cap = CMDLINE_LENGTH_RV2;
            return ba->rv2.cmdline;
        default:
            *cap = CMDLINE_LENGTH_RV3;
            return ba->rv3.cmdline;
    }
}

/* /chosen/memory-map entry (base, size), or false */
static bool nl_memmap(const char *name, u64 *base, u64 *size)
{
    int node = adt_path_offset(adt, "/chosen/memory-map");
    u64 v[2];
    if (node < 0 || adt_getprop_copy(adt, node, name, v, sizeof(v)) < 0)
        return false;
    *base = v[0];
    *size = v[1];
    return true;
}

/* ---------------------------------------------------------------- USB and CPU clocks (HV.start) */

static spmi_dev_t *nl_spmi;

static int hpm1_select(u8 reg)
{
    for (int tries = 0; tries < 2; tries++) {
        spmi_reg0_write(nl_spmi, 0x0a, reg);
        for (int i = 0; i < 200; i++) {
            u8 v = 0;
            if (spmi_ext_read(nl_spmi, 0x0a, 0x00, &v, 1) < 0)
                break;
            if (v == reg)
                return 0;
            if (v != (reg | 0x80))
                break;
            mdelay(1);
        }
        spmi_send_wakeup(nl_spmi, 0x0a);
        mdelay(20);
    }
    return -1;
}

static int hpm1_read(u8 reg, u8 *out, u32 n)
{
    return hpm1_select(reg) || spmi_ext_read(nl_spmi, 0x0a, 0x20, out, n) < 0 ? -1 : 0;
}

static int hpm1_write(u8 reg, const u8 *data, u32 n)
{
    return hpm1_select(reg) || spmi_ext_write(nl_spmi, 0x0a, 0x20, data, n) < 0 ? -1 : 0;
}

/* HV._j715_hpm1_replug: reset the left-rear port's Type-C controller so the eUSB2 repeater is reset
 * before the PHY's power-on; then back to S0. Returns STATUS or -1. */
static s64 nl_hpm1_replug(void)
{
    if (!nl_spmi && !(nl_spmi = spmi_init("/arm-io/nub-spmi-a0")))
        return -1;
    if (hpm1_write(0x08, (const u8 *)"Gaid", 4))
        return -1;
    mdelay(500);
    u8 b[4];
    for (int i = 0; i < 100; i++) {
        if (!hpm1_read(0x03, b, 4) && !memcmp(b, "APP ", 4))
            break;
        mdelay(100);
    }
    if (!hpm1_read(0x20, b, 1) && b[0] != 0) {
        u8 zero = 0;
        hpm1_write(0x09, &zero, 1);
        hpm1_write(0x08, (const u8 *)"SSPS", 4);
        for (int i = 0; i < 200; i++) {
            if (!hpm1_read(0x08, b, 4) && !rd32(b))
                break;
            mdelay(10);
        }
    }
    u32 st = 0;
    for (int i = 0; i < 30; i++) {
        if (!hpm1_read(0x1A, b, 4))
            st = rd32(b);
        if ((st & 1) && (st & BIT(5)) && (st & BIT(6)))
            break;
        mdelay(100);
    }
    return st;
}

/* HV._windows_usb_port2_host: USB2 PHY host-selected and off, pipe on DUMMY, DWC3 in reset + clamp for Mu. */
static void nl_usb_port2_host(void)
{
    int path[8];
    u64 phy, pipe;
    if (adt_path_offset_trace(adt, "/arm-io/atc-phy1", path) < 0 || adt_get_reg(adt, path, "reg", 0, &phy, NULL) ||
        adt_path_offset_trace(adt, "/arm-io/usb-drd1", path) < 0 || adt_get_reg(adt, path, "reg", 3, &pipe, NULL)) {
        say("left-rear port: ADT nodes missing; not handed over\n");
        return;
    }
    pmgr_adt_power_enable("/arm-io/atc-phy1");
    pmgr_adt_power_enable("/arm-io/dart-usb1");
    pmgr_adt_power_enable("/arm-io/usb-drd1");
    clear32(pipe + 0x1C, BIT(0));
    set32(pipe + 0x1C, BIT(4));
    write32(pipe + 0x0C, 0x22);
    write32(phy + 0x00, 4);
    set32(phy + 0x04, BIT(3));
    udelay(100);
    set32(phy + 0x04, BIT(0));
    set32(phy + 0x04, BIT(1));
    clear32(phy + 0x04, BIT(2));
    set32(phy + 0x1C, BIT(29) | BIT(30));
    u32 sig = read32(phy + 0x08);
    write32(phy + 0x08, (sig & ~0x700Fu) | (7u << 12));
    s64 st = nl_hpm1_replug();
    if (st < 0)
        say("left-rear port: hpm1 reset FAILED; high-speed resets may drop devices until a replug\n");
    else
        say("left-rear port: handed over for USB2 host; hpm1 STATUS %#lx\n", (unsigned long)st);
}

/* HV._t8132_cpu_clocks */
static void nl_cpu_clocks(u32 e_state, u32 p_state)
{
    static const struct {
        const char *name;
        u64 base;
        const char *ladder;
    } cl[2] = {{"E", 0x210E00000ULL, "voltage-states1-sram"}, {"P", 0x211E00000ULL, "voltage-states5-sram"}};
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    for (int i = 0; i < 2; i++) {
        u32 state = i ? p_state : e_state, len = 0;
        if (pmgr < 0 || !adt_getprop(adt, pmgr, cl[i].ladder, &len) || !state || state > len / 8) {
            say("%s cluster P%u outside its ladder; left alone\n", cl[i].name, state);
            continue;
        }
        u64 reg = cl[i].base + 0x20020, old = read64(reg);
        write64(reg, (old & ~0x1FULL) | BIT(25) | state);
        for (int k = 0; k < 200 && (read64(reg) & BIT(31)); k++)
            mdelay(1);
        u64 now = read64(reg);
        say("%s cluster P%lu -> P%lu%s\n", cl[i].name, (unsigned long)(old & 0x1F), (unsigned long)(now & 0x1F),
            (now & BIT(31)) ? " (busy)" : "");
    }
}

/* ---------------------------------------------------------------- the wall clock without the Mac */

/*
 * UTC seconds from the PMU's RTC: (SMC key CLKM, a 48-bit count of 1/32768 s, plus the offset macOS keeps
 * in the PMU at the ADT's pmu-main info-clock_offset, 6 bytes) >> 15 (Asahi rtc-macsmc facts). Only a
 * plausible result (2025..2040) is used.
 */
static bool nl_pmu_rtc_utc(u64 *secs)
{
    smc_dev_t *smc = smc_shared();
    int pmu = adt_path_offset(adt, "/arm-io/nub-spmi0/pmu-main");
    u32 offreg[2], reg_len = 0;
    u8 clkm[8] = {0}, off[8] = {0};
    if (!smc) {
        say("PMU RTC: no SMC session\n");
        return false;
    }
    if (pmu < 0 || ADT_GETPROP_ARRAY(adt, pmu, "info-clock_offset", offreg) < 0 || offreg[1] != 6) {
        say("PMU RTC: no pmu-main info-clock_offset of 6 bytes\n");
        return false;
    }
    /* reg is the SPMI slave address followed by more cells (24 bytes on J715): read it in place as
     * pmu_counter.c does. ADT_GETPROP into a u32 fails on the length (the 2026-12-06 Mac-free test). */
    const u32 *reg = adt_getprop(adt, pmu, "reg", &reg_len);
    if (!reg || reg_len < 4) {
        say("PMU RTC: pmu-main has no reg\n");
        return false;
    }
    u8 slave = reg[0] & 0xff;
    int e = smc_read(smc, ('C' << 24) | ('L' << 16) | ('K' << 8) | 'M', clkm, 6);
    if (e) {
        say("PMU RTC: SMC CLKM read failed (%d)\n", e);
        return false;
    }
    spmi_dev_t *spmi = spmi_init("/arm-io/nub-spmi0");
    if (!spmi) {
        say("PMU RTC: no SPMI bus /arm-io/nub-spmi0\n");
        return false;
    }
    int r = spmi_ext_read_long(spmi, slave, offreg[0], off, 6);
    spmi_shutdown(spmi);
    if (r < 0) {
        say("PMU RTC: SPMI read of %02x:%x failed (%d)\n", slave, offreg[0], r);
        return false;
    }
    u64 c, o;
    memcpy(&c, clkm, 8);
    memcpy(&o, off, 8);
    s64 sum = (s64)(((c + o) & ((1ULL << 48) - 1)) << 16) >> 16; /* sign-extend 48 bits */
    s64 t = sum >> 15;
    say("PMU RTC: CLKM %#lx + offset %#lx -> %ld s (UTC)\n", (unsigned long)c, (unsigned long)o, (long)t);
    if (t < 1735689600 || t > 2208988800LL) /* 2025-01-01 .. 2040-01-01 */
        return false;
    *secs = (u64)t;
    return true;
}

/* ---------------------------------------------------------------- stage-2 maps (HV.pt_update) */

/* Identity-map [base, base + size) minus the MCC carveouts. */
static void nl_map_ram(u64 base, u64 size)
{
    u64 end = base + size, at = base;
    while (at < end) {
        u64 next = end, skip_to = 0;
        for (size_t i = 0; i < mcc_carveout_count; i++) {
            u64 cb = mcc_carveouts[i].base, ce = cb + mcc_carveouts[i].size;
            if (ce <= at || cb >= end)
                continue;
            if (cb <= at) {
                skip_to = max(skip_to, ce);
            } else if (cb < next) {
                next = cb;
            }
        }
        if (skip_to) {
            at = skip_to;
            continue;
        }
        hv_map_hw(at, at, next - at);
        at = next;
    }
}

static void nl_map_mmio(void)
{
    int node = adt_path_offset(adt, "/arm-io");
    u32 ac = 2, sc = 2, pac = 2, len = 0;
    int root = adt_path_offset(adt, "/");
    ADT_GETPROP(adt, node, "#address-cells", &ac);
    ADT_GETPROP(adt, node, "#size-cells", &sc);
    ADT_GETPROP(adt, root, "#address-cells", &pac);
    const u32 *r = adt_getprop(adt, node, "ranges", &len);
    u32 ent = ac + pac + sc;
    u32 mapped = 0, failed = 0;
    for (u32 i = 0; r && ent && (i + 1) * ent * 4 <= len; i++) {
        const u32 *e = r + i * ent;
        u64 parent = 0, size = 0;
        /* ADT cells are little-endian words: the low word comes first (memory.c mmu_map_mmio) */
        for (u32 k = 0; k < pac && k < 2; k++)
            parent |= (u64)e[ac + k] << (32 * k);
        for (u32 k = 0; k < sc && k < 2; k++)
            size |= (u64)e[ac + pac + k] << (32 * k);
        if (!size)
            continue;
        if (hv_map_hw(parent, parent, size) < 0) {
            say("MMIO range %u %#lx+%#lx: stage-2 map FAILED\n", i, (unsigned long)parent, (unsigned long)size);
            failed++;
        } else {
            mapped++;
        }
    }
    say("MMIO: %u /arm-io ranges mapped, %u failed (cells %u/%u/%u, %u bytes)\n", mapped, failed, ac, pac, sc, len);
}

/* ---------------------------------------------------------------- the launch */

static bool overlaps(u64 a, u64 alen, u64 b, u64 blen)
{
    return a < b + blen && b < a + alen;
}

int windows_native_launch(const struct native_launch_cfg *cfg)
{
    if (!cfg || cfg->magic != NL_MAGIC || cfg->version != NL_VERSION) {
        say("bad configuration\n");
        return -1;
    }
    if (!hv_windows_t8132_laptop() && !hv_windows_t8132_desktop()) {
        say("this Mac (chip %#x, board %#x) is not an M4 MacBook Air, MacBook Pro 14, iMac or Mac mini\n", chip_id,
            board_id);
        return -1;
    }
    /* A desktop has no MTP keyboard and trackpad: no handoff; Windows takes a USB keyboard on the Type-C port. */
    u64 hv_config = cfg->hv_config;
    if (hv_windows_t8132_desktop() && (hv_config & NL_CONFIG_MTP)) {
        hv_config &= ~(u64)NL_CONFIG_MTP;
        say("no built-in keyboard and trackpad: plug a USB keyboard into the passed-through Type-C port\n");
    }
    bool keep_proxy = cfg->flags & NL_KEEP_PROXY, dry = cfg->flags & NL_DRY_RUN;

    /* layout (windows.py memory_reservation_preflight + predict_windows_layout, HV.load_raw) */
    u64 heap_base = (u64)heapblock_alloc(0);
    u64 limit = heap_base + NL_AURA_HEAP_RESERVE;
    u64 phys_base = limit + NL_PROXY_HEAP;
    u64 ram_base = phys_base & ~0xffffffffULL;
    u64 mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    u64 sepfw_src, sepfw_len, tc_src, tc_len, plog_src = 0, plog_len = 0;
    if (!nl_memmap("SEPFW", &sepfw_src, &sepfw_len) || !nl_memmap("TrustCache", &tc_src, &tc_len)) {
        say("ADT memory-map lacks SEPFW/TrustCache\n");
        return -1;
    }
    bool have_plog = nl_memmap("preoslog", &plog_src, &plog_len);
    u64 adt_cap = ALIGN_UP(cur_boot_args.devtree_size, SZ_16K);
    u64 adt_base = phys_base + (16ULL << 20);
    u64 tc_base = adt_base + adt_cap;
    u64 guest_base = ALIGN_UP(tc_base + ALIGN_UP(tc_len, SZ_16K), 0x10000);
    u64 image_cap = mem_top > guest_base ? mem_top - guest_base : 0;
    for (size_t i = 0; i < ARRAY_SIZE(nl_reserved); i++) {
        u64 b = nl_reserved[i].base ? nl_reserved[i].base : mem_top - nl_reserved[i].from_top;
        if (!nl_reserved_kept(i, mem_top)) {
            say("RAM ends at %#lx: no %s\n", (unsigned long)mem_top, nl_reserved[i].name);
            continue;
        }
        if (b > guest_base && b - guest_base < image_cap)
            image_cap = b - guest_base; /* the image must end below every reserved range */
    }
    heapblock_set_limit((void *)limit);

    /* 1. the native disk (natdisk.serve_native_disk) */
    if (nl_natdisk(cfg->disk_guid))
        return -1;

    /* 2. the firmware image: Mu + the loader ramdisk at append_offset */
    u8 *image = (u8 *)guest_base;
    u64 image_len = 0;
    if (cfg->image_pa) {
        if (cfg->image_size > image_cap)
            return -1;
        memmove(image, (void *)cfg->image_pa, cfg->image_size);
        image_len = cfg->image_size;
    } else if (nl_load_files(cfg, image, image_cap, &image_len, (u8 *)limit, NL_PROXY_HEAP)) {
        say("firmware files %s, %s not found on Windows' disk\n", cfg->fw_path, cfg->ramdisk_path);
        return -1;
    }
    u64 sepfw_off = ALIGN_UP(image_len, SZ_16K);
    u64 plog_off = sepfw_off + ALIGN_UP(sepfw_len, SZ_16K);
    u64 bootargs_off = plog_off + plog_len;
    u64 image_size = bootargs_off + NL_BOOTARGS_SIZE;
    u64 image_end = guest_base + image_size;
    if (image_size > image_cap) {
        say("image (%#lx bytes) does not fit below the reserved ranges\n", (unsigned long)image_size);
        return -1;
    }
    for (size_t i = 0; i < ARRAY_SIZE(nl_reserved); i++) {
        u64 b = nl_reserved[i].base ? nl_reserved[i].base : mem_top - nl_reserved[i].from_top;
        if (!nl_reserved_kept(i, mem_top))
            continue;
        if (b < phys_base || b + nl_reserved[i].size > mem_top ||
            overlaps(b, nl_reserved[i].size, phys_base, image_end - phys_base)) {
            say("reserved range %s does not fit the layout\n", nl_reserved[i].name);
            return -1;
        }
    }
    say("guest RAM %#lx..%#lx, ADT %#lx, image %#lx (+%#lx bytes), boot args %#lx\n", (unsigned long)phys_base,
        (unsigned long)mem_top, (unsigned long)adt_base, (unsigned long)guest_base, (unsigned long)image_len,
        (unsigned long)(guest_base + bootargs_off));
    dc_cvau_range(image, image_len);
    ic_ivau_range(image, image_len);
    if (dry) {
        say("dry run: stopping before hv_init\n");
        return 0;
    }

    /* 3. HV.init (Windows): configuration, iodevs, hv_init */
    if (cfg->flags & NL_WLAN)
        hv_wlan_set_enabled(true);
    if (hv_windows_configure(hv_config)) {
        say("Windows hypervisor configuration %#lx rejected\n", (unsigned long)hv_config);
        return -1;
    }
    for (int i = IODEV_USB0; i < IODEV_MAX; i++)
        if (!keep_proxy || i != (int)uartproxy_iodev)
            iodev_set_usage(i, 0);
    if (hv_init()) {
        say("hv_init failed\n");
        return -1;
    }
    bool mtp_ready = hv_config & NL_CONFIG_MTP;

    /* 4. the guest's ADT (HV.setup_adt, _disable_windows_usb, load_raw) */
    int uart = adt_path_offset(adt, "/arm-io/uart0");
    u32 uart_phandle = 0;
    if (uart >= 0)
        ADT_GETPROP(adt, uart, "AAPL,phandle", &uart_phandle);
    static char pname[128], pdesc[160], psoc[128];
    int prod = adt_path_offset(adt, "/product");
    const char *s;
    u32 l;
    snprintf(pname, sizeof(pname), "%s on aura hypervisor",
             (prod >= 0 && (s = adt_getprop(adt, prod, "product-name", &l))) ? s : "Mac");
    snprintf(pdesc, sizeof(pdesc), "%s on aura hypervisor",
             (prod >= 0 && (s = adt_getprop(adt, prod, "product-description", &l))) ? s : "Mac");
    snprintf(psoc, sizeof(psoc), "Virtual %s on aura hypervisor",
             (prod >= 0 && (s = adt_getprop(adt, prod, "product-soc-name", &l))) ? s : "Apple SoC");
    static u32 one = 1, mtp_off;
    mtp_off = mtp_ready ? 0 : 1;
    static u64 mm_sepfw[2], mm_tc[2], mm_dt[2], mm_ba[2], mm_plog[2], mm_kmh[2];
    mm_sepfw[0] = guest_base + sepfw_off;
    mm_sepfw[1] = sepfw_len;
    mm_tc[0] = tc_base;
    mm_tc[1] = tc_len;
    mm_dt[0] = adt_base;
    mm_dt[1] = adt_cap;
    mm_ba[0] = guest_base + bootargs_off;
    mm_ba[1] = NL_BOOTARGS_SIZE;
    mm_plog[0] = guest_base + plog_off;
    mm_plog[1] = plog_len;
    mm_kmh[0] = guest_base;
    mm_kmh[1] = 0;
    static struct adt_edit ed[64];
    u32 ne = 0;
#define EDIT(p, n, v, len) (ed[ne++] = (struct adt_edit){(p), (n), (v), (len), false})
    EDIT("/chosen", "aura,windows-cpufreq-v1", NULL, 0);
    EDIT("/chosen", "aura,windows-unified-display-v1", NULL, 0);
    EDIT("/chosen", "aura,windows-n1-v1", NULL, 0);
    /* the order HV.setup_adt adds them in (_disable_windows_usb first): the guest ADT is byte-identical */
    EDIT("/chosen", (cfg->flags & NL_USB_PORT2) ? "aura,windows-usb-port2" : "aura,windows-usb-disabled", &one, 4);
    EDIT("/chosen", "aura,windows-mtp-disabled", &mtp_off, 4);
    EDIT("/product", "product-name", pname, (u32)strlen(pname) + 1);
    EDIT("/product", "product-description", pdesc, (u32)strlen(pdesc) + 1);
    EDIT("/product", "product-soc-name", psoc, (u32)strlen(psoc) + 1);
    if (uart_phandle)
        EDIT("/defaults", "serial-device", &uart_phandle, 4);
    EDIT("/chosen/memory-map", "SEPFW", mm_sepfw, 16);
    EDIT("/chosen/memory-map", "TrustCache", mm_tc, 16);
    EDIT("/chosen/memory-map", "DeviceTree", mm_dt, 16);
    EDIT("/chosen/memory-map", "BootArgs", mm_ba, 16);
    if (have_plog)
        EDIT("/chosen/memory-map", "preoslog", mm_plog, 16);
    {
        u64 b, sz;
        if (nl_memmap("Kernel-mach_header", &b, &sz))
            EDIT("/chosen/memory-map", "Kernel-mach_header", mm_kmh, 16);
    }
    /* _disable_windows_usb: every usb-drdN / dart-usbN except the left-rear port's */
    int armio = adt_path_offset(adt, "/arm-io"), ch;
    static char removed[16][48];
    u32 nremoved = 0;
    ch = armio;
    ADT_FOREACH_CHILD(adt, ch)
    {
        const char *nm = adt_get_name(adt, ch);
        bool drd = !strncmp(nm, "usb-drd", 7) && nm[7] >= '0' && nm[7] <= '9';
        bool dart = !strncmp(nm, "dart-usb", 8) && nm[8] >= '0' && nm[8] <= '9';
        bool keep = (cfg->flags & NL_USB_PORT2) && (!strcmp(nm, "usb-drd1") || !strcmp(nm, "dart-usb1"));
        if ((drd || dart) && !keep && nremoved < ARRAY_SIZE(removed) && ne < ARRAY_SIZE(ed)) {
            snprintf(removed[nremoved], sizeof(removed[0]), "/arm-io/%s", nm);
            EDIT(removed[nremoved], NULL, NULL, 0);
            nremoved++;
        }
    }
    for (size_t i = 0; i < ARRAY_SIZE(nl_usb0_nodes) && ne < ARRAY_SIZE(ed); i++)
        EDIT(nl_usb0_nodes[i], NULL, NULL, 0);
    /* aliases that name a removed node */
    int aliases = adt_path_offset(adt, "/aliases");
    if (aliases >= 0) {
        ADT_FOREACH_PROPERTY(adt, aliases, prop)
        {
            if (!strcmp(prop->name, "name") || ne >= ARRAY_SIZE(ed))
                continue;
            const char *v = (const char *)prop->value;
            u32 vl = prop->size & 0x7fffffff;
            for (u32 k = 0; k < nremoved; k++) {
                u32 rl = (u32)strlen(removed[k]);
                if (vl > rl && !memcmp(v, removed[k], rl) && (v[rl] == 0 || v[rl] == '/' || v[rl] == ':'))
                    EDIT("/aliases", prop->name, NULL, 0);
            }
        }
    }
#undef EDIT
    static struct nl_xform xf;
    xf.oslog_idx = -1;
    u8 *scratch = (u8 *)limit; /* the host's heap region: free in a standalone launch */
    s64 adt_len = adt_rewrite(adt, cur_boot_args.devtree_size, scratch, NL_PROXY_HEAP, ed, ne, nl_xform_fn, &xf);
    if (adt_len <= 0 || (u64)adt_len > adt_cap) {
        say("guest ADT rebuild failed (%ld)\n", (long)adt_len);
        return -1;
    }

    /* 5. guest memory (HV.load_raw): ADT, TrustCache, SEPFW, preoslog, boot args */
    memcpy((void *)adt_base, scratch, adt_len);
    memset((void *)(adt_base + adt_len), 0, adt_cap - adt_len);
    memcpy((void *)tc_base, (void *)tc_src, tc_len);
    memcpy((void *)(guest_base + sepfw_off), (void *)sepfw_src, sepfw_len);
    if (have_plog && plog_len)
        memcpy((void *)(guest_base + plog_off), (void *)plog_src, plog_len);
    struct boot_args *ba = (struct boot_args *)(guest_base + bootargs_off);
    memset(ba, 0, NL_BOOTARGS_SIZE);
    memcpy(ba, &cur_boot_args, sizeof(*ba));
    ba->mem_size = mem_top - phys_base;
    ba->phys_base = phys_base;
    ba->virt_base = 0xfffffe0010000000ULL + (phys_base & (SZ_32M - 1));
    ba->devtree = (void *)(adt_base - phys_base + ba->virt_base);
    ba->top_of_kernel_data = guest_base + image_size;
    u32 ccap;
    char *cmd = nl_cmdline(ba, &ccap);
    memset(cmd, 0, ccap);
    u64 rtc_s = cfg->rtc_seconds, rtc_c = cfg->rtc_counter;
    if (!rtc_s && nl_pmu_rtc_utc(&rtc_s))
        rtc_c = mrs(CNTPCT_EL0); /* UTC: Windows should run with RealTimeIsUniversal = 1 */
    if (rtc_s)
        snprintf(cmd, ccap, "aura.rtc=%lu@%lx", (unsigned long)rtc_s, (unsigned long)rtc_c);
    dc_civac_range((void *)phys_base, image_end - phys_base);
    say("guest ADT %ld bytes (%u edits), boot args at %#lx: \"%s\"\n", (long)adt_len, ne,
        (unsigned long)(guest_base + bootargs_off), cmd);

    /* 6. stage-2: MMIO, RAM below aura and above the guest base, minus carveouts (HV.pt_update) */
    nl_map_mmio();
    nl_map_ram(ram_base, cur_boot_args.phys_base - ram_base);
    nl_map_ram(phys_base, ram_base + nl_mem_size_actual() - phys_base);
    if (keep_proxy && uart >= 0) {
        int upath[8];
        u64 ubase;
        u32 irqs[1];
        if (adt_path_offset_trace(adt, "/arm-io/uart0", upath) >= 0 && !adt_get_reg(adt, upath, "reg", 0, &ubase, NULL) &&
            ADT_GETPROP_ARRAY(adt, uart, "interrupts", irqs) > 0)
            hv_map_vuart(ubase, irqs[0], uartproxy_iodev);
    }

    /* 7. HV.start: iodevs, USB, CPU clocks, framebuffer, entry */
    for (int i = 0; i < IODEV_MAX; i++)
        if (!keep_proxy || i != (int)uartproxy_iodev)
            iodev_set_usage(i, 0);
    if (cfg->flags & NL_USB_PORT2)
        nl_usb_port2_host();
    if (cfg->flags & NL_CPU_CLOCKS)
        nl_cpu_clocks(cfg->e_pstate ? cfg->e_pstate : 8, cfg->p_pstate ? cfg->p_pstate : 20);
    fb_improve_logo();
    fb_shutdown(true);
    u64 regs[4] = {guest_base + bootargs_off, 0, 0, 0};
    if (aura_trial_enabled()) {
        /* An aura-try trial arms a watchdog until its OS feeds it; Windows has no driver for it. The trial has
         * reached its OS here (the marker is already spent, so any later boot takes the configured Stage 2). */
        wdt_disable();
        say("aura-try trial: watchdog off, Windows starts\n");
    }
    say("jumping to the firmware at %#lx\n", (unsigned long)guest_base);
    return hv_start((void *)guest_base, regs);
}
