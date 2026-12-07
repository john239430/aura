/* SPDX-License-Identifier: MIT */
/* Read-only FAT32: see fat32_ro.h. Layout facts: Microsoft's FAT specification (BPB, FAT32 entries,
 * long-name directory entries). */

#include "fat32_ro.h"
#include "string.h"

#define FAT_EOC   0x0FFFFFF8u
#define FAT_MASK  0x0FFFFFFFu
#define ATTR_LFN  0x0F
#define ATTR_DIR  0x10
#define ATTR_VOL  0x08
#define MAX_RUN_SECTORS 8192u /* 4 MiB per read request */

static u16 le16(const u8 *p)
{
    return p[0] | (p[1] << 8);
}

static u32 le32(const u8 *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((u32)p[3] << 24);
}

int fat32_open(struct fat32 *fs, fat32_read_fn read, void *ctx, u64 part_lba)
{
    memset(fs, 0, sizeof(*fs));
    fs->read = read;
    fs->ctx = ctx;
    fs->fat_cached = ~0u;
    if (read(ctx, part_lba, 1, fs->sec))
        return -1;
    const u8 *b = fs->sec;
    u32 bps = le16(b + 11), spc = b[13], rsvd = le16(b + 14), nfats = b[16];
    u32 root_entries = le16(b + 17), total16 = le16(b + 19), fat16sz = le16(b + 22);
    u32 total32 = le32(b + 32), fatsz = le32(b + 36), root_clus = le32(b + 44);
    if (b[510] != 0x55 || b[511] != 0xAA || bps != 512 || !spc || (spc & (spc - 1)) || !rsvd || !nfats ||
        root_entries || fat16sz || !fatsz || root_clus < 2)
        return -2; /* not FAT32 with 512-byte sectors */
    u32 total = total16 ? total16 : total32;
    u64 meta = (u64)rsvd + (u64)nfats * fatsz;
    if (total <= meta)
        return -3;
    fs->spc = spc;
    fs->fat_lba = part_lba + rsvd;
    fs->data_lba = part_lba + meta;
    fs->nclusters = (u32)((total - meta) / spc);
    fs->root_clus = root_clus;
    if (fs->nclusters < 65525 || root_clus > fs->nclusters + 1)
        return -4;
    return 0;
}

/* Next cluster in the chain, or 0 at its end / on any inconsistency. */
static u32 fat_next(struct fat32 *fs, u32 clus)
{
    if (clus < 2 || clus > fs->nclusters + 1)
        return 0;
    u32 sector = (u32)(fs->fat_lba + (u64)clus * 4 / 512);
    if (sector != fs->fat_cached) {
        if (fs->read(fs->ctx, sector, 1, fs->fatbuf))
            return 0;
        fs->fat_cached = sector;
    }
    u32 next = le32(fs->fatbuf + (clus * 4) % 512) & FAT_MASK;
    if (next >= FAT_EOC || next < 2 || next > fs->nclusters + 1)
        return 0;
    return next;
}

static u64 clus_lba(struct fat32 *fs, u32 clus)
{
    return fs->data_lba + (u64)(clus - 2) * fs->spc;
}

static char up(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
}

/* One path component against a long name (ASCII, case-insensitive). */
static bool name_eq(const char *comp, u32 clen, const char *name)
{
    u32 i = 0;
    for (; i < clen && name[i]; i++)
        if (up(comp[i]) != up(name[i]))
            return false;
    return i == clen && !name[i];
}

/* The 8.3 entry as "NAME.EXT" */
static void short_name(const u8 *e, char *out)
{
    u32 n = 0;
    for (u32 i = 0; i < 8 && e[i] != ' '; i++)
        out[n++] = (char)(i == 0 && e[0] == 0x05 ? 0xE5 : e[i]);
    if (e[8] != ' ') {
        out[n++] = '.';
        for (u32 i = 8; i < 11 && e[i] != ' '; i++)
            out[n++] = (char)e[i];
    }
    out[n] = 0;
}

static u8 lfn_sum(const u8 *e)
{
    u8 s = 0;
    for (u32 i = 0; i < 11; i++)
        s = (u8)(((s & 1) << 7) + (s >> 1) + e[i]);
    return s;
}

/* Find comp in the directory starting at dclus. */
static int dir_find(struct fat32 *fs, u32 dclus, const char *comp, u32 clen, struct fat32_file *out)
{
    char lfn[256];
    u8 lfn_chk = 0, lfn_seq = 0;
    bool lfn_ok = false;
    for (u32 guard = 0; dclus && guard < 65536; guard++, dclus = fat_next(fs, dclus)) {
        for (u32 s = 0; s < fs->spc; s++) {
            if (fs->read(fs->ctx, clus_lba(fs, dclus) + s, 1, fs->sec))
                return -1;
            for (u32 off = 0; off < 512; off += 32) {
                const u8 *e = fs->sec + off;
                if (e[0] == 0x00)
                    return -2; /* end of directory */
                if (e[0] == 0xE5) {
                    lfn_ok = false;
                    continue;
                }
                if ((e[11] & 0x3F) == ATTR_LFN) {
                    u8 ord = e[0] & 0x1F;
                    if (e[0] & 0x40) { /* the last (first stored) piece */
                        memset(lfn, 0, sizeof(lfn));
                        lfn_seq = ord;
                        lfn_chk = e[13];
                        lfn_ok = ord >= 1 && ord <= 20;
                    } else if (!lfn_ok || ord != lfn_seq - 1 || e[13] != lfn_chk) {
                        lfn_ok = false;
                        continue;
                    }
                    lfn_seq = ord;
                    static const u8 pos[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
                    for (u32 k = 0; k < 13; k++) {
                        u16 ch = le16(e + pos[k]);
                        u32 at = (ord - 1) * 13 + k;
                        if (at < sizeof(lfn) - 1 && ch != 0xFFFF)
                            lfn[at] = (char)(ch && ch < 0x80 ? ch : (ch ? '?' : 0));
                    }
                    continue;
                }
                bool have_lfn = lfn_ok && lfn_seq == 1 && lfn_chk == lfn_sum(e);
                lfn_ok = false;
                if (e[11] & ATTR_VOL)
                    continue;
                char sn[13];
                short_name(e, sn);
                if ((have_lfn && name_eq(comp, clen, lfn)) || name_eq(comp, clen, sn)) {
                    out->clus = ((u32)le16(e + 20) << 16) | le16(e + 26);
                    out->size = le32(e + 28);
                    out->dir = (e[11] & ATTR_DIR) != 0;
                    return 0;
                }
            }
        }
    }
    return -2;
}

int fat32_find(struct fat32 *fs, const char *path, struct fat32_file *out)
{
    struct fat32_file cur = {fs->root_clus, 0, true};
    const char *p = path;
    while (*p) {
        while (*p == '\\' || *p == '/')
            p++;
        if (!*p)
            break;
        const char *q = p;
        while (*q && *q != '\\' && *q != '/')
            q++;
        if (!cur.dir)
            return -3;
        u32 dclus = cur.clus ? cur.clus : fs->root_clus; /* ".." to the root has cluster 0 */
        if (dir_find(fs, dclus, p, (u32)(q - p), &cur))
            return -2;
        p = q;
    }
    *out = cur;
    return 0;
}

s64 fat32_read(struct fat32 *fs, const struct fat32_file *f, void *buf, u64 len)
{
    if (f->dir)
        return -1;
    u64 want = len < f->size ? len : f->size, done = 0;
    u32 clus = f->clus;
    u64 cbytes = (u64)fs->spc * 512;
    while (done < want) {
        if (clus < 2)
            return -2; /* chain ended before the file did */
        /* a run of consecutive clusters, read in one request */
        u32 first = clus, n = 1;
        u64 run_bytes = cbytes;
        while (done + run_bytes < want && n * fs->spc < MAX_RUN_SECTORS) {
            u32 next = fat_next(fs, clus);
            if (next != clus + 1) {
                clus = next;
                goto have_run;
            }
            clus = next;
            n++;
            run_bytes += cbytes;
        }
        clus = fat_next(fs, clus);
    have_run:;
        u64 take = want - done < run_bytes ? want - done : run_bytes;
        u32 full = (u32)(take / 512), tail = (u32)(take % 512);
        if (full && fs->read(fs->ctx, clus_lba(fs, first), full, (u8 *)buf + done))
            return -3;
        if (tail) {
            if (fs->read(fs->ctx, clus_lba(fs, first) + full, 1, fs->sec))
                return -3;
            memcpy((u8 *)buf + done + (u64)full * 512, fs->sec, tail);
        }
        done += take;
    }
    return (s64)done;
}
