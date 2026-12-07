/* SPDX-License-Identifier: MIT */
/*
 * Read-only FAT32 over a 512-byte-sector read callback: find a file by path (long or 8.3 names,
 * ASCII case-insensitive) and read it, contiguous cluster runs in one request. For aura's standalone
 * Windows launch (BOOT-WITHOUT-MAC.md): the firmware files live on a FAT32 partition of Windows' disk.
 * No allocation; one 512-byte scratch sector and a one-sector FAT cache in the volume struct.
 */
#ifndef FAT32_RO_H
#define FAT32_RO_H

#include "types.h"

/* Read `count` 512-byte sectors starting at absolute sector `lba` into buf; 0 on success. */
typedef int (*fat32_read_fn)(void *ctx, u64 lba, u32 count, void *buf);

struct fat32 {
    fat32_read_fn read;
    void *ctx;
    u64 fat_lba, data_lba;   /* absolute sectors */
    u32 spc;                 /* sectors per cluster */
    u32 root_clus;
    u32 nclusters;           /* data clusters: valid numbers are 2 .. nclusters + 1 */
    u32 fat_cached;          /* FAT sector in fatbuf (absolute), or ~0 */
    u8 fatbuf[512];
    u8 sec[512];
};

struct fat32_file {
    u32 clus;   /* first cluster (0 for an empty file) */
    u32 size;   /* bytes */
    bool dir;
};

/* Mount the FAT32 volume whose boot sector is at absolute sector part_lba. 0 on success. */
int fat32_open(struct fat32 *fs, fat32_read_fn read, void *ctx, u64 part_lba);

/* Look a path up ("\AURA\MU.FD", "aura/mu.fd"). 0 on success. */
int fat32_find(struct fat32 *fs, const char *path, struct fat32_file *out);

/* Read min(len, size) bytes of the file into buf; returns the bytes read or < 0. */
s64 fat32_read(struct fat32 *fs, const struct fat32_file *f, void *buf, u64 len);

#endif
