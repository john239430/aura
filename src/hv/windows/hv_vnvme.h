/* SPDX-License-Identifier: MIT */
#ifndef HV_VNVME_H
#define HV_VNVME_H

#include "types.h"

/*
 * The synthetic PCI NVMe controller (hv_vnvme.c) and the 512-byte-sector "native disk" behind it, for
 * Windows on the J715 booting from the internal SSD as an ordinary internal disk. Mu publishes the
 * matching MCFG and PNP0A08 host bridge when built with NTASI_ENABLE_VNVME (GenericBoardPkg DSDT).
 */
#define HV_VNVME_ECAM_BASE 0xF30000000ULL /* bus 0 only */
#define HV_VNVME_ECAM_SIZE 0x100000ULL
#define HV_VNVME_BAR_BASE  0xF34000000ULL /* BAR0, 16 KiB; the host bridge's only memory window */
#define HV_VNVME_GSIV      988            /* INTA#: no physical line (980..988 are free on T8132; 990 is sgx's) */

/* The native disk: regions of 512-byte LBAs on the SSD (fenced) or in EL2 RAM, set up by the host. */
void hv_natdisk_reset(void);
bool hv_natdisk_add(u64 first, u64 count, u64 ssd_byte, u64 ram_pa);
bool hv_natdisk_read(u64 lba, u64 count, void *buf); /* 512-byte sectors of the native disk, for aura itself */
#define HV_NATDISK_BOOT 1 /* hv_natdisk_enable flag: the boot disk (replaces host disk 0, serves the PV disk) */
bool hv_natdisk_enable(u64 sectors, u64 flags);
bool hv_natdisk_active(void);
bool hv_natdisk_is_boot(void);
u64 hv_natdisk_sectors(void);
/* The firmware-phase PV disk calls 0 INFO .. 3 FLUSH (hv_xhci.c), served from the native disk. */
bool hv_natdisk_pv(u32 fn, u64 *regs);

void hv_map_vnvme(void);
void hv_vnvme_tick(void);

#endif
