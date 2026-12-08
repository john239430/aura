/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_XHCI_H
#define HV_WINDOWS_XHCI_H

#include "types.h"

/* Register an emulated single-port xHCI host controller presenting a USB-HID
 * keyboard to the Windows guest. MMIO window is XHCI_MMIO_SIZE at `base`;
 * `irq` is the (renumbered) GSIV it asserts via aic_set_sw. */
void hv_map_xhci(u64 base, int irq);

/* Queue an 8-byte HID boot-keyboard report to the emulated keyboard and deliver
 * it to the guest; called by the DockChannel/MTP keyboard reader. */
void hv_xhci_key_report(const u8 report[8]);

/* Queue a 4-byte HID mouse report {buttons, dx, dy, wheel} to the emulated mouse and deliver it to the guest. */
void hv_xhci_mouse_report(const u8 report[4]);

/* The trackpad as a Windows Precision Touchpad (port 2's device also carries the mouse collection above):
 * hv_xhci_ptp_active() once Windows has selected touchpad mode; then frames go through hv_xhci_ptp_report()
 * with X in 0..HV_PTP_LOG_X and Y in 0..HV_PTP_LOG_Y (top-left origin), at most HV_PTP_MAX_CONTACTS contacts,
 * each kept under one id while it touches and reported once more with tip = 0 when it lifts. */
#define HV_PTP_MAX_CONTACTS 5
#define HV_PTP_LOG_X 12400
#define HV_PTP_LOG_Y 7600
struct ptp_contact {
    u8 id;
    bool tip, confidence;
    u16 x, y;
};
bool hv_xhci_ptp_active(void);
/* The touchpad's physical size in its report descriptor, in 0.01 inch (the J715's 514 x 315 until set). Only
 * before Windows reads the descriptor: false afterwards, or for a size the descriptor cannot carry. */
bool hv_xhci_ptp_set_size(u16 x_hundredths_inch, u16 y_hundredths_inch);
bool hv_xhci_ptp_surface(void); /* selective reporting: contacts wanted */
bool hv_xhci_ptp_button(void);  /* selective reporting: the click wanted */
void hv_xhci_ptp_report(const struct ptp_contact *c, u32 n, bool button);

/* Periodic work (flushing the disks' write-back caches); called from hv_tick() under the big HV lock. */
struct exc_info;
void hv_xhci_tick(struct exc_info *ctx);
/* Serve host disk `idx`'s bytes [off, off + blocks * 4 KiB) from internal-SSD LBAs [lba0, lba0 + blocks)
 * (inside nvme.c's write fence); the rest of the disk stays on the Mac. */
bool hv_xhci_set_ans_disk(u32 idx, u64 lba0, u64 blocks, u64 off);

/* Firmware-phase disk for the UEFI loader: an SMCCC vendor-hypervisor HVC (x0 = 0xC600A000 + n) that reads and
 * writes host disk 0.  hv_pvblk_owns() only recognises the function id (cheap, safe without the HV lock); the
 * handler does host RPCs and must run under the HV lock. */
bool hv_pvblk_owns(u64 fn);
bool hv_pvblk_hvc(struct exc_info *ctx);

#endif
