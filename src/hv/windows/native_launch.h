/* SPDX-License-Identifier: MIT */
/*
 * Standalone Windows launch (BOOT-WITHOUT-MAC.md): what proxyclient's windows.py and HV (prepare, load,
 * start) do for the native-SSD profile on J715, done by aura itself. First driven by P_WINDOWS_NATIVE_LAUNCH
 * from the Mac (the host fills the config and may pre-load the firmware image), later at power-on.
 */
#ifndef HV_NATIVE_LAUNCH_H
#define HV_NATIVE_LAUNCH_H

#include "types.h"

#define NL_MAGIC   0x4e4c4155u /* "UALN" */
#define NL_VERSION 1

#define NL_WLAN       BIT(0) /* bring the Wi-Fi/BT module up for Windows' drivers (hv_wlan.c) */
#define NL_USB_PORT2  BIT(1) /* the left-rear Type-C port as a USB2 host for the guest (j715-port2-host) */
#define NL_CPU_CLOCKS BIT(2) /* raise both CPU clusters before entry (T8132) */
#define NL_KEEP_PROXY BIT(3) /* a host is attached: keep its USB iodev and the guest's UART on it */
#define NL_DRY_RUN    BIT(4) /* stop after the layout is computed and the image is loaded (no hv_init) */

struct native_launch_cfg {
    u32 magic, version;
    u8 disk_guid[16];       /* the internal-SSD partition with Windows' disk (GPT unique GUID bytes; 0: find it) */
    u64 hv_config;          /* hv_windows_configure() flags */
    u32 flags;              /* NL_* */
    u32 e_pstate, p_pstate; /* NL_CPU_CLOCKS targets (0: 8 and 20) */
    u32 pad;
    u64 image_pa, image_size; /* nonzero: the firmware image is already in memory here */
    u64 append_offset;      /* where the loader ramdisk goes in the image */
    u64 rtc_seconds, rtc_counter; /* local wall clock and the CNTPCT it was taken at (0: none) */
    char fw_path[64];       /* on a FAT32 partition of Windows' disk, e.g. "\\AURA\\MU.FD" */
    char ramdisk_path[64];  /* e.g. "\\AURA\\LOADER.IMG" */
};

_Static_assert(sizeof(struct native_launch_cfg) == 216, "tools/native_launch_test.py packs 216 bytes");

/* Runs Windows (returns only if the launch fails before the guest starts, or when the guest exits). */
int windows_native_launch(const struct native_launch_cfg *cfg);

#endif
