/* SPDX-License-Identifier: MIT */
#ifndef HV_WLAN_H
#define HV_WLAN_H

#include "types.h"

/*
 * The Wi-Fi/Bluetooth module (Broadcom BCM4388 C2, "kos", on /arm-io/apcie port 0) handed to
 * Windows' own drivers (windows-driver/bcm4388bt and bcm4388wl). aura does only what platform
 * firmware does on a PC: it switches the module's rail on, brings the PCIe link up, assigns the
 * two functions' BARs, routes their MSIs to the port's AIC lines (published as GSIVs 986 and
 * 985), gives each function a DMA window through dart-apcie0, and serves this info page. The
 * chip itself is driven by the Windows drivers alone. Mu's DSDT (NTASI_ENABLE_AURA_WLAN) names
 * the two devices and hands each its info page, DMA window and interrupt.
 *
 * Every guest address below is fixed; the info page says what is behind them.
 */
#define HV_WLAN_INFO_BASE 0xF3C000000ULL /* read-only, 64 KiB: struct hv_wlan_info + blobs (Wi-Fi's view) */
#define HV_WLAN_INFO_SIZE 0x10000ULL
#define HV_WLAN_INFO_BT   0xF3C010000ULL /* the same page again, so the two ACPI devices claim disjoint ranges */

#define HV_WLAN_FN_WIFI 0
#define HV_WLAN_FN_BT   1

#define HV_WLAN_WIFI_DMA_IPA  0xF40000000ULL /* guest view of the function's DMA window */
#define HV_WLAN_WIFI_DMA_SIZE 0x800000ULL    /* 8 MiB */
#define HV_WLAN_WIFI_DMA_IOVA 0x10000000ULL  /* the same window as the device addresses it */
#define HV_WLAN_BT_DMA_IPA    0xF42000000ULL
#define HV_WLAN_BT_DMA_SIZE   0x400000ULL /* 4 MiB; the BT DMA engine is 32-bit, hence IOVAs < 4 GiB */
#define HV_WLAN_BT_DMA_IOVA   0x20000000ULL

#define HV_WLAN_GSIV_WIFI 986 /* port 0 MSI vector 0 (AIC msi-vector-offset + 0) */
#define HV_WLAN_GSIV_BT   985 /* port 0 MSI vector 1 */

#define HV_WLAN_INFO_MAGIC   0x4e494c57 /* "WLIN" */
#define HV_WLAN_INFO_VERSION 1

/* flags */
#define HV_WLAN_RAIL_ON BIT(0)
#define HV_WLAN_LINK_UP BIT(1)
#define HV_WLAN_WIFI_OK BIT(2) /* function 0 set up: BARs, MSI, DMA window */
#define HV_WLAN_BT_OK   BIT(3) /* function 1 set up */

/* blob indexes */
#define HV_WLAN_BLOB_BT_CAL_BF 0 /* ADT bluetooth-taurus-calibration-bf (BCM4388 sends this one) */
#define HV_WLAN_BLOB_BT_CAL    1 /* ADT bluetooth-taurus-calibration */
#define HV_WLAN_BLOB_WIFI_CAL  2 /* ADT wifi-calibration-msf */
#define HV_WLAN_BLOBS          4

struct hv_wlan_fn {
    u32 id;           /* config 0x00: vendor | device << 16 */
    u32 class_rev;    /* config 0x08 */
    u64 cfg;          /* physical address of the function's 4 KiB of ECAM config space */
    u64 bar[6];       /* physical address of each BAR (0: none); a 64-bit BAR uses its even index */
    u64 bar_size[6];
    u64 dma_ipa;      /* the DMA window, as the guest sees it ... */
    u64 dma_size;
    u64 dma_iova;     /* ... and as the device addresses it */
    u32 gsiv;         /* edge interrupt: the function's MSI */
    u32 msi_vector;
    u32 sid;          /* dart-apcie0 stream */
    u32 rsvd;
}; /* 152 bytes */

struct hv_wlan_info {
    u32 magic;
    u32 version;
    u32 flags;
    u32 link; /* root port PCIe link status register (upper half of LNKCTL) */
    struct hv_wlan_fn fn[2];
    u8 wifi_mac[8];          /* ADT /arm-io/wlan local-mac-address, display order */
    u8 bt_addr[8];           /* ADT /arm-io/bluetooth local-mac-address, display order */
    char module_instance[16]; /* ADT /arm-io/wlan module-instance ("kos") */
    char antenna_sku[8];      /* ADT /arm-io/wlan wifi-antenna-sku-info as text ("X0") */
    u32 blob_off[HV_WLAN_BLOBS]; /* from the start of the page */
    u32 blob_len[HV_WLAN_BLOBS];
};

void hv_wlan_set_enabled(bool on); /* P_WLAN_ENABLE: off by default */
bool hv_wlan_is_enabled(void);
void hv_wlan_set_functions(bool wifi, bool bt);
void hv_map_wlan_t8132(void);

#endif
