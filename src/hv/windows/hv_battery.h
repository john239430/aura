/* SPDX-License-Identifier: MIT */
#ifndef HV_BATTERY_H
#define HV_BATTERY_H

#include "types.h"

/* The battery register page Mu's BAT0 / ADP1 read (hv_battery.c); free IPA next to the CPPC and vNVMe pages. */
#define HV_BATT_BASE 0xF38000000ULL
#define HV_BATT_SIZE 0x4000
#define HV_BATT_GSIV 987 /* Mu's GED (ACPI0013): Notify(BAT0/ADP1) when the status changes */

void hv_map_battery_t8132(void);
void hv_battery_tick(void);

#endif
