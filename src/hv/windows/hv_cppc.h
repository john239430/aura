/* SPDX-License-Identifier: MIT */
#ifndef HV_CPPC_H
#define HV_CPPC_H

#include "types.h"

/* The EL2-emulated CPPC register page Mu's T8132 Cpus.asl _CPC objects point at (hv_cppc.c). */
#define HV_CPPC_BASE 0xF2C000000ULL
#define HV_CPPC_SIZE 0x4000

void hv_map_cppc_t8132(void);
/* Cycles of the calling CPU at its cluster's real clock (the emulated PMCCNTR_EL0); the timer before CPPC is up. */
u64 hv_cppc_cycles(void);
/* The P-state governor (hv_tick, boot CPU) and its input: time a core spent idle in EL2 WFI since `since`. */
void hv_cppc_governor(void);
void hv_cppc_idle_account(u64 since);

#endif
