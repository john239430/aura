/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef SMC_H
#define SMC_H

#include "asc.h"
#include "rtkit.h"
#include "types.h"

typedef struct smc_dev smc_dev_t;

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value);
int smc_write_u64(smc_dev_t *smc, u32 key, u64 value);
/* A one-byte "flag" key (e.g. NTAP = 1: send notifications). */
int smc_write_flag(smc_dev_t *smc, u32 key, bool value);
/* The oldest notification not taken yet (smc_poll / any command fills the queue); false when there is none. */
bool smc_next_event(smc_dev_t *smc, u32 *ev);

smc_dev_t *smc_init(void);
/* Read a key (size <= 64 bytes; 100 ms timeout); its size and type (four-cc, big endian); drain the mailbox. */
int smc_read(smc_dev_t *smc, u32 key, void *buf, u32 size);
int smc_key_info(smc_dev_t *smc, u32 key, u8 *size, u32 *type);
void smc_poll(smc_dev_t *smc);
int smc_key_by_index(smc_dev_t *smc, u32 index, u32 *key);
/* The one SMC session the proxy and hv_battery.c share; NULL if it could not be opened (smc_shared_retry). */
smc_dev_t *smc_shared(void);
void smc_shared_retry(void);

/*
 * Release the reset an ADT node's "function-reset" names through the SMC: pKW4(key, lo) is a
 * four-byte write of lo | level, pKW8(key, lo, hi) an eight-byte write of (hi << 32) | lo | level,
 * level 0 then 1, settle_ms after each. 1 when the node has no SMC function-reset, 0 once released,
 * negative on failure.
 */
int smc_adt_function_reset(const char *path, u32 settle_ms);
/* The same on the shared session (usable while it serves others), for any pKW4 property: 1 = none, 0 = done. */
int smc_adt_function_pulse(const char *path, const char *prop, u32 settle_ms);
/* Drive a pKW4 function to level 0/1 on the shared session: 1 = no such SMC function, 0 = done, < 0 = failed. */
int smc_adt_function_set(const char *path, const char *prop, u32 level);
/* The SMC key an ADT pKW4 function names (multi-touch function-afe-reset -> gP1c); 0 if it names none. */
u32 smc_adt_function_key(const char *path, const char *prop);
void smc_shutdown(smc_dev_t *smc);

#endif
