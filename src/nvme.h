/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef NVME_H
#define NVME_H

#include "types.h"

struct sart_entry;

bool nvme_init(void);
extern bool nvme_keep_running_for_linux;
/* nvme_shutdown(): quiesce RTKit for an OS that wakes ANS as iBoot hands it over */
extern bool nvme_quiesce_for_next;
bool nvme_shutdown(void);
int nvme_cold_handoff(bool idle, bool no_probe);
/* Post-M4: how a stage that powered ANS off tells the next one to start it again. */
bool nvme_post_m4(void);
bool nvme_post_m4_passed_off(void);
int nvme_sart_entries(struct sart_entry *entries, int max, bool *off);
char *nvme_sart_var(void);
bool nvme_set_sart_var(const char *val);

bool nvme_flush(u32 nsid);
/* A command of this session failed or timed out: later ones fail until a restart. */
bool nvme_io_failed(void);
/* ANS is running for this aura (nvme_init() succeeded, not shut down) */
bool nvme_is_live(void);
/* True once an I/O queue command was lost: callers keep their read buffers. */
bool nvme_dma_uncertain(void);
bool nvme_read(u32 nsid, u64 lba, void *buffer);
#define NVME_MAX_READ_BLOCKS 256
bool nvme_read_blocks(u32 nsid, u64 lba, void *buffer, u32 count);
/* One 4 KiB block from a 4 KiB aligned buffer: only the aura-try marker is written (trial.rs) */
bool nvme_write(u32 nsid, u64 lba, const void *buffer);
/* An OS disk on the internal SSD: writes fenced to one Microsoft Basic Data partition. */
bool nvme_set_write_fence(const u8 guid[16]);
u64 nvme_write_fence_lo(void);
u64 nvme_write_fence_hi(void);
bool nvme_write_blocks(u32 nsid, u64 lba, const void *buffer, u32 count);
bool nvme_zero_blocks(u32 nsid, u64 lba, u64 count);

#endif
