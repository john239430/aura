/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_GPU_H
#define HV_WINDOWS_GPU_H

/* Alias T8132's real SGX/gfx-asc MMIO into the fixed addresses AppleAgxGpu expects
 * (EXPERIMENTAL, see hv_gpu.c). No real-IRQ forwarding yet. */
void hv_map_gpu_t8132(void);

#endif
