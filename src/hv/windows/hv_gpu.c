/* SPDX-License-Identifier: MIT */
/*
 * T8132 GPU MMIO remap for the Windows guest (EXPERIMENTAL, first attempt, no hardware
 * confirmation yet). AppleAgxGpu is a closed, Apple-signed binary hardcoded to fixed SGX/gfx-asc
 * addresses (AcpiPlatform.c's NTASI_GPU_SGX_BASE/NTASI_GPU_ASC_BASE, chosen for a different Apple
 * GPU generation) -- this chip's real GPU hardware lives at a completely different physical
 * address (src/kboot_gpu_m4.c: SGX 0x300000000, gfx-asc 0x302600000). This aliases the real
 * registers into the fixed window the driver expects: a real-hardware passthrough with an address
 * translation, via hv_map_hook (the hv_xhci.c trap mechanism, but passthrough instead of full
 * emulation, the same technique sptm_virt_gpu.c's tracer already uses for read-only observation).
 *
 * NOT YET DONE: the real GPU hardware interrupts (994/993/996/995, kboot_gpu_m4.c) are not
 * forwarded to the synthetic GSIV the ACPI table would publish -- nothing in this tree forwards a
 * real AIC interrupt into a guest vintid yet (hv_windows_raise_device_irq() is only ever called
 * from software-raised/emulated events, e.g. hv_xhci.c). This first experiment is MMIO-only, to
 * see how far AppleAgxGpu gets without its interrupt ever firing before building that separately.
 */
#include "hv.h"
#include "utils.h"

#define T8132_GPU_SGX_REAL 0x300000000UL
#define T8132_GPU_ASC_REAL 0x302600000UL

/* AcpiPlatform.c's driver-ABI constants (NTASI_GPU_SGX_BASE/SIZE, NTASI_GPU_ASC_BASE/SIZE). The
 * real SGX aperture is 64 MiB; only the driver's fixed 16 MiB window is aliased. */
#define NTASI_GPU_SGX_FIXED 0x404000000UL
#define NTASI_GPU_SGX_SIZE  0x1000000UL
#define NTASI_GPU_ASC_FIXED 0x406400000UL
#define NTASI_GPU_ASC_SIZE  0x40000UL

static bool t8132_gpu_remap(u64 addr, u64 *val, bool write, int width, u64 real_base, u64 fixed_base)
{
    u64 real = real_base + (addr - fixed_base);

    if (width == 4) {
        if (write)
            __asm__ volatile("stp %0, %1, [%2]" ::"r"(val[0]), "r"(val[1]), "r"(real) : "memory");
        else
            __asm__ volatile("ldp %0, %1, [%2]" : "=r"(val[0]), "=r"(val[1]) : "r"(real) : "memory");
        return true;
    }
    switch (width) {
        case 0:
            if (write)
                write8(real, (u8)*val);
            else
                *val = read8(real);
            break;
        case 1:
            if (write)
                write16(real, (u16)*val);
            else
                *val = read16(real);
            break;
        case 2:
            if (write)
                write32(real, (u32)*val);
            else
                *val = read32(real);
            break;
        case 3:
            if (write)
                write64(real, *val);
            else
                *val = read64(real);
            break;
        default:
            printf("hv_gpu: unsupported width %d at guest %#lx\n", width, addr);
            return false;
    }
    return true;
}

static bool t8132_gpu_sgx_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    (void)ctx;
    return t8132_gpu_remap(addr, val, write, width, T8132_GPU_SGX_REAL, NTASI_GPU_SGX_FIXED);
}

static bool t8132_gpu_asc_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    (void)ctx;
    return t8132_gpu_remap(addr, val, write, width, T8132_GPU_ASC_REAL, NTASI_GPU_ASC_FIXED);
}

void hv_map_gpu_t8132(void)
{
    bool ok = true;

    if (hv_map_hook(NTASI_GPU_SGX_FIXED, t8132_gpu_sgx_hook, NTASI_GPU_SGX_SIZE) < 0) {
        printf("hv_gpu: failed to hook SGX window at %#lx\n", NTASI_GPU_SGX_FIXED);
        ok = false;
    }
    if (hv_map_hook(NTASI_GPU_ASC_FIXED, t8132_gpu_asc_hook, NTASI_GPU_ASC_SIZE) < 0) {
        printf("hv_gpu: failed to hook gfx-asc window at %#lx\n", NTASI_GPU_ASC_FIXED);
        ok = false;
    }
    printf("hv_gpu: T8132 GPU MMIO remap %s: SGX %#lx+%#lx -> %#lx, ASC %#lx+%#lx -> %#lx "
           "(no real-IRQ forwarding yet)\n",
           ok ? "armed" : "FAILED", NTASI_GPU_SGX_FIXED, NTASI_GPU_SGX_SIZE, T8132_GPU_SGX_REAL,
           NTASI_GPU_ASC_FIXED, NTASI_GPU_ASC_SIZE, T8132_GPU_ASC_REAL);
}
