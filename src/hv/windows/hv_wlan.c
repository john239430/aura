/* SPDX-License-Identifier: MIT */
/*
 * Platform-firmware duty for the J715's Wi-Fi/Bluetooth module (BCM4388 C2 on /arm-io/apcie port 0)
 * so Windows' own drivers can drive it; see hv_wlan.h for the contract.
 *
 * Sequence (facts: Linux pcie-apple.c for the port, GPL, facts only; aura pcie_fdt.c for the radio
 * rail; tools/wl_probe.py runs the same steps from the proxy):
 *   1. rail on: SMC key gP13 <- 0x800001 (the ADT's /amfm/function-reg_on pKW4 template | 1)
 *   2. aura's pcie_init(): controller power, PHY, port to RUN
 *   3. PERST# (gpio0, the bridge's function-perst pin, active low) cycled with the port's PERST bit,
 *      100 ms, port READY, clock gating, interrupts masked, MSI doorbell + map, LTSSM start, link up
 *   4. bus 1: both functions' BARs from the bottom of the 32-bit window, the root port's window,
 *      MSI (vector = function number) to the port doorbell, memory + bus master, INTx off,
 *      RID2SID: function 0 -> SID 0, function 1 -> SID 2 (the entries keep 4 SID bits: 16/18 read back
 *      as 0/2, and DMA from streams the DART had not set up completer-aborted, 2026-12-06)
 *   5. dart-apcie0: each SID translates its DMA window (IOVA below 4 GiB) onto EL2 memory that the
 *      guest also sees, at a fixed IPA
 *   6. the info page, and stage-2 mappings for the BARs and the functions' config space
 */
#include "hv.h"
#include "hv_wlan.h"
#include "adt.h"
#include "dart.h"
#include "malloc.h"
#include "memory.h"
#include "nvme.h"
#include "pcie.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define KEY(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

/* Port registers, t602x layout (apcie,t8132 is t8122-compatible) */
#define PORT_LTSSMCTL    0x080
#define PORT_INTSTAT     0x100
#define PORT_INTMSK      0x104
#define PORT_MSICFG      0x124
#define PORT_MSIADDR     0x16c
#define PORT_MSIADDR_HI  0x170
#define PORT_LINKSTS     0x208
#define PORT_LINKCMDSTS  0x210
#define PORT_APPCLK      0x800
#define PORT_APPCLK_CGDIS BIT(8)
#define PORT_STATUS      0x804
#define PORT_PERST       0x82c
#define PORT_RID2SID(i)  (0x3000 + 4 * (i))
#define PORT_MSIMAP(i)   (0x3800 + 4 * (i))
#define PHY_LANE_CFG_REFCLKCGEN (BIT(30) | BIT(31))

#define MSI_DOORBELL 0xfffff000

#define APCIE_SHARED_REGS 7

#define DART_T8110_TCR(sid) (0x1000 + 4 * (sid))
#define DART_TCR_TRANSLATE  BIT(0)
#define DART_TCR_BYPASS_DAPF BIT(2)

static struct hv_wlan_info *info;
static bool wlan_done, wlan_enabled;
static bool wlan_fn_off[2]; /* P_WLAN_ENABLE bits 2/1: leave Wi-Fi / Bluetooth unpublished (ACPI _STA 0) */

void hv_wlan_set_enabled(bool on)
{
    wlan_enabled = on;
}

void hv_wlan_set_functions(bool wifi, bool bt)
{
    wlan_fn_off[0] = !wifi;
    wlan_fn_off[1] = !bt;
}

bool hv_wlan_is_enabled(void)
{
    return wlan_enabled;
}
static u64 ecam, port, phy, gpio0;
static u32 perst_pin;
static u64 win32_bus = 0x80000000, win32_cpu = 0xB80000000, win32_size = 0x40000000;

static const u8 fn_sid[2] = {0, 2};
static const u64 fn_dma_ipa[2] = {HV_WLAN_WIFI_DMA_IPA, HV_WLAN_BT_DMA_IPA};
static const u64 fn_dma_size[2] = {HV_WLAN_WIFI_DMA_SIZE, HV_WLAN_BT_DMA_SIZE};
static const u64 fn_dma_iova[2] = {HV_WLAN_WIFI_DMA_IOVA, HV_WLAN_BT_DMA_IOVA};
static const u32 fn_gsiv[2] = {HV_WLAN_GSIV_WIFI, HV_WLAN_GSIV_BT};

static u64 cfg_addr(u32 bus, u32 fn, u32 off)
{
    return ecam + ((u64)bus << 20) + ((u64)fn << 12) + off;
}

static u32 cr(u32 bus, u32 fn, u32 off)
{
    return read32(cfg_addr(bus, fn, off & ~3));
}

static void cw(u32 bus, u32 fn, u32 off, u32 val)
{
    write32(cfg_addr(bus, fn, off & ~3), val);
}

static void gpio_out(u32 pin, bool val)
{
    u64 reg = gpio0 + 4 * pin;
    /* Linux pinctrl-apple-gpio direction_output: clear DATA, MODE, PERIPH, INPUT_ENABLE; MODE = output */
    u32 r = read32(reg) & ~(BIT(0) | GENMASK(3, 1) | GENMASK(6, 5) | BIT(9));
    write32(reg, r | FIELD_PREP(GENMASK(3, 1), 1) | (val ? 1 : 0));
}

static const void *adt_prop(const char *path, const char *name, u32 *len)
{
    int node = adt_path_offset(adt, path);
    return node < 0 ? NULL : adt_getprop(adt, node, name, len);
}

static u32 adt_u32(const char *path, const char *name, u32 dflt)
{
    u32 len, v;
    const void *p = adt_prop(path, name, &len);
    if (!p || len < 4)
        return dflt;
    memcpy(&v, p, 4);
    return v;
}

/* The facts that need no hardware: addresses, names, calibration blobs. */
static void wlan_info_adt(void)
{
    u32 len;
    const void *p;
    u32 next = ALIGN_UP(sizeof(*info), 64);

    if ((p = adt_prop("/arm-io/wlan", "local-mac-address", &len)) && len >= 6)
        memcpy(info->wifi_mac, p, 6);
    if ((p = adt_prop("/arm-io/bluetooth", "local-mac-address", &len)) && len >= 6)
        memcpy(info->bt_addr, p, 6);
    if ((p = adt_prop("/arm-io/wlan", "module-instance", &len)) && len)
        memcpy(info->module_instance, p, min(len, (u32)sizeof(info->module_instance) - 1));
    if ((p = adt_prop("/arm-io/wlan", "wifi-antenna-sku-info", &len)) && len >= 8) {
        u32 v;
        memcpy(&v, (const u8 *)p + 4, 4); /* e.g. 0x3058 = "X0" */
        info->antenna_sku[0] = v & 0xff;
        info->antenna_sku[1] = (v >> 8) & 0xff;
    }
    static const struct {
        const char *path, *name;
        int idx;
    } blobs[] = {
        {"/arm-io/bluetooth", "bluetooth-taurus-calibration-bf", HV_WLAN_BLOB_BT_CAL_BF},
        {"/arm-io/bluetooth", "bluetooth-taurus-calibration", HV_WLAN_BLOB_BT_CAL},
        {"/arm-io/wlan", "wifi-calibration-msf", HV_WLAN_BLOB_WIFI_CAL},
    };
    for (size_t i = 0; i < ARRAY_SIZE(blobs); i++) {
        p = adt_prop(blobs[i].path, blobs[i].name, &len);
        if (!p || !len || next + len > HV_WLAN_INFO_SIZE) {
            printf("wlan: ADT %s %s: %s\n", blobs[i].path, blobs[i].name, p ? "too large" : "missing");
            continue;
        }
        memcpy((u8 *)info + next, p, len);
        info->blob_off[blobs[i].idx] = next;
        info->blob_len[blobs[i].idx] = len;
        next = ALIGN_UP(next + len, 64);
    }
}

static int wlan_adt_regs(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/apcie", path);
    u32 len;

    if (node < 0 || adt_get_reg(adt, path, "reg", 0, &ecam, NULL) ||
        adt_get_reg(adt, path, "reg", APCIE_SHARED_REGS, &port, NULL) ||
        adt_get_reg(adt, path, "reg", APCIE_SHARED_REGS + 2, &phy, NULL)) {
        printf("wlan: /arm-io/apcie registers missing\n");
        return -1;
    }
    int gpath[8];
    if (adt_path_offset_trace(adt, "/arm-io/gpio0", gpath) < 0 ||
        adt_get_reg(adt, gpath, "reg", 0, &gpio0, NULL)) {
        printf("wlan: /arm-io/gpio0 missing\n");
        return -1;
    }
    const u32 *perst = adt_prop("/arm-io/apcie/pci-bridge0", "function-perst", &len);
    if (!perst || len < 12) {
        printf("wlan: pci-bridge0 has no function-perst\n");
        return -1;
    }
    perst_pin = perst[2];
    /* ranges: <phys.hi low32 high32> <parent u64> <size u64> per entry, 28 bytes */
    const u8 *r = adt_getprop(adt, node, "ranges", &len);
    for (u32 off = 0; r && off + 28 <= len; off += 28) {
        u32 hi, lo, mid;
        u64 parent, size;
        memcpy(&hi, r + off, 4);
        memcpy(&lo, r + off + 4, 4);
        memcpy(&mid, r + off + 8, 4);
        memcpy(&parent, r + off + 12, 8);
        memcpy(&size, r + off + 20, 8);
        if (((hi >> 24) & 3) == 2 && !(hi & BIT(30))) { /* 32-bit, non-prefetchable memory */
            win32_bus = ((u64)mid << 32) | lo;
            win32_cpu = parent;
            win32_size = size;
        }
    }
    printf("wlan: ECAM %#lx port0 %#lx phy0 %#lx gpio0 %#lx PERST# pin %u; window bus %#lx -> %#lx (%lu MiB)\n",
           ecam, port, phy, gpio0, perst_pin, win32_bus, win32_cpu, win32_size >> 20);
    return 0;
}

static int wlan_rail_on(void)
{
    smc_dev_t *smc = smc_shared();
    if (!smc) {
        printf("wlan: no SMC session, cannot switch the radio rail on\n");
        return -1;
    }
    int ret = smc_write_u32(smc, KEY('g', 'P', '1', '3'), BIT(23) | 1);
    if (ret) {
        printf("wlan: SMC refused gP13 (%d)\n", ret);
        return -1;
    }
    info->flags |= HV_WLAN_RAIL_ON;
    mdelay(100); /* PCIe T_PVPERL: power stable at least 100 ms before PERST# is released */
    return 0;
}

static int wlan_link(void)
{
    /*
     * On T8132 a pcie_init() while ANS runs takes a synchronous external abort (nvme.c, aura#406), and
     * aura hung in hv_init this way (session 106, 2026-12-06 09:28). nvme_init() initializes the
     * controller before it starts ANS and hv_init() keeps it when Wi-Fi is enabled, so here it is
     * either still up (pcie_init() returns at once) or ANS is not running.
     */
    if (!pcie_is_initialized() && nvme_is_live()) {
        printf("wlan: PCIe is down and ANS is live: not re-initializing PCIe under ANS; no Wi-Fi/BT\n");
        return -1;
    }
    if (pcie_init()) {
        printf("wlan: pcie_init failed\n");
        return -1;
    }
    gpio_out(perst_pin, 0); /* assert PERST# */
    mdelay(10);
    clear32(port + PORT_PERST, 1);
    udelay(1000);
    set32(port + PORT_PERST, 1);
    gpio_out(perst_pin, 1); /* release PERST# */
    mdelay(100);
    if (poll32(port + PORT_STATUS, 1, 1, 250000)) {
        printf("wlan: port 0 not READY after PERST#\n");
        return -1;
    }
    set32(phy, PHY_LANE_CFG_REFCLKCGEN);
    clear32(port + PORT_APPCLK, PORT_APPCLK_CGDIS);
    write32(port + PORT_INTMSK, 0xffffffff);
    write32(port + PORT_INTSTAT, 0xffffffff);
    write32(port + PORT_LINKCMDSTS, 0xffffffff);
    write32(port + PORT_MSIADDR, MSI_DOORBELL);
    write32(port + PORT_MSIADDR_HI, 0);
    for (int i = 0; i < 32; i++)
        write32(port + PORT_MSIMAP(i), BIT(31) | i);
    write32(port + PORT_MSICFG, 1);
    for (int i = 0; i < 16; i++)
        write32(port + PORT_RID2SID(i), 0);
    write32(port + PORT_LTSSMCTL, 1);
    if (poll32(port + PORT_LINKSTS, 1, 1, 1000000)) {
        printf("wlan: link did not come up (LINKSTS %#x INTSTAT %#x)\n", read32(port + PORT_LINKSTS),
               read32(port + PORT_INTSTAT));
        return -1;
    }
    /* root port: primary 0, secondary 1, subordinate 1 */
    cw(0, 0, 0x18, (cr(0, 0, 0x18) & 0xff000000) | (1 << 16) | (1 << 8));
    for (u32 cap = cr(0, 0, 0x34) & 0xfc; cap; cap = (cr(0, 0, cap) >> 8) & 0xfc) {
        if ((cr(0, 0, cap) & 0xff) == 0x10) {
            info->link = cr(0, 0, cap + 0x10) >> 16;
            break;
        }
    }
    info->flags |= HV_WLAN_LINK_UP;
    printf("wlan: link up, status %#x (gen %u x%u)\n", info->link, info->link & 0xf, (info->link >> 4) & 0x3f);
    return 0;
}

static u32 find_cap(u32 fn, u32 id)
{
    for (u32 cap = cr(1, fn, 0x34) & 0xfc; cap; cap = (cr(1, fn, cap) >> 8) & 0xfc)
        if ((cr(1, fn, cap) & 0xff) == id)
            return cap;
    return 0;
}

struct bar_req {
    u64 size;
    u32 fn, idx;
    bool is64;
};

/* Size every BAR of the present functions and lay them out from the bottom of the window, largest first. */
static int wlan_bars(bool present[2])
{
    struct bar_req req[12];
    int n = 0;

    for (u32 fn = 0; fn < 2; fn++) {
        if (!present[fn])
            continue;
        for (u32 i = 0; i < 6;) {
            u32 off = 0x10 + 4 * i;
            u32 val = cr(1, fn, off);
            cw(1, fn, off, 0xffffffff);
            u32 lo = cr(1, fn, off);
            cw(1, fn, off, val);
            if (!lo) {
                i++;
                continue;
            }
            bool is64 = (lo & 7) == 4;
            u64 mask = lo & ~0xfULL;
            if (is64) {
                u32 vh = cr(1, fn, off + 4);
                cw(1, fn, off + 4, 0xffffffff);
                mask |= (u64)cr(1, fn, off + 4) << 32;
                cw(1, fn, off + 4, vh);
            } else {
                mask |= 0xffffffff00000000ULL;
            }
            u64 size = ~mask + 1;
            if (n < (int)ARRAY_SIZE(req) && size)
                req[n++] = (struct bar_req){size, fn, i, is64};
            i += is64 ? 2 : 1;
        }
    }
    /* largest first keeps every BAR naturally aligned without holes */
    for (int a = 0; a < n; a++)
        for (int b = a + 1; b < n; b++)
            if (req[b].size > req[a].size) {
                struct bar_req t = req[a];
                req[a] = req[b];
                req[b] = t;
            }
    u64 next = win32_bus;
    for (int i = 0; i < n; i++) {
        next = ALIGN_UP(next, req[i].size);
        if (next + req[i].size > win32_bus + win32_size) {
            printf("wlan: BARs do not fit the window\n");
            return -1;
        }
        cw(1, req[i].fn, 0x10 + 4 * req[i].idx, (u32)next);
        if (req[i].is64)
            cw(1, req[i].fn, 0x14 + 4 * req[i].idx, (u32)(next >> 32));
        u64 cpu = next - win32_bus + win32_cpu;
        info->fn[req[i].fn].bar[req[i].idx] = cpu;
        info->fn[req[i].fn].bar_size[req[i].idx] = req[i].size;
        /* stage 2 works in 16 KiB pages; a small BAR may share one with its neighbour (all identity) */
        u64 m0 = ALIGN_DOWN(cpu, SZ_16K), m1 = ALIGN_UP(cpu + req[i].size, SZ_16K);
        if (hv_map_hw(m0, m0, m1 - m0) < 0)
            printf("wlan: cannot map BAR at %#lx for the guest\n", cpu);
        printf("wlan: fn %u BAR%u size %#lx at bus %#lx cpu %#lx\n", req[i].fn, req[i].idx, req[i].size, next,
               cpu);
        next += req[i].size;
    }
    u64 top = ALIGN_UP(max(next, win32_bus + SZ_1M), SZ_1M);
    /* root port: non-prefetchable window [bus, top), no prefetchable window; memory + bus master */
    cw(0, 0, 0x20, ((((top - 1) >> 16) & 0xfff0) << 16) | ((win32_bus >> 16) & 0xfff0));
    cw(0, 0, 0x24, 0x0000fff0);
    cw(0, 0, 0x28, 0);
    cw(0, 0, 0x2c, 0);
    cw(0, 0, 0x04, (cr(0, 0, 0x04) & 0xffff0000) | 0x6);
    return 0;
}

static int wlan_msi(u32 fn)
{
    u32 cap = find_cap(fn, 0x05);
    if (!cap) {
        printf("wlan: fn %u has no MSI capability\n", fn);
        return -1;
    }
    u32 ctl = cr(1, fn, cap) >> 16;
    bool is64 = ctl & BIT(7);
    cw(1, fn, cap + 4, MSI_DOORBELL);
    if (is64)
        cw(1, fn, cap + 8, 0);
    u32 data_off = cap + (is64 ? 0xc : 8);
    cw(1, fn, data_off, (cr(1, fn, data_off) & 0xffff0000) | fn);
    cw(1, fn, cap, (cr(1, fn, cap) & ~(0x71u << 16)) | (1u << 16)); /* one vector, enabled */
    /* memory + bus master, INTx disabled */
    cw(1, fn, 0x04, (cr(1, fn, 0x04) & 0xffff0000) | 0x6 | BIT(10));
    info->fn[fn].msi_vector = fn;
    info->fn[fn].gsiv = fn_gsiv[fn];
    return 0;
}

static int wlan_dma(u32 fn, u64 dart_base)
{
    u32 sid = fn_sid[fn];
    u32 r2s = BIT(31) | (sid << 16) | (0x100 | fn);
    write32(port + PORT_RID2SID(fn), r2s);
    if (read32(port + PORT_RID2SID(fn)) != r2s)
        printf("wlan: RID2SID[%u] reads %#x, wrote %#x\n", fn, read32(port + PORT_RID2SID(fn)), r2s);

    dart_dev_t *d = dart_init_adt("/arm-io/dart-apcie0", 0, sid, false);
    if (!d) {
        printf("wlan: dart-apcie0 SID %u unavailable\n", sid);
        return -1;
    }
    write32(dart_base + DART_T8110_TCR(sid), DART_TCR_TRANSLATE | DART_TCR_BYPASS_DAPF);
    void *buf = memalign(SZ_16K, fn_dma_size[fn]);
    if (!buf) {
        printf("wlan: no memory for fn %u's %lu MiB DMA window\n", fn, fn_dma_size[fn] >> 20);
        return -1;
    }
    memset(buf, 0, fn_dma_size[fn]);
    dc_civac_range(buf, fn_dma_size[fn]);
    if (dart_map(d, fn_dma_iova[fn], buf, fn_dma_size[fn]) < 0) {
        printf("wlan: DART map of fn %u's window failed\n", fn);
        return -1;
    }
    if (hv_map_hw(fn_dma_ipa[fn], (u64)buf, fn_dma_size[fn]) < 0) {
        printf("wlan: cannot map fn %u's window for the guest\n", fn);
        return -1;
    }
    info->fn[fn].sid = sid;
    info->fn[fn].dma_ipa = fn_dma_ipa[fn];
    info->fn[fn].dma_size = fn_dma_size[fn];
    info->fn[fn].dma_iova = fn_dma_iova[fn];
    printf("wlan: fn %u SID %u TCR %#x: IOVA %#lx -> PA %p -> IPA %#lx (%lu MiB)\n", fn, sid,
           read32(dart_base + DART_T8110_TCR(sid)), fn_dma_iova[fn], buf, fn_dma_ipa[fn], fn_dma_size[fn] >> 20);
    return 0;
}

static void wlan_bringup(void)
{
    if (wlan_adt_regs() || wlan_rail_on() || wlan_link())
        return;

    bool present[2] = {false, false};
    for (u32 fn = 0; fn < 2; fn++) {
        u32 id = cr(1, fn, 0);
        if (id == 0xffffffff || !id)
            continue;
        present[fn] = true;
        info->fn[fn].id = id;
        info->fn[fn].class_rev = cr(1, fn, 8);
        info->fn[fn].cfg = cfg_addr(1, fn, 0);
        printf("wlan: fn %u %04x:%04x class %06x\n", fn, id & 0xffff, id >> 16, info->fn[fn].class_rev >> 8);
    }
    if (!present[0] && !present[1]) {
        printf("wlan: no function behind the link\n");
        return;
    }
    if (wlan_bars(present))
        return;
    /* the functions' config space (bus 1 dev 0, functions 0..3 share one 16 KiB stage-2 page) */
    hv_map_hw(cfg_addr(1, 0, 0), cfg_addr(1, 0, 0), SZ_16K);

    int dpath[8];
    u64 dart_base = 0;
    if (adt_path_offset_trace(adt, "/arm-io/dart-apcie0", dpath) < 0 ||
        adt_get_reg(adt, dpath, "reg", 0, &dart_base, NULL)) {
        printf("wlan: dart-apcie0 missing\n");
        return;
    }
    for (u32 fn = 0; fn < 2; fn++) {
        if (wlan_fn_off[fn]) {
            printf("wlan: fn %u (%s) left off for this launch\n", fn, fn ? "Bluetooth" : "Wi-Fi");
            continue;
        }
        if (present[fn] && !wlan_msi(fn) && !wlan_dma(fn, dart_base))
            info->flags |= fn ? HV_WLAN_BT_OK : HV_WLAN_WIFI_OK;
    }
    write32(port + PORT_INTSTAT, 0xffffffff);
}

void hv_map_wlan_t8132(void)
{
    if (chip_id != T8132 || wlan_done)
        return;
    wlan_done = true;

    info = memalign(SZ_16K, HV_WLAN_INFO_SIZE);
    if (!info) {
        printf("wlan: no memory for the info page\n");
        return;
    }
    memset(info, 0, HV_WLAN_INFO_SIZE);
    info->magic = HV_WLAN_INFO_MAGIC;
    info->version = HV_WLAN_INFO_VERSION;
    wlan_info_adt();

    u32 msi_base = adt_u32("/arm-io/apcie", "msi-vector-offset", 0) +
                   adt_u32("/arm-io/apcie/pci-bridge0", "msi-vector-base", 0);
    if (msi_base != 1506)
        printf("wlan: WARNING: MSI vector 0 is AIC %u, hv_aic_alias.c assumes 1506\n", msi_base);

    /* The page is always there for Mu's _STA; only an enabled launch (P_WLAN_ENABLE) touches the hardware. */
    if (wlan_enabled)
        wlan_bringup();
    else
        printf("wlan: bring-up not enabled for this launch (AURA_WLAN=1 enables it)\n");

    dc_cvac_range(info, HV_WLAN_INFO_SIZE);
    if (hv_map_hw_ro(HV_WLAN_INFO_BASE, (u64)info, HV_WLAN_INFO_SIZE) < 0 ||
        hv_map_hw_ro(HV_WLAN_INFO_BT, (u64)info, HV_WLAN_INFO_SIZE) < 0)
        printf("wlan: cannot map the info page\n");
    printf("wlan: info page at %#lx, flags %#x (rail %u link %u wifi %u bt %u)\n", (unsigned long)HV_WLAN_INFO_BASE, info->flags,
           !!(info->flags & HV_WLAN_RAIL_ON), !!(info->flags & HV_WLAN_LINK_UP),
           !!(info->flags & HV_WLAN_WIFI_OK), !!(info->flags & HV_WLAN_BT_OK));
}
