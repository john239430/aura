/* SPDX-License-Identifier: MIT */

#include "hv_aic_alias.h"
#include "soc.h"
#include "utils.h"

struct hv_aic_alias {
    u32 published;
    u32 physical;
};

/*
 * J813 (T8142) only.
 *
 * dockchannel-mtp carries the built-in keyboard and trackpad.  Its ADT
 * `interrupts` property is <1277>, read back from the live device tree on this
 * machine, and 1277 is not a legal Windows GSIV -- see hv_aic_alias.h.
 *
 * 995 is free.  Walking every ADT node that carries an `interrupts` property
 * gives 249 distinct lines in 32..1019, and none of them is 995; the whole
 * 990..999 block is unused.  That has to be checked rather than assumed,
 * because injection is otherwise the identity: a published number that is also
 * a live physical line would deliver some other device's interrupts to the
 * guest under this device's INTID.  J414s publishes 37..46 for its aliases,
 * but 37 is taken on this SoC, so those numbers are not portable here.
 *
 * m1n1's own reserved timer software IRQs sit at aic->nr_irq - 2 * MAX_CPUS,
 * i.e. the very top of AIC space, so they cannot collide with a low published
 * number either.
 *
 * ans is the internal NVMe storage controller, and the same problem: its line
 * is `interrupts`[`nvme-interrupt-idx`] = interrupts[4] = 1155, also above the
 * arbiter's ceiling.  996 was picked by the same walk, re-run on this machine
 * for the ans work: 443 distinct lines appear in ADT `interrupts` properties,
 * 249 of them inside [32,1024), and 1155 is claimed by /arm-io/ans alone.  Of
 * the 980..999 block only 984 is taken, so 996 is free and sits next to the
 * mtp alias where both stay reviewable.  scratchpad adt_free_gsiv.py re-runs
 * the check; it is RAM-only, because a stray MMIO read latches an L2C error on
 * this SoC.
 */
/*
 * usb-drd0 is the LEFT Type-C port (atc-phy0 port-number 1; the proxy's own
 * cable is usb-drd1 / port-number 2, whose ADT nodes m1n1 removes from the
 * guest).  m1n1 already releases this controller to the guest in USB2 host
 * mode every boot -- "USB0: releasing controller for guest" -- so the only
 * thing missing for Windows is a devnode it can bind, and a GSIV it accepts.
 *
 * Its ADT `interrupts` is <1511 1512 1513 1514 1489>; 1511 is index 0, the
 * DWC3/xHCI controller interrupt, matching the single 777 that T8103's DSDT
 * published for the same node.  All five are above the arbiter's ceiling.
 *
 * 997 is free by the same ADT walk that picked 995 and 996: of 980..999 only
 * 984 is claimed, and no live physical line is 997 -- which has to be checked
 * rather than assumed, because injection is otherwise the identity and a
 * published number that is also a real line would deliver some other device's
 * interrupts under this INTID.
 */
static const struct hv_aic_alias hv_aic_aliases_t8142[] = {
    {995, 1277}, /* dockchannel-mtp: keyboard + trackpad */
    {996, 1155}, /* ans: internal NVMe storage */
    {997, 1511}, /* usb-drd0: left Type-C port, xHCI host */
};

/*
 * J715 (T8132).  Same renumbering problem as J813 (see hv_aic_alias.h), but the
 * free low GSIVs are NOT the same: J813's 995/996/997 are all live physical
 * lines on this SoC -- 995 and 996 belong to /arm-io/gfx-asc and 997 to
 * /arm-io/sgx (the GPU) -- so reusing them would inject the GPU's interrupts
 * into the guest under these INTIDs.  An ADT `interrupts` walk of this machine
 * (scratchpad/adt_free_gsiv.py) shows only 991 and 998 free in the 980..999
 * block, and dockchannel-mtp's line read back from the live device tree is 1093
 * (the built-in keyboard + trackpad; J813's was 1277).  ans (1092? -> re-read)
 * and usb-drd0 are deferred until their J715 lines are confirmed the same way.
 */
static const struct hv_aic_alias hv_aic_aliases_t8132[] = {
    {998, 1093}, /* dockchannel-mtp: keyboard + trackpad */
    /*
     * Emulated xHCI (all-aura keyboard/trackpad HID, hv_xhci.c): identity, not a
     * renumber.  991 is free as BOTH a published GSIV and a physical AIC line
     * (the adt_free_gsiv.py walk shows 991 unclaimed), so no real device fires
     * it -- aura asserts it purely in software via aic_set_sw(991).  The entry
     * exists only to mark 991 m1n1-owned so the vGIC GICD_ISENABLER handler
     * unmasks the physical line (and re-arms it on EOI); without it, enabling
     * guest SPI 991 left the line masked and the controller's interrupt never
     * reached Windows, stalling enumeration right after Enable Slot.
     */
    {991, 991},
    /*
     * usb-drd1: the LEFT-REAR Type-C port's DWC3 in xHCI host mode (proxyclient usb
     * policy "j715-port2-host"; the proxy keeps usb-drd0, the left-front port).
     * interrupts[0] = 1341 is the DWC3/xHCI controller line, as J813's 1511 is.
     * 989 is free as both a published GSIV and a physical line (2026-12-05 walk of
     * runs/gpu-fw-identity/j715-adt.bin: no node's `interrupts` names 980..989).
     */
    {989, 1341},
    /*
     * aura's own software-only lines (no ADT node names 980..988 on J715): the vNVMe controller's INTA#
     * (hv_vnvme.c; it was 990 until 2026-12-05, which is one of /arm-io/sgx's lines) and the battery GED
     * (hv_battery.c). Identity entries, like 991: they mark the lines m1n1-owned.
     */
    {988, 988},
    {987, 987},
    /*
     * The Wi-Fi/BT module's MSIs (hv_wlan.c): apcie port 0 maps MSI vector n to AIC line
     * msi-vector-offset (1506) + n; function 0 (Wi-Fi) uses vector 0, function 1 (Bluetooth)
     * vector 1. 986 and 985 are free as published GSIVs (no ADT node names 979..986), and the
     * physical lines are above every ADT `interrupts` entry (the highest is 1381).
     */
    {986, 1506},
    {985, 1507},
};

static const struct hv_aic_alias *hv_aic_alias_table(u32 *count)
{
    /*
     * Runtime-gated, not compile-time: the same m1n1 binary is chainloaded
     * onto other targets, and an alias is only ever correct for the SoC whose
     * device tree it was read from.
     */
    if (chip_id == T8142) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8142);
        return hv_aic_aliases_t8142;
    }

    if (chip_id == T8132) {
        *count = ARRAY_SIZE(hv_aic_aliases_t8132);
        return hv_aic_aliases_t8132;
    }

    *count = 0;
    return NULL;
}

u32 hv_aic_alias_to_physical(u32 published)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].published == published)
            return table[i].physical;
    }

    return published;
}

bool hv_aic_alias_is_owned(u32 published)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].published == published)
            return true;
    }

    return false;
}

u32 hv_aic_alias_to_published(u32 physical)
{
    u32 count;
    const struct hv_aic_alias *table = hv_aic_alias_table(&count);

    for (u32 i = 0; i < count; i++) {
        if (table[i].physical == physical)
            return table[i].published;
    }

    return physical;
}
