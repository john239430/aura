/* SPDX-License-Identifier: MIT */
/*
 * ACPI CPPC for Windows on T8132 (MacBook Air M4, windows-boot-air): an EL2-emulated register page that
 * the _CPC objects of Mu's T8132FamilyPkg Cpus.asl point at, so Windows' processor power management
 * sets the CPU clusters' frequency itself and Task Manager reports the real clocks.
 *
 * One 64-byte block per processor, by ACPI _UID u = device-tree CPU index (0-5 the E cluster, 6-9 the P
 * cluster), at HV_CPPC_BASE + u * 0x40; performance is in MHz (NominalPerformance = NominalFrequency):
 *   +0x00 DesiredPerformance          RW 32  the cluster runs the lowest P-state of its PMGR ladder at or
 *                                            above the highest request among its cores (_PSD HW_ALL)
 *   +0x08 ReferencePerformanceCounter RO 64  24 MHz counter ticks x nominal MHz
 *   +0x10 DeliveredPerformanceCounter RO 64  the same ticks x the cluster's current MHz
 *   +0x18 PerformanceLimited          RW 32  always 0
 * The cluster request is T8122's (CLUSTER_PSTATE at cluster base + 0x20020: DESIRED1 bits 4:0, SET bit 25,
 * BUSY bit 31; state N = ladder entry N - 1), measured on J715: P4 1784, P8 2823, P12 3561, P16 3907,
 * P20 4377 MHz with a 1-cycle loop.
 */
#include "hv.h"
#include "hv_cppc.h"
#include "adt.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define CPPC_CPUS     10
#define CPPC_STRIDE   0x40
#define CLUSTER_PSTATE 0x20020
#define PSTATE_BUSY   BIT(31)
#define PSTATE_SET    BIT(25)
#define PSTATE_MASK   0x1fULL
#define LADDER_MAX    24

struct cppc_cluster {
    u64 base;
    const char *ladder_prop;
    u32 mhz[LADDER_MAX];
    u32 nstates;
    u32 cur_state;     /* 1-based */
    u32 first_cpu, ncpus;
    u32 nominal_mhz;
};

static struct cppc_cluster clusters[2] = {
    {0x210E00000ULL, "voltage-states1-sram", {0}, 0, 0, 0, 6, 0},
    {0x211E00000ULL, "voltage-states5-sram", {0}, 0, 0, 6, 4, 0},
};

static u32 desired[CPPC_CPUS];
static u64 last_cnt[CPPC_CPUS], ref_acc[CPPC_CPUS], del_acc[CPPC_CPUS];
static bool cppc_ready;
static u32 cppc_requests;

static struct cppc_cluster *cluster_of(u32 cpu)
{
    return cpu < 6 ? &clusters[0] : &clusters[1];
}

static u32 cluster_mhz(struct cppc_cluster *c)
{
    return c->cur_state ? c->mhz[c->cur_state - 1] : c->nominal_mhz;
}

static void counters_update(u32 cpu)
{
    u64 now = mrs(CNTPCT_EL0);
    struct cppc_cluster *c = cluster_of(cpu);
    if (last_cnt[cpu]) {
        u64 dt = now - last_cnt[cpu];
        ref_acc[cpu] += dt * c->nominal_mhz;
        del_acc[cpu] += dt * cluster_mhz(c);
    }
    last_cnt[cpu] = now;
}

static void cluster_set(struct cppc_cluster *c, u32 state)
{
    /* the hardware's state, not a cache: the launch raises both clusters after this page is set up */
    c->cur_state = read64(c->base + CLUSTER_PSTATE) & PSTATE_MASK;
    if (state == c->cur_state)
        return;
    /* fold the time at the old clock into every core's counters first */
    for (u32 i = 0; i < c->ncpus; i++)
        counters_update(c->first_cpu + i);
    u64 reg = c->base + CLUSTER_PSTATE;
    u64 v = read64(reg);
    write64(reg, (v & ~PSTATE_MASK) | PSTATE_SET | state);
    for (int i = 0; i < 2000 && (read64(reg) & PSTATE_BUSY); i++)
        udelay(1);
    c->cur_state = read64(reg) & PSTATE_MASK;
    cppc_requests++;
}

static void cluster_request(struct cppc_cluster *c)
{
    u32 want = 0;
    for (u32 i = 0; i < c->ncpus; i++)
        if (desired[c->first_cpu + i] > want)
            want = desired[c->first_cpu + i];
    u32 state = c->nstates; /* the top state unless a lower one covers the request */
    for (u32 s = 0; s < c->nstates; s++) {
        if (c->mhz[s] >= want) {
            state = s + 1;
            break;
        }
    }
    cluster_set(c, state);
}

/*
 * The cycle counter Windows reads (hv_exc.c emulates PMCCNTR_EL0: T8132 has no architectural PMU). It used to be
 * the 1 GHz system timer itself, so Windows' boot-time calibration measured "1.00 GHz" for every core. Count
 * cycles of the reading CPU's cluster instead: the timer's ticks times the cluster's current clock, accumulated
 * per CPU so it stays monotonic across P-state changes. The cluster state comes from its PSTATE register (the
 * launch and CPPC both change it), re-read at most once per millisecond.
 */
static u64 cyc_last[CPPC_CPUS], cyc_acc[CPPC_CPUS], cyc_state_at[CPPC_CPUS];

u64 hv_cppc_cycles(void)
{
    u64 now = mrs(CNTPCT_EL0);
    u32 cpu = smp_id();
    u64 tick_khz = mrs(CNTFRQ_EL0) / 1000;
    if (!cppc_ready || cpu >= CPPC_CPUS || !tick_khz)
        return now;
    struct cppc_cluster *c = cluster_of(cpu);
    if (now - cyc_state_at[cpu] >= tick_khz) { /* 1 ms */
        u32 st = read64(c->base + CLUSTER_PSTATE) & PSTATE_MASK;
        if (st >= 1 && st <= c->nstates)
            c->cur_state = st;
        cyc_state_at[cpu] = now;
    }
    u64 khz = (u64)cluster_mhz(c) * 1000;
    if (!cyc_last[cpu])
        cyc_acc[cpu] = now / tick_khz * khz; /* start near "cycles since boot" at today's clock */
    else
        cyc_acc[cpu] += (now - cyc_last[cpu]) * khz / tick_khz;
    cyc_last[cpu] = now;
    return cyc_acc[cpu];
}

/*
 * The governor. Windows on ARM64 hands processor performance to a platform extension (PEP) driver -- its
 * processor driver, fxppm.sys, does nothing with _CPC on its own (session 92: "Performance state type: None")
 * -- so aura picks the clusters' P-states itself, from how busy their cores are. hv_exc.c's WFI handler
 * reports the time each core spends idle at EL2; every 20 ms the boot CPU gives each cluster the lowest state
 * whose clock covers its busiest core's load with 25% headroom (going up at once, down only after two windows
 * agree). The P cluster's last two states (P19 4416, P20 4464 MHz) take 1125 mV against 1060 for P14-P18: with
 * one or two P cores busy they are free, as Apple uses them; with three or four, the cluster may stay there
 * for BOOST_BUDGET_MS, then holds P18 until the budget has refilled (at half speed) to BOOST_RESUME_MS. No fan,
 * and no temperature reading yet: this is the conservative end. AURA_T8132 launches set the starting states.
 */
#define GOV_WINDOW_MS   20
#define BOOST_BUDGET_MS 10000
#define BOOST_RESUME_MS 5000
#define BOOST_FREE_CPUS 2
/* Both clusters at their top state for the first 90 s: firmware, loader and kernel start are busy anyway,
 * and Windows times its clock from PMCCNTR (hv_cppc_cycles) once, early, so it reports the chip's top speed. */
#define BOOT_HOLD_MS    90000

static u64 idle_acc[CPPC_CPUS];
static bool gov_enabled;
static u32 gov_logged;

void hv_cppc_idle_account(u64 since)
{
    u32 cpu = smp_id();
    if (cpu < CPPC_CPUS)
        __atomic_fetch_add(&idle_acc[cpu], mrs(CNTPCT_EL0) - since, __ATOMIC_RELAXED);
}

static u32 state_for(struct cppc_cluster *c, u32 want_mhz, u32 cap)
{
    for (u32 s = 1; s <= cap; s++)
        if (c->mhz[s - 1] >= want_mhz)
            return s;
    return cap;
}

void hv_cppc_governor(void)
{
    static u64 last, last_idle[CPPC_CPUS];
    static u32 down_votes[2];
    static s64 boost_budget = (s64)BOOST_BUDGET_MS;
    static bool boost_locked;
    if (!cppc_ready || !gov_enabled || smp_id() != boot_cpu_idx)
        return;
    u64 now = mrs(CNTPCT_EL0), tick_khz = mrs(CNTFRQ_EL0) / 1000;
    if (!tick_khz || now - last < GOV_WINDOW_MS * tick_khz)
        return;
    u64 dt = last ? now - last : 0;
    last = now;
    if (!dt) {
        for (u32 i = 0; i < CPPC_CPUS; i++)
            last_idle[i] = __atomic_load_n(&idle_acc[i], __ATOMIC_RELAXED);
        return;
    }
    u64 dt_ms = dt / tick_khz;
    static u64 gov_t0;
    if (!gov_t0)
        gov_t0 = now;
    if (now - gov_t0 < (u64)BOOT_HOLD_MS * tick_khz) {
        for (int k = 0; k < 2; k++)
            cluster_set(&clusters[k], clusters[k].nstates);
        return;
    }
    for (int k = 0; k < 2; k++) {
        struct cppc_cluster *c = &clusters[k];
        u32 util_max = 0, busy = 0; /* per mille */
        for (u32 i = 0; i < c->ncpus; i++) {
            u32 cpu = c->first_cpu + i;
            u64 idle = __atomic_load_n(&idle_acc[cpu], __ATOMIC_RELAXED);
            u64 d = idle - last_idle[cpu];
            last_idle[cpu] = idle;
            u32 util = d >= dt ? 0 : (u32)((dt - d) * 1000 / dt);
            if (util > util_max)
                util_max = util;
            if (util > 500)
                busy++;
        }
        u32 cap = c->nstates;
        if (k == 1 && c->nstates >= 20) { /* the P cluster's boost states */
            bool heavy = busy > BOOST_FREE_CPUS;
            if (heavy && c->cur_state >= 19)
                boost_budget -= dt_ms;
            else if (boost_budget < BOOST_BUDGET_MS)
                boost_budget += dt_ms / 2;
            if (boost_budget <= 0)
                boost_locked = true;
            else if (boost_locked && boost_budget >= BOOST_RESUME_MS)
                boost_locked = false;
            if (heavy && boost_locked)
                cap = 18;
        }
        u32 top = c->mhz[cap - 1];
        u32 want = (u32)((u64)top * util_max / 800); /* 25% headroom */
        u32 st = state_for(c, want, cap);
        c->cur_state = read64(c->base + CLUSTER_PSTATE) & PSTATE_MASK;
        if (st > c->cur_state || (st < c->cur_state && ++down_votes[k] >= 2)) {
            down_votes[k] = 0;
            u32 old = c->cur_state;
            cluster_set(c, st);
            if (gov_logged < 40 && (st >= 19 || old >= 19 || gov_logged < 12)) {
                gov_logged++;
                printf("cppc-gov: %s cluster P%u -> P%u (%u MHz), busiest core %u%%, %u busy\n",
                       k ? "P" : "E", old, c->cur_state, cluster_mhz(c), util_max / 10, busy);
            }
        } else if (st >= c->cur_state) {
            down_votes[k] = 0;
        }
    }
}

static bool handle_cppc(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);
    u64 off = addr - HV_CPPC_BASE;
    u32 cpu = off / CPPC_STRIDE, reg = off % CPPC_STRIDE;
    if (!cppc_ready || cpu >= CPPC_CPUS) {
        if (!write)
            *val = 0;
        return true;
    }
    switch (reg) {
        case 0x00:
            if (write) {
                desired[cpu] = (u32)*val;
                cluster_request(cluster_of(cpu));
            } else {
                *val = desired[cpu];
            }
            break;
        case 0x08:
        case 0x10:
            if (!write) {
                counters_update(cpu);
                *val = reg == 0x08 ? ref_acc[cpu] : del_acc[cpu];
            }
            break;
        default:
            if (!write)
                *val = 0;
            break;
    }
    return true;
}

void hv_map_cppc_t8132(void)
{
    if (chip_id != T8132)
        return;
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    for (int k = 0; k < 2; k++) {
        struct cppc_cluster *c = &clusters[k];
        u32 len = 0;
        const u32 *lad = pmgr >= 0 ? adt_getprop(adt, pmgr, c->ladder_prop, &len) : NULL;
        c->nstates = 0;
        for (u32 i = 0; lad && i + 1 < len / 4 && c->nstates < LADDER_MAX; i += 2)
            c->mhz[c->nstates++] = lad[i] / 1000;
        if (!c->nstates) {
            printf("cppc: no %s ladder in the ADT; CPPC off\n", c->ladder_prop);
            return;
        }
        c->nominal_mhz = c->mhz[c->nstates - 1];
        c->cur_state = read64(c->base + CLUSTER_PSTATE) & PSTATE_MASK;
    }
    if (hv_map_hook(HV_CPPC_BASE, handle_cppc, HV_CPPC_SIZE) < 0) {
        printf("cppc: cannot map the register page at %#lx\n", (unsigned long)HV_CPPC_BASE);
        return;
    }
    cppc_ready = true;
    gov_enabled = true; /* AURA: set by default; there is no other DVFS for Windows on T8132 */
    printf("cppc: governor on (%u ms windows, P19/P20 free with <= %u busy P cores, %u s budget beyond)\n",
           GOV_WINDOW_MS, BOOST_FREE_CPUS, BOOST_BUDGET_MS / 1000);
    printf("cppc: register page at %#lx; E %u..%u MHz (now P%u), P %u..%u MHz (now P%u)\n",
           (unsigned long)HV_CPPC_BASE, clusters[0].mhz[0], clusters[0].nominal_mhz, clusters[0].cur_state,
           clusters[1].mhz[0], clusters[1].nominal_mhz, clusters[1].cur_state);
}
