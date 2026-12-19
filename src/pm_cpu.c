/*
 * amigaos4-powermanagement — PowerPC G4 SPR, NAP, DFS2, ICTC hardware layer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_cpu.h"
#include "pm_policy.h"

#include <exec/exec.h>
#include <proto/exec.h>

static inline uint32_t mfspr_pvr(void)    { uint32_t v; __asm__ volatile("mfspr %0, 287"  : "=r"(v)); return v; }
static inline uint32_t mfspr_hid0(void)   { uint32_t v; __asm__ volatile("mfspr %0, 1008" : "=r"(v)); return v; }
static inline uint32_t mfspr_hid1(void)   { uint32_t v; __asm__ volatile("mfspr %0, 1009" : "=r"(v)); return v; }
static inline uint32_t mfspr_msscr0(void) { uint32_t v; __asm__ volatile("mfspr %0, 1014" : "=r"(v)); return v; }
static inline uint32_t mfspr_ictc(void)   { uint32_t v; __asm__ volatile("mfspr %0, 1019" : "=r"(v)); return v; }

static int is_745x_pvr(uint32_t pvr)
{
    uint16_t ver = (uint16_t)(pvr >> 16);
    return (ver >= 0x8000u && ver <= 0x8004u);
}

/* Check whether a DBAT upper register maps target_addr in supervisor mode */
static int dbat_covers(uint32_t dbatu, uint32_t target_addr)
{
    if ((dbatu & 0x00000002u) == 0) /* Vs bit must be set */
        return 0;
    uint32_t bl = (dbatu >> 2) & 0x7ffu;
    uint32_t mask = ~((bl << 17) | 0x1ffffu);
    return (target_addr & mask) == (dbatu & mask);
}

static int addr_mapped_in_dbat(uint32_t target_addr, int check_high_bats)
{
    uint32_t u[8];
    __asm__ volatile("mfspr %0, 536" : "=r"(u[0]));
    __asm__ volatile("mfspr %0, 538" : "=r"(u[1]));
    __asm__ volatile("mfspr %0, 540" : "=r"(u[2]));
    __asm__ volatile("mfspr %0, 542" : "=r"(u[3]));
    for (int i = 0; i < 4; i++) {
        if (dbat_covers(u[i], target_addr))
            return 1;
    }
    if (check_high_bats) {
        __asm__ volatile("mfspr %0, 568" : "=r"(u[4]));
        __asm__ volatile("mfspr %0, 570" : "=r"(u[5]));
        __asm__ volatile("mfspr %0, 572" : "=r"(u[6]));
        __asm__ volatile("mfspr %0, 574" : "=r"(u[7]));
        for (int i = 4; i < 8; i++) {
            if (dbat_covers(u[i], target_addr))
                return 1;
        }
    }
    return 0;
}

void pm_cpu_read_regs(pm_cpu_regs_t *out)
{
    uint32_t pvr = 0, hid0 = 0, hid1 = 0, msscr0 = 0, ictc = 0, unin = 0;

    IExec->Forbid();
    APTR old = IExec->SuperState();
    pvr  = mfspr_pvr();
    hid0 = mfspr_hid0();
    hid1 = mfspr_hid1();
    if (is_745x_pvr(pvr)) {
        msscr0 = mfspr_msscr0();
    }
    if (is_745x_pvr(pvr) || (pvr >> 16) == PVR_VER_7400 ||
        (pvr >> 16) == PVR_VER_7410 || (pvr >> 16) == PVR_VER_750) {
        ictc = mfspr_ictc();
    }
    /* Probe Apple UniNorth / Intrepid version register at 0xF8000000 only if DBAT-mapped */
    if (addr_mapped_in_dbat(0xf8000000u, is_745x_pvr(pvr))) {
        uint32_t v = *(volatile uint32_t *)0xf8000000u;
        /* Valid UniNorth/Pangea/Intrepid/U3 versions are 0x0001..0x00ff */
        if (v != 0 && v != 0xffffffffu && v <= 0x00ffu) {
            unin = v;
        }
    }
    IExec->UserState(old);
    IExec->Permit();

    out->pvr          = pvr;
    out->hid0         = hid0;
    out->hid1         = hid1;
    out->msscr0       = msscr0;
    out->ictc         = ictc;
    out->uninorth_rev = unin;
}

void pm_cpu_write_hid0(uint32_t val)
{
    IExec->Forbid();
    APTR old = IExec->SuperState();
    uint32_t msr, msr_noee;
    __asm__ volatile("mfmsr %0" : "=r"(msr));
    msr_noee = msr & ~0x00008000u;
    __asm__ volatile(
        "mtmsr %0\n\t"
        "sync\n\t"
        "mtspr 1008, %1\n\t"
        "sync\n\t"
        "isync\n\t"
        "mtmsr %2\n\t"
        : : "r"(msr_noee), "r"(val), "r"(msr) : "memory"
    );
    IExec->UserState(old);
    IExec->Permit();
}

/*
 * Exact Linux arch/powerpc/kernel/misc_32.S low_choose_7447a_dfs sequence.
 * Switches MPC7447A HID1[DFS2] (bit 9 = 0x00400000) glitch-free with MSR[EE]=0.
 */
void pm_cpu_set_dfs2(int enable)
{
    IExec->Forbid();
    APTR old = IExec->SuperState();
    uint32_t msr, msr_noee, hid1;
    __asm__ volatile("mfmsr %0" : "=r"(msr));
    msr_noee = msr & ~0x00008000u;
    __asm__ volatile("mtmsr %0" : : "r"(msr_noee) : "memory");

    hid1 = mfspr_hid1();
    if (enable)
        hid1 |= PM_HID1_DFS2;
    else
        hid1 &= ~PM_HID1_DFS2;

    __asm__ volatile(
        "sync\n\t"
        "mtspr 1009, %0\n\t"
        "sync\n\t"
        "isync\n\t"
        : : "r"(hid1) : "memory"
    );
    __asm__ volatile("mtmsr %0" : : "r"(msr) : "memory");
    IExec->UserState(old);
    IExec->Permit();
}

void pm_cpu_write_ictc(uint32_t val)
{
    IExec->Forbid();
    APTR old = IExec->SuperState();
    uint32_t msr, msr_noee;
    __asm__ volatile("mfmsr %0" : "=r"(msr));
    msr_noee = msr & ~0x00008000u;
    __asm__ volatile(
        "mtmsr %0\n\t"
        "sync\n\t"
        "mtspr 1019, %1\n\t"
        "sync\n\t"
        "isync\n\t"
        "mtmsr %2\n\t"
        : : "r"(msr_noee), "r"(val), "r"(msr) : "memory"
    );
    IExec->UserState(old);
    IExec->Permit();
}

uint32_t pm_cpu_nap_once(void)
{
    uint32_t t0, t1, msr;

    /*
     * Forbid() prevents Exec from task-switching away while this task is
     * inside SuperState(), eliminating any concurrent SuperState() collision
     * with the main daemon or other tasks. Hardware interrupts remain fully
     * enabled (MSR_EE=1), so wake latency is unaffected and Permit() performs
     * any pending reschedule immediately upon returning to UserState().
     */
    IExec->Forbid();
    APTR old = IExec->SuperState();
    t0 = pm_read_tbl();
    __asm__ volatile(
        ".long 0x7e00066c\n\t"         /* dssall (stop AltiVec streams) */
        "sync\n\t"
        "mfmsr %0\n\t"
        "oris %0, %0, 0x0004\n\t"      /* MSR_POW (bit 13 = 0x00040000) */
        "ori  %0, %0, 0x8000\n\t"      /* MSR_EE  (bit 16 = 0x00008000) */
        "sync\n\t"
        "mtmsr %0\n\t"
        "isync\n\t"
        /* Bounded wait for Intrepid QACK# handshake so NAP completes before
         * t1=mftb() and UserState(), without an unbounded b 1b loop that
         * would require patching AmigaOS 4's exception vectors. */
        "li %0, 128\n\t"
        "mtctr %0\n\t"
        "1: isync\n\t"
        "bdnz 1b\n\t"
        /* Ensure MSR_POW is cleared even if QACK# never arrived */
        "mfmsr %0\n\t"
        "rlwinm %0, %0, 0, 14, 12\n\t"
        "sync\n\t"
        "mtmsr %0\n\t"
        "isync\n\t"
        : "=&r"(msr) : : "ctr", "memory"
    );
    t1 = pm_read_tbl();
    IExec->UserState(old);
    IExec->Permit();

    return (uint32_t)(t1 - t0);
}
