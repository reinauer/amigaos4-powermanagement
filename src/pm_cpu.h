/*
 * amigaos4-powermanagement — PowerPC G4 SPR, NAP, DFS2, ICTC hardware layer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_CPU_H
#define PM_CPU_H

#include <stdint.h>

typedef struct {
    uint32_t pvr;
    uint32_t hid0;
    uint32_t hid1;
    uint32_t msscr0;
    uint32_t ictc;
    uint32_t uninorth_rev;
} pm_cpu_regs_t;

/* Read current PPC SPRs and (if mapped in DBAT) UniNorth/Intrepid revision */
void pm_cpu_read_regs(pm_cpu_regs_t *out);

/* Read 32-bit PPC timebase lower register */
static inline uint32_t pm_read_tbl(void)
{
    uint32_t t;
    __asm__ volatile("mftb %0" : "=r"(t));
    return t;
}

/* Atomically write HID0 (disables MSR_EE across sync/mtspr/sync/isync) */
void pm_cpu_write_hid0(uint32_t val);

/* Atomically set or clear MPC7447A HID1[DFS2] (bit 9 = 0x00400000) */
void pm_cpu_set_dfs2(int enable);

/* Atomically write ICTC (SPR 1019) */
void pm_cpu_write_ictc(uint32_t val);

/*
 * Enter MPC74xx NAP mode once inside SuperState() and return after the next
 * external or decrementer interrupt wakes the core.
 * Returns the elapsed timebase ticks spent inside the NAP instruction.
 */
uint32_t pm_cpu_nap_once(void);

#endif /* PM_CPU_H */
