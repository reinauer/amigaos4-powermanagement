/*
 * amigaos4-powermanagement — Uni-N I2C cell (PowerBook G4 thermal chips)
 *
 * The PowerBook G4's north bridge has a "keywest" I2C cell at 0xF8001000
 * (Open Firmware: /uni-n/i2c, AAPL,address 0xF8001003, registers 0x10
 * apart, the low byte of each word). Its mode register's upper half picks
 * the bus. On the PowerBook5,7 bus 1 holds an ADT7467 at 0x5C and an
 * LM75-type sensor at 0x92; bus 0 the light controller (0x84) and the
 * RAM SPD EEPROMs. Polled, one transfer per Forbid(), the mode register
 * put back afterwards (MediaKeys uses bus 0 of the same cell, also in
 * Forbid()). Same state machine as pbkeys' lmu tool.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_uni2c.h"
#include "pm_cpu.h"

#include <exec/exec.h>
#include <proto/exec.h>

#define UNI2C_BASE  0xf8001003u
#define R_MODE      0
#define R_CONTROL   1
#define R_STATUS    2
#define R_ISR       3
#define R_ADDR      5
#define R_DATA      7

#define CTL_AAK     0x01u
#define CTL_XADDR   0x02u
#define CTL_STOP    0x04u
#define ST_AAK      0x02u
#define IRQ_DATA    0x01u
#define IRQ_ADDR    0x02u
#define IRQ_STOP    0x04u
#define MODE_STD    0x04u

static uint32_t g_tb_per_us = 42u;

void pm_uni2c_init(uint32_t tb_per_ms)
{
    g_tb_per_us = tb_per_ms >= 1000u ? tb_per_ms / 1000u : 42u;
}

static inline uint8_t rd(int r)
{
    uint8_t v = *(volatile uint8_t *)(UNI2C_BASE + r * 0x10u);
    __asm__ volatile("eieio" ::: "memory");
    return v;
}

static inline void wr(int r, uint8_t v)
{
    *(volatile uint8_t *)(UNI2C_BASE + r * 0x10u) = v;
    __asm__ volatile("eieio" ::: "memory");
}

static void udelay(uint32_t us)
{
    uint32_t s = pm_read_tbl();
    while ((uint32_t)(pm_read_tbl() - s) < us * g_tb_per_us)
        ;
}

/* up to 20 ms */
static uint8_t wait_irq(uint8_t mask)
{
    for (int i = 0; i < 2000; i++) {
        uint8_t isr = rd(R_ISR) & 0x0fu;
        if (isr & mask)
            return isr;
        udelay(10);
    }
    return 0;
}

/* bytes done, -1 no answer, -2 timeout */
static int xfer(int bus, uint8_t addr8, int read, uint8_t *buf, int len)
{
    uint8_t isr;
    int n = 0;

    wr(R_MODE, (uint8_t)(MODE_STD | (bus << 4)));
    wr(R_ADDR, read ? (addr8 | 1u) : (addr8 & 0xfeu));
    wr(R_ISR, 0x0f);
    wr(R_CONTROL, CTL_XADDR | (read && len > 1 ? CTL_AAK : 0));
    isr = wait_irq(IRQ_ADDR);
    if (!(isr & IRQ_ADDR))
        return -2;
    if (!(rd(R_STATUS) & ST_AAK)) {
        if (!(isr & IRQ_STOP))
            wr(R_CONTROL, CTL_STOP);
        wr(R_ISR, IRQ_ADDR);
        wait_irq(IRQ_STOP);
        wr(R_ISR, 0x0f);
        return -1;
    }
    if (read) {
        wr(R_ISR, IRQ_ADDR);
        while (n < len) {
            isr = wait_irq(IRQ_DATA | IRQ_STOP);
            if (!(isr & IRQ_DATA))
                break;
            buf[n++] = rd(R_DATA);
            if (n == len - 1)
                wr(R_CONTROL, 0);           /* no acknowledge for the last byte */
            else if (n == len)
                wr(R_CONTROL, CTL_STOP);
            wr(R_ISR, IRQ_DATA);
        }
    } else {
        wr(R_DATA, buf[0]);
        wr(R_ISR, IRQ_ADDR);
        while (n < len) {
            isr = wait_irq(IRQ_DATA | IRQ_STOP);
            if (!(isr & IRQ_DATA))
                break;
            if (rd(R_STATUS) & ST_AAK) {
                n++;
                if (n < len)
                    wr(R_DATA, buf[n]);
                else
                    wr(R_CONTROL, CTL_STOP);
            } else {
                wr(R_CONTROL, CTL_STOP);
                wr(R_ISR, IRQ_DATA);
                break;
            }
            wr(R_ISR, IRQ_DATA);
        }
    }
    for (int i = 0; i < 2000 && !(rd(R_ISR) & IRQ_STOP); i++)
        udelay(10);
    wr(R_ISR, 0x0f);
    return n;
}

int pm_uni2c_read(int bus, uint8_t addr8, uint8_t reg, uint8_t *buf, int len)
{
    int w, r = -1;
    uint8_t oldmode;

    IExec->Forbid();
    oldmode = rd(R_MODE);
    w = xfer(bus, addr8, 0, &reg, 1);
    if (w == 1)
        r = xfer(bus, addr8, 1, buf, len);
    wr(R_MODE, oldmode);
    IExec->Permit();
    return r == len;
}
