/*
 * amigaos4-powermanagement — Uni-N I2C cell (PowerBook G4 thermal chips)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_UNI2C_H
#define PM_UNI2C_H

#include <stdint.h>

void pm_uni2c_init(uint32_t tb_per_ms);

/* Write the register number, then read len bytes. Returns 1 on success. */
int pm_uni2c_read(int bus, uint8_t addr8, uint8_t reg, uint8_t *buf, int len);

#endif /* PM_UNI2C_H */
