/*
 * amigaos4-powermanagement — Apple VIA PMU99 I2C & MAX6642 thermal sensor
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_I2C_H
#define PM_I2C_H

#include <stdint.h>
#include "pm_policy.h"
#include "pm_machine.h"

/*
 * Locate Apple MacIO VIA (at 0x80000000 + 0x16000) and probe the MAX6642
 * thermal sensor on PMU I2C bus 1, 8-bit address 0x90 (Mfg ID 0x4D).
 *
 * tb_hz: PowerPC timebase frequency in Hz (0 defaults to 41.6 MHz).
 * Probes only on a Mac mini G4 (see pm_machine()).
 * Returns 1 if MAX6642 is detected and ready, 0 otherwise.
 */
int pm_sensor_init(uint64_t tb_hz);

/* The machine pm_sensor_init() found (the MAX6642 is probed on a Mac mini only) */
pm_machine_t pm_machine(void);

/*
 * Read current MAX6642 local & remote temperatures (0.25 C resolution),
 * hardware limits, and status register.
 * Returns 1 on success (out->valid = 1), 0 on error (out->valid = 0).
 */
int pm_sensor_read(pm_temp_reading_t *out);

#endif /* PM_I2C_H */
