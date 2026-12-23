/*
 * amigaos4-powermanagement — which Mac this is
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_MACHINE_H
#define PM_MACHINE_H

#include <stdint.h>

typedef enum {
    PM_MACHINE_UNKNOWN   = 0,
    PM_MACHINE_MACMINI   = 1, /* PowerMac10,1 / 10,2: Radeon 9200 (1002:5962) */
    PM_MACHINE_POWERBOOK = 2  /* PowerBook/iBook G4: a Mobility Radeon */
} pm_machine_t;

/* Classify an Apple machine by its graphics chip's PCI device ID */
pm_machine_t pm_machine_from_gpu(uint16_t vendor, uint16_t device);

const char *pm_machine_str(pm_machine_t m);

#endif /* PM_MACHINE_H */
