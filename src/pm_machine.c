/*
 * amigaos4-powermanagement — which Mac this is
 *
 * The G4 Macs AmigaOS 4.1 runs on have their graphics chip soldered on,
 * so its PCI device ID tells them apart: the Mac mini G4 has a Radeon 9200
 * (RV280, 1002:5962); the aluminium PowerBook G4s a Mobility Radeon
 * 9600/9700 (RV350/RV360, 1002:4E50..4E56); the 12" PowerBook and the
 * iBook G4 a Mobility Radeon 9200 (M9+, 1002:5C61/5C63) or 9000 (M9,
 * 1002:4C66). Pure C, also built for the host tests.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_machine.h"

pm_machine_t pm_machine_from_gpu(uint16_t vendor, uint16_t device)
{
    if (vendor != 0x1002u)
        return PM_MACHINE_UNKNOWN;
    if (device == 0x5962u)
        return PM_MACHINE_MACMINI;
    if ((device >= 0x4e50u && device <= 0x4e56u) ||
        device == 0x5c61u || device == 0x5c63u || device == 0x4c66u)
        return PM_MACHINE_POWERBOOK;
    return PM_MACHINE_UNKNOWN;
}

const char *pm_machine_str(pm_machine_t m)
{
    switch (m) {
    case PM_MACHINE_MACMINI:   return "Mac mini G4";
    case PM_MACHINE_POWERBOOK: return "PowerBook/iBook G4";
    default:                   return "unknown Mac";
    }
}
