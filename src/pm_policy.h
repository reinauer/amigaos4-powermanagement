/*
 * amigaos4-powermanagement — PowerPC G4 CPU power & thermal policy engine
 *
 * Pure portable C logic (compiled for both AmigaOS 4 PPC and host unit tests).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_POLICY_H
#define PM_POLICY_H

#include <stdint.h>

/* PowerPC PVR upper-16-bit CPU version codes */
#define PVR_VER_750     0x0008u
#define PVR_VER_7400    0x000cu
#define PVR_VER_7410    0x800cu
#define PVR_VER_7450    0x8000u
#define PVR_VER_7455    0x8001u
#define PVR_VER_7457    0x8002u
#define PVR_VER_7447A   0x8003u
#define PVR_VER_7448    0x8004u

/* MPC74xx HID0 power-management bits (PowerPC big-endian bit numbering) */
#define PM_HID0_DOZE    0x00800000u /* bit 8  (ignored on 7447A) */
#define PM_HID0_NAP     0x00400000u /* bit 9  */
#define PM_HID0_SLEEP   0x00200000u /* bit 10 */
#define PM_HID0_DPM     0x00100000u /* bit 11 (Dynamic Power Management) */

/* MPC7447A/7448 HID1 Dynamic Frequency Switching bits */
#define PM_HID1_DFS2    0x00400000u /* bit 9: divide core clock by 2 */
#define PM_HID1_DFS4    0x00200000u /* bit 10: divide core clock by 4 (7448 only) */

/* MAX6642 status register (0x02) flags */
#define MAX6642_STAT_BUSY   0x80u
#define MAX6642_STAT_LHIGH  0x40u
#define MAX6642_STAT_RHIGH  0x10u
#define MAX6642_STAT_OPEN   0x04u

/* Speed policy modes */
typedef enum {
    PM_SPEED_AUTO = 0,
    PM_SPEED_HIGH = 1,
    PM_SPEED_LOW  = 2
} pm_speed_mode_t;

/* Thermal watchdog states */
typedef enum {
    PM_THERM_NORMAL   = 0,
    PM_THERM_WARM     = 1,
    PM_THERM_CRITICAL = 2
} pm_therm_state_t;

/* CPU capabilities inferred from PVR and northbridge revision */
typedef struct {
    uint32_t pvr;
    uint32_t uninorth_rev;
    uint8_t  can_nap;
    uint8_t  can_dfs2;
    uint8_t  can_ictc;
    uint8_t  is_7447a;
} pm_cpu_caps_t;

/* Decoded MAX6642 sensor snapshot (temperatures in quarter-degrees C, e.g. 72.75C = 291) */
typedef struct {
    uint8_t  valid;
    uint8_t  mfg_id;
    uint8_t  status;
    uint8_t  config;
    uint8_t  local_limit_c;
    uint8_t  remote_limit_c;
    int32_t  local_c_x4;
    int32_t  remote_c_x4;
} pm_temp_reading_t;

/* Policy configuration */
typedef struct {
    pm_speed_mode_t speed_mode;
    uint8_t         nap_requested;
    uint8_t         throttle_enabled;
    int32_t         warn_c;       /* default 65 C */
    int32_t         crit_c;       /* default 75 C */
    int32_t         hysteresis_c; /* default 4 C */
} pm_policy_cfg_t;

/* Mutable policy runtime state */
typedef struct {
    pm_therm_state_t therm_state;
    uint8_t          dfs2_active;
    uint8_t          ictc_fi;       /* 0 = disabled, 1..255 = fetch interval */
    uint8_t          idle_streak;   /* consecutive high-idle intervals */
} pm_policy_state_t;

/* Output hardware action from a policy step */
typedef struct {
    uint8_t          want_dfs2;
    uint8_t          want_ictc_en;
    uint8_t          want_ictc_fi;
    pm_therm_state_t therm_state;
} pm_policy_action_t;

void pm_detect_cpu_caps(uint32_t pvr, uint32_t uninorth_rev, pm_cpu_caps_t *caps);
const char *pm_cpu_name(uint32_t pvr);

/* Decode MAX6642 integer + extended byte (upper 2 bits = 0.25 C increments) into C * 4 */
int32_t pm_decode_max6642_x4(uint8_t integer_byte, uint8_t ext_byte);

/* Compute HID0 with NAP+DPM enabled and DOZE/SLEEP cleared */
uint32_t pm_hid0_enable_nap(uint32_t hid0);

/* Compute ICTC register value from enable flag and 8-bit fetch interval */
uint32_t pm_encode_ictc(uint8_t enable, uint8_t fi);

/* Initialize default policy configuration and state */
void pm_policy_default_cfg(pm_policy_cfg_t *cfg);
void pm_policy_init_state(pm_policy_state_t *st);

/* Evaluate one control tick (idle_permille in 0..1000) */
void pm_policy_step(const pm_cpu_caps_t *caps,
                    const pm_policy_cfg_t *cfg,
                    const pm_temp_reading_t *temp,
                    uint32_t idle_permille,
                    pm_policy_state_t *st,
                    pm_policy_action_t *out);

const char *pm_speed_mode_str(pm_speed_mode_t mode);
const char *pm_therm_state_str(pm_therm_state_t st);

#endif /* PM_POLICY_H */
