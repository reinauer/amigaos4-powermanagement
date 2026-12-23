/*
 * amigaos4-powermanagement — Exec MsgPort IPC protocol
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PM_IPC_H
#define PM_IPC_H

#include <exec/ports.h>
#include <stdint.h>
#include "pm_policy.h"

#define PM_PORT_NAME "PowerMgr.port"

typedef enum {
    PM_CMD_STATUS = 1,
    PM_CMD_SET    = 2,
    PM_CMD_QUIT   = 3
} pm_ipc_cmd_t;

#define PM_SET_NAP      (1u << 0)
#define PM_SET_SPEED    (1u << 1)
#define PM_SET_WARN     (1u << 2)
#define PM_SET_CRIT     (1u << 3)
#define PM_SET_INTERVAL (1u << 4)
#define PM_SET_THROTTLE (1u << 5)

typedef struct {
    struct Message msg;
    uint32_t       cmd;
    uint32_t       set_mask;

    /* Set parameters */
    uint8_t        set_nap;
    uint8_t        set_speed;
    uint8_t        set_throttle;
    int32_t        set_warn_c;
    int32_t        set_crit_c;
    uint32_t       set_interval_s;

    /* Reply snapshot */
    int32_t          rc;
    pm_cpu_caps_t    caps;
    pm_policy_cfg_t  cfg;
    pm_policy_state_t state;
    pm_temp_reading_t temp;
    uint32_t         hid0;
    uint32_t         hid1;
    uint32_t         msscr0;
    uint32_t         ictc;
    uint64_t         cpu_hz;
    uint64_t         tb_hz;
    uint32_t         idle_permille;
    uint32_t         naps_per_sec;
    uint64_t         total_naps;
    uint32_t         uptime_secs;
    uint32_t         interval_secs;
    uint32_t         machine;       /* pm_machine_t */
} pm_ipc_msg_t;

#endif /* PM_IPC_H */
