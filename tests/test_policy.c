/*
 * Host unit tests for amigaos4-powermanagement policy & sensor decoding.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "../src/pm_policy.h"
#include "../src/pm_machine.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_cpu_caps(void)
{
    pm_cpu_caps_t c;

    /* Mac mini G4: MPC7447A rev 1.5 + Intrepid 0xD2 */
    pm_detect_cpu_caps(0x80030105u, 0x00d2u, &c);
    assert(c.is_7447a == 1);
    assert(c.can_nap  == 1);
    assert(c.can_dfs2 == 1);
    assert(c.can_ictc == 1);
    assert(strcmp(pm_cpu_name(0x80030105u), "MPC7447A (G4)") == 0);

    /* Broken UniNorth rev 3 must disable NAP */
    pm_detect_cpu_caps(0x80010201u, 0x0003u, &c);
    assert(c.can_nap  == 0);
    assert(c.can_dfs2 == 0);
    assert(c.can_ictc == 1);

    /* Non-Mac G4 (uninorth_rev == 0) still allows NAP */
    pm_detect_cpu_caps(0x80020100u, 0u, &c);
    assert(c.can_nap  == 1);
    assert(c.can_dfs2 == 0);

    /* Unknown / e500 / PA6T CPU disables G4-specific ops */
    pm_detect_cpu_caps(0x80210000u, 0u, &c);
    assert(c.can_nap  == 0);
    assert(c.can_dfs2 == 0);
    assert(c.can_ictc == 0);
}

static void test_max6642_decode(void)
{
    /* Observed Mac mini G4 readings */
    assert(pm_decode_max6642_x4(0x48, 0xc0) == 72 * 4 + 3); /* 72.75 C */
    assert(pm_decode_max6642_x4(0x32, 0x40) == 50 * 4 + 1); /* 50.25 C */
    assert(pm_decode_max6642_x4(0x28, 0x00) == 40 * 4 + 0); /* 40.00 C */
    assert(pm_decode_max6642_x4(0x3c, 0x80) == 60 * 4 + 2); /* 60.50 C */
    /* Lower 6 bits of ext byte are reserved and must be ignored */
    assert(pm_decode_max6642_x4(0x30, 0xff) == 48 * 4 + 3);
}

static void test_register_helpers(void)
{
    /* Observed AmigaOS 4 Mac mini G4 HID0: 0x8490c0bc (DOZE=1, NAP=0, DPM=1) */
    uint32_t h = pm_hid0_enable_nap(0x8490c0bcu);
    assert(h == 0x8450c0bcu);
    assert((h & PM_HID0_DOZE)  == 0);
    assert((h & PM_HID0_SLEEP) == 0);
    assert((h & PM_HID0_NAP)   != 0);
    assert((h & PM_HID0_DPM)   != 0);

    /* ICTC encoding */
    assert(pm_encode_ictc(0, 16) == 0u);
    assert(pm_encode_ictc(1, 0)  == 0u);
    assert(pm_encode_ictc(1, 16) == ((16u << 1) | 1u));
    assert(pm_encode_ictc(1, 32) == ((32u << 1) | 1u));
}

static void test_policy_auto_and_hysteresis(void)
{
    pm_cpu_caps_t caps;
    pm_policy_cfg_t cfg;
    pm_policy_state_t st;
    pm_temp_reading_t t;
    pm_policy_action_t act;

    pm_detect_cpu_caps(0x80030105u, 0x00d2u, &caps);
    pm_policy_default_cfg(&cfg);
    assert(cfg.speed_mode == PM_SPEED_HIGH);
    cfg.speed_mode = PM_SPEED_AUTO;
    pm_policy_init_state(&st);
    memset(&t, 0, sizeof(t));
    t.valid = 1;
    t.local_c_x4  = 50 * 4;
    t.remote_c_x4 = 45 * 4;

    /* Tick 1 at 90% idle: streak=1 -> still FULL speed */
    pm_policy_step(&caps, &cfg, &t, 900, &st, &act);
    assert(act.therm_state == PM_THERM_NORMAL);
    assert(act.want_dfs2 == 0);
    assert(act.want_ictc_en == 0);

    /* Tick 2 at 92% idle: streak=2 -> drop to HALF speed (DFS2=1) */
    pm_policy_step(&caps, &cfg, &t, 920, &st, &act);
    assert(act.want_dfs2 == 1);

    /* Tick 3 at 70% idle: stays in HALF speed due to hysteresis (>=650) */
    pm_policy_step(&caps, &cfg, &t, 700, &st, &act);
    assert(act.want_dfs2 == 1);

    /* Tick 4 at 40% idle (user opened app): immediately ramps to FULL speed */
    pm_policy_step(&caps, &cfg, &t, 400, &st, &act);
    assert(act.want_dfs2 == 0);

    /* Thermal WARM at 66 C forces DFS2=1 even under heavy load (10% idle) and HIGH mode */
    cfg.speed_mode = PM_SPEED_HIGH;
    t.local_c_x4 = 66 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_WARM);
    assert(act.want_dfs2 == 1);
    assert(act.want_ictc_en == 0);

    /* At 63 C (within 4 C hysteresis of 65 C), stays WARM */
    t.local_c_x4 = 63 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_WARM);
    assert(act.want_dfs2 == 1);

    /* At 61 C (<= 65 - 4), returns to NORMAL and HIGH mode restores FULL speed */
    t.local_c_x4 = 61 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_NORMAL);
    assert(act.want_dfs2 == 0);

    /* Thermal CRITICAL at 75 C forces DFS2=1 + ICTC FI=16 */
    t.local_c_x4 = 75 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_CRITICAL);
    assert(act.want_dfs2 == 1);
    assert(act.want_ictc_en == 1);
    assert(act.want_ictc_fi == 16);

    /* Severe overheat at 80 C escalates ICTC FI=32 */
    t.local_c_x4 = 80 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_CRITICAL);
    assert(act.want_ictc_fi == 32);

    /* Cooling to 70 C drops from CRITICAL to WARM (ICTC off, DFS2 stays on) */
    t.local_c_x4 = 70 * 4;
    pm_policy_step(&caps, &cfg, &t, 100, &st, &act);
    assert(act.therm_state == PM_THERM_WARM);
    assert(act.want_dfs2 == 1);
    assert(act.want_ictc_en == 0);
}

static void test_dfs2_locked(void)
{
    pm_cpu_caps_t c;
    pm_policy_cfg_t cfg;
    pm_policy_state_t st;
    pm_policy_action_t act;
    pm_temp_reading_t t;

    pm_detect_cpu_caps(0x80030102u, 0x00d2u, &c); /* PowerBook5,7 */
    assert(c.dfs2_locked == 0);
    c.dfs2_locked = 1;
    pm_policy_default_cfg(&cfg);
    pm_policy_init_state(&st);
    memset(&t, 0, sizeof(t));
    cfg.speed_mode = PM_SPEED_HIGH;
    pm_policy_step(&c, &cfg, &t, 0, &st, &act);
    assert(act.want_dfs2 == 1);
    cfg.speed_mode = PM_SPEED_AUTO;
    pm_policy_step(&c, &cfg, &t, 0, &st, &act);
    assert(act.want_dfs2 == 1);
}

static void test_powerbook_sensors(void)
{
    pm_temp_reading_t t;

    /* PowerBook5,7: 0x31 0x32 0x2e two's complement = 49, 50, 46 C */
    assert(pm_decode_adt7467_x4(0x31, 1) == 49 * 4);
    assert(pm_decode_adt7467_x4(0xf6, 1) == -10 * 4);
    assert(pm_decode_adt7467_x4(0x71, 0) == 49 * 4);
    assert(pm_decode_lm75_x4(0x24, 0x00) == 36 * 4);
    assert(pm_decode_lm75_x4(0x24, 0x80) == 36 * 4 + 2);
    assert(pm_adt7467_rpm(0xffff) == 0);
    assert(pm_adt7467_rpm(2700) == 2000);

    memset(&t, 0, sizeof(t));
    t.valid = 1;
    t.local_c_x4 = 50 * 4;
    t.remote_c_x4 = 49 * 4;
    assert(pm_temp_max_x4(&t) == 50 * 4);
    t.has_remote2 = 1;
    t.remote2_c_x4 = 70 * 4;
    assert(pm_temp_max_x4(&t) == 70 * 4);
    t.has_aux = 1;
    t.aux_c_x4 = 80 * 4;
    assert(pm_temp_max_x4(&t) == 80 * 4);
}

static void test_machine(void)
{
    assert(pm_machine_from_gpu(0x1002, 0x5962) == PM_MACHINE_MACMINI);   /* Mac mini G4 */
    assert(pm_machine_from_gpu(0x1002, 0x4e50) == PM_MACHINE_POWERBOOK); /* PowerBook5,4..5,7 */
    assert(pm_machine_from_gpu(0x1002, 0x5c63) == PM_MACHINE_POWERBOOK); /* iBook G4 */
    assert(pm_machine_from_gpu(0x1002, 0x5960) == PM_MACHINE_UNKNOWN);
    assert(pm_machine_from_gpu(0x10de, 0x5962) == PM_MACHINE_UNKNOWN);
}

int main(void)
{
    test_cpu_caps();
    test_machine();
    test_dfs2_locked();
    test_powerbook_sensors();
    test_max6642_decode();
    test_register_helpers();
    test_policy_auto_and_hysteresis();
    printf("All amigaos4-powermanagement policy tests passed!\n");
    return 0;
}
