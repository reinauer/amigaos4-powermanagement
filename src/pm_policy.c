/*
 * amigaos4-powermanagement — PowerPC G4 CPU power & thermal policy engine
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_policy.h"

void pm_detect_cpu_caps(uint32_t pvr, uint32_t uninorth_rev, pm_cpu_caps_t *caps)
{
    uint16_t ver = (uint16_t)(pvr >> 16);

    caps->pvr = pvr;
    caps->uninorth_rev = uninorth_rev;
    caps->can_nap = 0;
    caps->can_dfs2 = 0;
    caps->can_ictc = 0;
    caps->is_7447a = 0;
    caps->dfs2_locked = 0;

    switch (ver) {
    case PVR_VER_7447A:
        caps->is_7447a = 1;
        caps->can_dfs2 = 1;
        caps->can_ictc = 1;
        caps->can_nap  = 1;
        break;
    case PVR_VER_7448:
        caps->can_dfs2 = 1;
        caps->can_ictc = 1;
        caps->can_nap  = 1;
        break;
    case PVR_VER_7450:
    case PVR_VER_7455:
    case PVR_VER_7457:
    case PVR_VER_7400:
    case PVR_VER_7410:
    case PVR_VER_750:
        caps->can_ictc = 1;
        caps->can_nap  = 1;
        break;
    default:
        break;
    }

    /*
     * Linux arch/powerpc/platforms/powermac/feature.c:
     * UniNorth revisions <= 3 have a hardware erratum with CPU NAP.
     * uninorth_rev == 0 means non-Apple / not probed (do not block on non-Macs),
     * while 1..3 indicates early broken UniNorth 1.0.x.
     */
    if (uninorth_rev >= 1 && uninorth_rev <= 3) {
        caps->can_nap = 0;
    }
}

const char *pm_cpu_name(uint32_t pvr)
{
    uint16_t ver = (uint16_t)(pvr >> 16);
    switch (ver) {
    case PVR_VER_7447A: return "MPC7447A (G4)";
    case PVR_VER_7448:  return "MPC7448 (G4)";
    case PVR_VER_7457:  return "MPC7447/7457 (G4)";
    case PVR_VER_7455:  return "MPC7445/7455 (G4)";
    case PVR_VER_7450:  return "MPC7450/7451 (G4)";
    case PVR_VER_7410:  return "MPC7410 (G4)";
    case PVR_VER_7400:  return "MPC7400 (G4)";
    case PVR_VER_750:   return "PPC750 (G3)";
    default:            return "PowerPC";
    }
}

int32_t pm_decode_max6642_x4(uint8_t integer_byte, uint8_t ext_byte)
{
    /* MAX6642 temperature registers are unsigned 0..127 C (or up to 150 C)
     * with upper 2 bits of the extended register encoding 0.25 C steps. */
    int32_t whole = (int32_t)integer_byte;
    int32_t frac  = (int32_t)((ext_byte >> 6) & 0x03u);
    return whole * 4 + frac;
}

uint32_t pm_hid0_enable_nap(uint32_t hid0)
{
    hid0 &= ~(PM_HID0_DOZE | PM_HID0_SLEEP);
    hid0 |= (PM_HID0_NAP | PM_HID0_DPM);
    return hid0;
}

uint32_t pm_encode_ictc(uint8_t enable, uint8_t fi)
{
    if (!enable || fi == 0)
        return 0u;
    /* MPC7450 UM: ICTC[23:30] = FI (8 bits), ICTC[31] = E (bit 0) */
    return (((uint32_t)fi) << 1) | 1u;
}

void pm_policy_default_cfg(pm_policy_cfg_t *cfg)
{
    /*
     * Default to SPEED=HIGH (full clock with NAP idle; thermal watchdog still
     * drops to DFS2 half-clock above warn_c and ICTC above crit_c). Users can
     * opt into idle DFS2 downclocking via SPEED=AUTO or SPEED=LOW.
     */
    cfg->speed_mode       = PM_SPEED_HIGH;
    cfg->nap_requested    = 1;
    cfg->throttle_enabled = 1;
    cfg->warn_c           = 65;
    cfg->crit_c           = 75;
    cfg->hysteresis_c     = 4;
}

void pm_policy_init_state(pm_policy_state_t *st)
{
    st->therm_state = PM_THERM_NORMAL;
    st->dfs2_active = 0;
    st->ictc_fi     = 0;
    st->idle_streak = 0;
}

int32_t pm_temp_max_x4(const pm_temp_reading_t *t)
{
    int32_t m = (t->local_c_x4 >= t->remote_c_x4) ? t->local_c_x4 : t->remote_c_x4;
    if (t->has_remote2 && t->remote2_c_x4 > m)
        m = t->remote2_c_x4;
    if (t->has_aux && t->aux_c_x4 > m)
        m = t->aux_c_x4;
    return m;
}

int32_t pm_decode_adt7467_x4(uint8_t v, int twos_complement)
{
    int32_t c = twos_complement ? (int32_t)(int8_t)v : (int32_t)v - 64;
    return c * 4;
}

int32_t pm_decode_lm75_x4(uint8_t msb, uint8_t lsb)
{
    return (int32_t)(int8_t)msb * 4 + ((lsb & 0x80u) ? 2 : 0);
}

uint32_t pm_adt7467_rpm(uint16_t count)
{
    if (count == 0 || count == 0xffffu)
        return 0;
    return 5400000u / count;
}

void pm_policy_step(const pm_cpu_caps_t *caps,
                    const pm_policy_cfg_t *cfg,
                    const pm_temp_reading_t *temp,
                    uint32_t idle_permille,
                    pm_policy_state_t *st,
                    pm_policy_action_t *out)
{
    int32_t max_c_x4 = 0;
    int32_t warn_x4  = cfg->warn_c * 4;
    int32_t crit_x4  = cfg->crit_c * 4;
    int32_t hyst_x4  = cfg->hysteresis_c * 4;

    if (crit_x4 <= warn_x4)
        crit_x4 = warn_x4 + 20; /* enforce at least 5 C gap */
    if (hyst_x4 < 4)
        hyst_x4 = 4;

    /* 1. Update thermal watchdog state with hysteresis */
    if (temp && temp->valid) {
        max_c_x4 = pm_temp_max_x4(temp);

        switch (st->therm_state) {
        case PM_THERM_NORMAL:
            if (max_c_x4 >= crit_x4)
                st->therm_state = PM_THERM_CRITICAL;
            else if (max_c_x4 >= warn_x4)
                st->therm_state = PM_THERM_WARM;
            break;
        case PM_THERM_WARM:
            if (max_c_x4 >= crit_x4)
                st->therm_state = PM_THERM_CRITICAL;
            else if (max_c_x4 <= (warn_x4 - hyst_x4))
                st->therm_state = PM_THERM_NORMAL;
            break;
        case PM_THERM_CRITICAL:
            if (max_c_x4 <= (warn_x4 - hyst_x4))
                st->therm_state = PM_THERM_NORMAL;
            else if (max_c_x4 <= (crit_x4 - hyst_x4))
                st->therm_state = PM_THERM_WARM;
            break;
        }
    } else {
        st->therm_state = PM_THERM_NORMAL;
    }

    /* 2. Track sustained idle streak for AUTO DFS2 hysteresis */
    if (idle_permille >= 850u) {
        if (st->idle_streak < 10u)
            st->idle_streak++;
    } else if (idle_permille < 650u) {
        st->idle_streak = 0;
    }

    /* 3. Choose DFS2 state */
    uint8_t want_dfs2 = 0;
    if (caps->can_dfs2) {
        if (caps->dfs2_locked) {
            /* Never above the clock the firmware chose (see pm_policy.h) */
            want_dfs2 = 1;
        } else if (st->therm_state >= PM_THERM_WARM) {
            /* Thermal protection overrides AUTO and HIGH */
            want_dfs2 = 1;
        } else {
            switch (cfg->speed_mode) {
            case PM_SPEED_LOW:
                want_dfs2 = 1;
                break;
            case PM_SPEED_HIGH:
                want_dfs2 = 0;
                break;
            case PM_SPEED_AUTO:
            default:
                if (st->dfs2_active) {
                    /* Stay in half-speed while reasonably idle; ramp immediately on load */
                    want_dfs2 = (idle_permille >= 650u) ? 1 : 0;
                } else {
                    /* Enter half-speed after 2 consecutive high-idle ticks */
                    want_dfs2 = (st->idle_streak >= 2u) ? 1 : 0;
                }
                break;
            }
        }
    }

    /* 4. Choose ICTC emergency throttle */
    uint8_t want_ictc_en = 0;
    uint8_t want_ictc_fi = 0;
    if (caps->can_ictc && cfg->throttle_enabled &&
        st->therm_state == PM_THERM_CRITICAL) {
        want_ictc_en = 1;
        /* Escalate instruction-fetch throttling if temperature keeps climbing */
        if (max_c_x4 >= crit_x4 + 20) /* >= crit + 5 C */
            want_ictc_fi = 32;
        else
            want_ictc_fi = 16;
    }

    st->dfs2_active = want_dfs2;
    st->ictc_fi     = want_ictc_en ? want_ictc_fi : 0;

    out->want_dfs2    = want_dfs2;
    out->want_ictc_en = want_ictc_en;
    out->want_ictc_fi = want_ictc_fi;
    out->therm_state  = st->therm_state;
}

const char *pm_speed_mode_str(pm_speed_mode_t mode)
{
    switch (mode) {
    case PM_SPEED_AUTO: return "AUTO";
    case PM_SPEED_HIGH: return "HIGH";
    case PM_SPEED_LOW:  return "LOW";
    default:            return "UNKNOWN";
    }
}

const char *pm_therm_state_str(pm_therm_state_t st)
{
    switch (st) {
    case PM_THERM_NORMAL:   return "NORMAL";
    case PM_THERM_WARM:     return "WARM";
    case PM_THERM_CRITICAL: return "CRITICAL";
    default:                return "UNKNOWN";
    }
}
