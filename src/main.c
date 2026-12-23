/*
 * amigaos4-powermanagement — PowerMgr daemon and CLI for AmigaOS 4.1
 *
 * Provides MPC7447A/G4 CPU NAP idle power management, Dynamic Frequency
 * Switching (HID1[DFS2]), MAX6642 PMU I2C thermal monitoring, and thermal
 * watchdog protection (DFS2 + ICTC throttling) for Apple Mac mini G4 and
 * compatible PowerPC G4 systems running AmigaOS 4.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_cpu.h"
#include "pm_i2c.h"
#include "pm_ipc.h"
#include "pm_policy.h"

#include <devices/timer.h>
#include <dos/dos.h>
#include <exec/exec.h>
#include <exec/exectags.h>
#include <proto/dos.h>
#include <proto/exec.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>

static const char verstag[] __attribute__((used)) =
    "$VER: PowerMgr 1.1 (23.12.2026) AmigaOS 4 PowerPC G4 Power Management";
static const char stack_cookie[] __attribute__((used)) = "$STACK: 65536";

#define ARGS_TEMPLATE \
    "STATUS/S,TEMP/S,DAEMON/S,NAP/K,SPEED/K,THROTTLE/K,WARN/K/N,CRIT/K/N,INTERVAL/K/N,QUIET/S,QUIT/S"

enum {
    ARG_STATUS = 0,
    ARG_TEMP,
    ARG_DAEMON,
    ARG_NAP,
    ARG_SPEED,
    ARG_THROTTLE,
    ARG_WARN,
    ARG_CRIT,
    ARG_INTERVAL,
    ARG_QUIET,
    ARG_QUIT,
    ARG_COUNT
};

typedef struct {
    volatile uint32_t stop_idle;
    volatile uint32_t nap_enabled;
    volatile uint32_t nap_ticks_32;
    volatile uint32_t nap_count_32;
    struct Task      *parent_task;
    uint32_t          parent_done_mask;
    struct Task      *idle_task;
} idle_ctx_t;

static void idle_worker_entry(idle_ctx_t *ctx)
{
    while (!ctx->stop_idle) {
        if (!ctx->nap_enabled) {
            IExec->Wait(SIGBREAKF_CTRL_C | SIGBREAKF_CTRL_D);
            continue;
        }
        uint32_t dt = pm_cpu_nap_once();
        ctx->nap_ticks_32 += dt;
        ctx->nap_count_32 += 1u;
    }

    /* Race-free AmigaOS task exit handshake */
    IExec->Forbid();
    IExec->Signal(ctx->parent_task, ctx->parent_done_mask);
}

static void format_temp_x4(int32_t x4, char *buf, size_t sz)
{
    int32_t neg = (x4 < 0);
    int32_t a = neg ? -x4 : x4;
    int32_t whole = a / 4;
    int32_t frac = (a % 4) * 25;
    snprintf(buf, sz, "%s%ld.%02ld C", neg ? "-" : "", (long)whole, (long)frac);
}

static void print_temp_line(const pm_temp_reading_t *t, pm_machine_t machine)
{
    if (!t || !t->valid) {
        if (machine == PM_MACHINE_POWERBOOK)
            printf("ADT7467: not detected\n");
        else if (machine != PM_MACHINE_MACMINI)
            printf("none (unknown Mac: not probed)\n");
        else
            printf("MAX6642: not detected\n");
        return;
    }
    char loc_s[24], rem_s[24];
    format_temp_x4(t->local_c_x4, loc_s, sizeof(loc_s));
    format_temp_x4(t->remote_c_x4, rem_s, sizeof(rem_s));

    if (t->chip == PM_CHIP_ADT7467) {
        char rem2_s[24], aux_s[24];
        printf("ADT7467 Remote 1: %s | Local: %s", rem_s, loc_s);
        if (t->has_remote2) {
            format_temp_x4(t->remote2_c_x4, rem2_s, sizeof(rem2_s));
            printf(" | Remote 2: %s", rem2_s);
        }
        if (t->has_fan) {
            if (t->fan_rpm)
                printf(" | Fan: %lu rpm", (unsigned long)t->fan_rpm);
            else
                printf(" | Fan: stopped");
        }
        if (t->has_aux) {
            format_temp_x4(t->aux_c_x4, aux_s, sizeof(aux_s));
            printf(" | LM75: %s", aux_s);
        }
        printf("\n");
        return;
    }

    const char *alarm = "OK";
    if ((t->status & MAX6642_STAT_LHIGH) && (t->status & MAX6642_STAT_RHIGH))
        alarm = "ALARM(LOCAL+REMOTE)";
    else if (t->status & MAX6642_STAT_LHIGH)
        alarm = "ALARM(LOCAL)";
    else if (t->status & MAX6642_STAT_RHIGH)
        alarm = "ALARM(REMOTE)";

    printf("MAX6642 Local: %s (lim %u C) | Remote: %s (lim %u C) | %s\n",
           loc_s, (unsigned)t->local_limit_c,
           rem_s, (unsigned)t->remote_limit_c,
           alarm);
}

static void print_full_status(const pm_ipc_msg_t *s, int daemon_running)
{
    uint32_t base_mhz = (uint32_t)(s->cpu_hz / 1000000ull);
    uint32_t eff_mhz  = (s->hid1 & PM_HID1_DFS2) ? (base_mhz / 2u) : base_mhz;
    uint32_t rev_maj  = (s->caps.pvr >> 8) & 0xffu;
    uint32_t rev_min  = s->caps.pvr & 0xffu;

    printf("PowerMgr Status (%s)\n", daemon_running ? "daemon running" : "daemon not running");
    printf("  CPU      : %s rev %lu.%lu (PVR 0x%08lx)",
           pm_cpu_name(s->caps.pvr), (unsigned long)rev_maj, (unsigned long)rev_min,
           (unsigned long)s->caps.pvr);
    if (s->caps.uninorth_rev)
        printf(", UniNorth/Intrepid 0x%02lx", (unsigned long)s->caps.uninorth_rev);
    printf("\n");
    printf("  Machine  : %s\n", pm_machine_str((pm_machine_t)s->machine));

    if (base_mhz > 0) {
        printf("  Clock    : %lu MHz (base %lu MHz, DFS2=%s, mode=%s%s)\n",
               (unsigned long)eff_mhz, (unsigned long)base_mhz,
               (s->hid1 & PM_HID1_DFS2) ? "HALF" : "FULL",
               pm_speed_mode_str(s->cfg.speed_mode),
               s->caps.dfs2_locked ? ", half clock kept as the firmware set it" : "");
    } else {
        printf("  Clock    : DFS2=%s (mode=%s)\n",
               (s->hid1 & PM_HID1_DFS2) ? "HALF" : "FULL",
               pm_speed_mode_str(s->cfg.speed_mode));
    }

    printf("  HID0     : 0x%08lx (DOZE=%u NAP=%u SLEEP=%u DPM=%u)\n",
           (unsigned long)s->hid0,
           (unsigned)((s->hid0 >> 23) & 1u),
           (unsigned)((s->hid0 >> 22) & 1u),
           (unsigned)((s->hid0 >> 21) & 1u),
           (unsigned)((s->hid0 >> 20) & 1u));
    printf("  HID1/ICTC: HID1=0x%08lx  MSSCR0=0x%08lx  ICTC=0x%08lx (%s)\n",
           (unsigned long)s->hid1, (unsigned long)s->msscr0, (unsigned long)s->ictc,
           (s->ictc & 1u) ? "THROTTLED" : "OFF");

    if (daemon_running) {
        printf("  NAP Idle : %s (%lu.%lu%% idle, %lu naps/s, %llu total naps)\n",
               (s->cfg.nap_requested && s->caps.can_nap) ? "ON" : "OFF",
               (unsigned long)(s->idle_permille / 10u),
               (unsigned long)(s->idle_permille % 10u),
               (unsigned long)s->naps_per_sec,
               (unsigned long long)s->total_naps);
        printf("  Thermal  : %s (warn=%ld C, crit=%ld C, throttle=%s, poll=%lus, uptime=%lus)\n",
               pm_therm_state_str(s->state.therm_state),
               (long)s->cfg.warn_c, (long)s->cfg.crit_c,
               s->cfg.throttle_enabled ? "ON" : "OFF",
               (unsigned long)s->interval_secs,
               (unsigned long)s->uptime_secs);
    }
    printf("  Sensors  : ");
    print_temp_line(&s->temp, (pm_machine_t)s->machine);
}

static int parse_on_off(const char *s, uint8_t *out)
{
    if (!s) return 0;
    if (strcasecmp(s, "ON") == 0 || strcasecmp(s, "1") == 0 || strcasecmp(s, "YES") == 0) {
        *out = 1;
        return 1;
    }
    if (strcasecmp(s, "OFF") == 0 || strcasecmp(s, "0") == 0 || strcasecmp(s, "NO") == 0) {
        *out = 0;
        return 1;
    }
    return 0;
}

static int parse_speed(const char *s, uint8_t *out)
{
    if (!s) return 0;
    if (strcasecmp(s, "AUTO") == 0) { *out = PM_SPEED_AUTO; return 1; }
    if (strcasecmp(s, "HIGH") == 0 || strcasecmp(s, "FULL") == 0) { *out = PM_SPEED_HIGH; return 1; }
    if (strcasecmp(s, "LOW") == 0  || strcasecmp(s, "HALF") == 0) { *out = PM_SPEED_LOW;  return 1; }
    return 0;
}

/* Send an IPC command to a running PowerMgr daemon; returns 1 if daemon answered */
static int send_ipc_cmd(pm_ipc_msg_t *msg)
{
    struct MsgPort *reply_port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    if (!reply_port)
        return 0;

    msg->msg.mn_Node.ln_Type = NT_MESSAGE;
    msg->msg.mn_Length       = sizeof(*msg);
    msg->msg.mn_ReplyPort    = reply_port;

    IExec->Forbid();
    struct MsgPort *target = IExec->FindPort(PM_PORT_NAME);
    if (target) {
        IExec->PutMsg(target, &msg->msg);
    }
    IExec->Permit();

    if (!target) {
        IExec->FreeSysObject(ASOT_PORT, reply_port);
        return 0;
    }

    IExec->WaitPort(reply_port);
    (void)IExec->GetMsg(reply_port);
    IExec->FreeSysObject(ASOT_PORT, reply_port);
    return 1;
}

static void fill_snapshot(pm_ipc_msg_t *out,
                          const pm_cpu_caps_t *caps,
                          const pm_policy_cfg_t *cfg,
                          const pm_policy_state_t *st,
                          const pm_temp_reading_t *temp,
                          uint64_t cpu_hz,
                          uint64_t tb_hz,
                          uint32_t idle_permille,
                          uint32_t naps_per_sec,
                          uint64_t total_naps,
                          uint32_t uptime_secs,
                          uint32_t interval_secs)
{
    pm_cpu_regs_t regs;
    pm_cpu_read_regs(&regs);

    out->rc            = 0;
    out->caps          = *caps;
    out->cfg           = *cfg;
    out->state         = *st;
    out->temp          = *temp;
    out->hid0          = regs.hid0;
    out->hid1          = regs.hid1;
    out->msscr0        = regs.msscr0;
    out->ictc          = regs.ictc;
    out->cpu_hz        = cpu_hz;
    out->tb_hz         = tb_hz;
    out->idle_permille = idle_permille;
    out->naps_per_sec  = naps_per_sec;
    out->total_naps    = total_naps;
    out->uptime_secs   = uptime_secs;
    out->interval_secs = interval_secs;
    out->machine       = (uint32_t)pm_machine();
}

static void query_cpu_clocks(uint64_t *cpu_hz, uint64_t *tb_hz)
{
    uint64 c = 0, tb = 0;
    IExec->GetCPUInfoTags(
        GCIT_ProcessorSpeed, &c,
        GCIT_TimeBaseSpeed,  &tb,
        TAG_DONE);
    *cpu_hz = (uint64_t)c;
    *tb_hz  = (tb >= 1000000ull) ? (uint64_t)tb : 41600000ull;
}

/* pm_sensor_init() must have run: it finds the machine */
static void lock_dfs2_if_needed(pm_cpu_caps_t *caps, uint32_t boot_hid1)
{
    if (caps->can_dfs2 && pm_machine() != PM_MACHINE_MACMINI &&
        (boot_hid1 & PM_HID1_DFS2))
        caps->dfs2_locked = 1;
}

static int run_daemon(const pm_policy_cfg_t *init_cfg, uint32_t interval_secs, int quiet)
{
    pm_cpu_regs_t orig_regs;
    pm_cpu_caps_t caps;
    pm_policy_cfg_t cfg = *init_cfg;
    pm_policy_state_t st;
    pm_temp_reading_t temp;
    uint64_t cpu_hz = 0, tb_hz = 0;
    int has_sensor = 0;

    query_cpu_clocks(&cpu_hz, &tb_hz);
    pm_cpu_read_regs(&orig_regs);
    pm_detect_cpu_caps(orig_regs.pvr, orig_regs.uninorth_rev, &caps);
    pm_policy_init_state(&st);
    memset(&temp, 0, sizeof(temp));

    has_sensor = pm_sensor_init(tb_hz);
    if (has_sensor)
        pm_sensor_read(&temp);
    lock_dfs2_if_needed(&caps, orig_regs.hid1);

    /* Ensure single instance and publish IPC port */
    struct MsgPort *ipc_port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    if (!ipc_port) {
        fprintf(stderr, "PowerMgr: failed to allocate IPC MsgPort\n");
        return RETURN_FAIL;
    }

    IExec->Forbid();
    if (IExec->FindPort(PM_PORT_NAME) != NULL) {
        IExec->Permit();
        IExec->FreeSysObject(ASOT_PORT, ipc_port);
        if (!quiet)
            printf("PowerMgr: daemon is already running.\n");
        return RETURN_OK;
    }
    ipc_port->mp_Node.ln_Name = (STRPTR)PM_PORT_NAME;
    ipc_port->mp_Node.ln_Pri  = 0;
    IExec->AddPort(ipc_port);
    IExec->Permit();

    /* Open timer.device for clean periodic wakeups */
    struct MsgPort *timer_port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    struct TimeRequest *timer_req = NULL;
    int timer_open = 0;
    int timer_pending = 0;

    if (timer_port) {
        timer_req = (struct TimeRequest *)IExec->AllocSysObjectTags(
            ASOT_IOREQUEST,
            ASOIOR_Size, sizeof(struct TimeRequest),
            ASOIOR_ReplyPort, timer_port,
            TAG_DONE);
    }
    if (timer_req &&
        IExec->OpenDevice(TIMERNAME, UNIT_VBLANK, (struct IORequest *)timer_req, 0) == 0) {
        timer_open = 1;
    } else {
        fprintf(stderr, "PowerMgr: failed to open timer.device\n");
        IExec->Forbid();
        IExec->RemPort(ipc_port);
        IExec->Permit();
        if (timer_req)  IExec->FreeSysObject(ASOT_IOREQUEST, timer_req);
        if (timer_port) IExec->FreeSysObject(ASOT_PORT, timer_port);
        IExec->FreeSysObject(ASOT_PORT, ipc_port);
        return RETURN_FAIL;
    }

    /* Prepare and spawn priority -127 NAP idle worker task */
    idle_ctx_t idle_ctx;
    memset(&idle_ctx, 0, sizeof(idle_ctx));
    BYTE done_sig = IExec->AllocSignal(-1);
    int idle_spawned = 0;

    if (caps.can_nap && done_sig != -1) {
        idle_ctx.parent_task      = IExec->FindTask(NULL);
        idle_ctx.parent_done_mask = 1u << (uint32_t)done_sig;
        idle_ctx.nap_enabled      = cfg.nap_requested ? 1u : 0u;

        if (cfg.nap_requested) {
            pm_cpu_write_hid0(pm_hid0_enable_nap(orig_regs.hid0));
        }

        idle_ctx.idle_task = IExec->CreateTaskTags(
            "PowerMgr.idle", -127,
            (CONST_APTR)idle_worker_entry, 8192,
            AT_Param1,    (uint32)&idle_ctx,
            CT_LockStack, TRUE,
            TAG_DONE);
        if (idle_ctx.idle_task) {
            idle_spawned = 1;
        } else {
            pm_cpu_write_hid0(orig_regs.hid0);
        }
    }

    if (!quiet) {
        printf("PowerMgr 1.1 started (%s, %s, %lu MHz, NAP=%s, DFS2=%s, sensor=%s)\n",
               pm_machine_str(pm_machine()), pm_cpu_name(orig_regs.pvr),
               (unsigned long)(cpu_hz / 1000000ull),
               (idle_spawned && cfg.nap_requested) ? "ON" : "OFF",
               caps.can_dfs2 ? pm_speed_mode_str(cfg.speed_mode) : "N/A",
               !has_sensor ? "none" : pm_machine() == PM_MACHINE_POWERBOOK ? "ADT7467" : "MAX6642");
        fflush(stdout);
    }

    /* Apply initial policy step immediately */
    uint8_t cur_dfs2 = (orig_regs.hid1 & PM_HID1_DFS2) ? 1 : 0;
    uint32_t cur_ictc = orig_regs.ictc;
    {
        pm_policy_action_t act;
        pm_policy_step(&caps, &cfg, &temp, 0, &st, &act);
        if (caps.can_dfs2 && act.want_dfs2 != cur_dfs2) {
            pm_cpu_set_dfs2(act.want_dfs2);
            cur_dfs2 = act.want_dfs2;
        }
        uint32_t want_ictc = pm_encode_ictc(act.want_ictc_en, act.want_ictc_fi);
        if (caps.can_ictc && want_ictc != cur_ictc) {
            pm_cpu_write_ictc(want_ictc);
            cur_ictc = want_ictc;
        }
    }

    /* Arm periodic timer */
    timer_req->Request.io_Command = TR_ADDREQUEST;
    timer_req->Time.Seconds       = interval_secs;
    timer_req->Time.Microseconds  = 0;
    IExec->SendIO((struct IORequest *)timer_req);
    timer_pending = 1;

    uint32_t prev_tb       = pm_read_tbl();
    uint32_t prev_nap_tb   = idle_ctx.nap_ticks_32;
    uint32_t prev_nap_cnt  = idle_ctx.nap_count_32;
    uint32_t idle_permille = 0;
    uint32_t naps_per_sec  = 0;
    uint64_t total_naps    = 0;
    uint32_t uptime_secs   = 0;

    uint32_t ipc_mask   = 1u << ipc_port->mp_SigBit;
    uint32_t timer_mask = 1u << timer_port->mp_SigBit;
    int running = 1;

    while (running) {
        uint32_t sigs = IExec->Wait(ipc_mask | timer_mask | SIGBREAKF_CTRL_C);

        if (sigs & SIGBREAKF_CTRL_C) {
            running = 0;
        }

        if (sigs & timer_mask) {
            if (IExec->CheckIO((struct IORequest *)timer_req)) {
                (void)IExec->WaitIO((struct IORequest *)timer_req);
                timer_pending = 0;

                uint32_t now_tb      = pm_read_tbl();
                uint32_t now_nap_tb  = idle_ctx.nap_ticks_32;
                uint32_t now_nap_cnt = idle_ctx.nap_count_32;

                uint32_t dt_wall = (uint32_t)(now_tb - prev_tb);
                uint32_t dt_nap  = (uint32_t)(now_nap_tb - prev_nap_tb);
                uint32_t dnaps   = (uint32_t)(now_nap_cnt - prev_nap_cnt);

                prev_tb      = now_tb;
                prev_nap_tb  = now_nap_tb;
                prev_nap_cnt = now_nap_cnt;
                total_naps  += dnaps;
                uptime_secs += interval_secs;

                if (dt_wall > 0 && idle_spawned && cfg.nap_requested) {
                    uint64_t pm = ((uint64_t)dt_nap * 1000ull) / (uint64_t)dt_wall;
                    idle_permille = (pm > 1000ull) ? 1000u : (uint32_t)pm;
                    naps_per_sec  = (interval_secs > 0) ? (dnaps / interval_secs) : dnaps;
                } else {
                    idle_permille = 0;
                    naps_per_sec  = 0;
                }

                if (has_sensor) {
                    pm_sensor_read(&temp);
                }

                pm_policy_action_t act;
                pm_policy_step(&caps, &cfg, &temp, idle_permille, &st, &act);

                if (caps.can_dfs2 && act.want_dfs2 != cur_dfs2) {
                    pm_cpu_set_dfs2(act.want_dfs2);
                    cur_dfs2 = act.want_dfs2;
                }
                uint32_t want_ictc = pm_encode_ictc(act.want_ictc_en, act.want_ictc_fi);
                if (caps.can_ictc && want_ictc != cur_ictc) {
                    pm_cpu_write_ictc(want_ictc);
                    cur_ictc = want_ictc;
                }

                if (running) {
                    timer_req->Request.io_Command = TR_ADDREQUEST;
                    timer_req->Time.Seconds       = interval_secs;
                    timer_req->Time.Microseconds  = 0;
                    IExec->SendIO((struct IORequest *)timer_req);
                    timer_pending = 1;
                }
            }
        }

        if (sigs & ipc_mask) {
            pm_ipc_msg_t *m;
            while ((m = (pm_ipc_msg_t *)IExec->GetMsg(ipc_port)) != NULL) {
                if (m->cmd == PM_CMD_QUIT) {
                    running = 0;
                    fill_snapshot(m, &caps, &cfg, &st, &temp, cpu_hz, tb_hz,
                                  idle_permille, naps_per_sec, total_naps,
                                  uptime_secs, interval_secs);
                } else if (m->cmd == PM_CMD_SET) {
                    if (m->set_mask & PM_SET_NAP) {
                        cfg.nap_requested = m->set_nap ? 1 : 0;
                        if (idle_spawned) {
                            if (cfg.nap_requested) {
                                pm_cpu_write_hid0(pm_hid0_enable_nap(orig_regs.hid0));
                                idle_ctx.nap_enabled = 1;
                                IExec->Signal(idle_ctx.idle_task, SIGBREAKF_CTRL_D);
                            } else {
                                idle_ctx.nap_enabled = 0;
                                pm_cpu_write_hid0(orig_regs.hid0);
                            }
                        }
                    }
                    if (m->set_mask & PM_SET_SPEED) {
                        cfg.speed_mode = (pm_speed_mode_t)m->set_speed;
                    }
                    if (m->set_mask & PM_SET_THROTTLE) {
                        cfg.throttle_enabled = m->set_throttle ? 1 : 0;
                    }
                    if (m->set_mask & PM_SET_WARN) {
                        cfg.warn_c = m->set_warn_c;
                    }
                    if (m->set_mask & PM_SET_CRIT) {
                        cfg.crit_c = m->set_crit_c;
                    }
                    if (m->set_mask & PM_SET_INTERVAL) {
                        if (m->set_interval_s >= 1 && m->set_interval_s <= 60)
                            interval_secs = m->set_interval_s;
                    }
                    /* Re-evaluate policy immediately */
                    pm_policy_action_t act;
                    pm_policy_step(&caps, &cfg, &temp, idle_permille, &st, &act);
                    if (caps.can_dfs2 && act.want_dfs2 != cur_dfs2) {
                        pm_cpu_set_dfs2(act.want_dfs2);
                        cur_dfs2 = act.want_dfs2;
                    }
                    uint32_t want_ictc = pm_encode_ictc(act.want_ictc_en, act.want_ictc_fi);
                    if (caps.can_ictc && want_ictc != cur_ictc) {
                        pm_cpu_write_ictc(want_ictc);
                        cur_ictc = want_ictc;
                    }
                    fill_snapshot(m, &caps, &cfg, &st, &temp, cpu_hz, tb_hz,
                                  idle_permille, naps_per_sec, total_naps,
                                  uptime_secs, interval_secs);
                } else {
                    /* PM_CMD_STATUS */
                    if (has_sensor)
                        pm_sensor_read(&temp);
                    fill_snapshot(m, &caps, &cfg, &st, &temp, cpu_hz, tb_hz,
                                  idle_permille, naps_per_sec, total_naps,
                                  uptime_secs, interval_secs);
                }
                IExec->ReplyMsg(&m->msg);
            }
        }
    }

    /* Clean teardown: stop idle task, restore original hardware registers */
    if (idle_spawned) {
        idle_ctx.nap_enabled = 0;
        idle_ctx.stop_idle   = 1;
        __sync_synchronize();
        IExec->Signal(idle_ctx.idle_task, SIGBREAKF_CTRL_C);
        IExec->Wait(idle_ctx.parent_done_mask);
    }
    if (done_sig != -1) {
        IExec->FreeSignal(done_sig);
    }

    if (caps.can_ictc)
        pm_cpu_write_ictc(orig_regs.ictc);
    if (caps.can_dfs2)
        pm_cpu_set_dfs2((orig_regs.hid1 & PM_HID1_DFS2) ? 1 : 0);
    if (caps.can_nap)
        pm_cpu_write_hid0(orig_regs.hid0);

    if (timer_pending) {
        IExec->AbortIO((struct IORequest *)timer_req);
        (void)IExec->WaitIO((struct IORequest *)timer_req);
    }
    if (timer_open) {
        IExec->CloseDevice((struct IORequest *)timer_req);
    }
    IExec->FreeSysObject(ASOT_IOREQUEST, timer_req);
    IExec->FreeSysObject(ASOT_PORT, timer_port);

    /* Unpublish port and reply to any straggler messages */
    IExec->Forbid();
    IExec->RemPort(ipc_port);
    pm_ipc_msg_t *m;
    while ((m = (pm_ipc_msg_t *)IExec->GetMsg(ipc_port)) != NULL) {
        m->rc = -1;
        IExec->ReplyMsg(&m->msg);
    }
    IExec->Permit();
    IExec->FreeSysObject(ASOT_PORT, ipc_port);

    if (!quiet) {
        printf("PowerMgr stopped cleanly; restored HID0=0x%08lx HID1_DFS2=%u ICTC=0x%08lx.\n",
               (unsigned long)orig_regs.hid0,
               (unsigned)((orig_regs.hid1 & PM_HID1_DFS2) ? 1 : 0),
               (unsigned long)orig_regs.ictc);
    }
    return RETURN_OK;
}

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    int32 args[ARG_COUNT];
    memset(args, 0, sizeof(args));
    struct RDArgs *rda = IDOS->ReadArgs(ARGS_TEMPLATE, args, NULL);
    if (!rda) {
        IDOS->PrintFault(IDOS->IoErr(), "PowerMgr");
        return RETURN_ERROR;
    }

    int opt_status = args[ARG_STATUS] != 0;
    int opt_temp   = args[ARG_TEMP]   != 0;
    int opt_daemon = args[ARG_DAEMON] != 0;
    int opt_quiet  = args[ARG_QUIET]  != 0;
    int opt_quit   = args[ARG_QUIT]   != 0;

    pm_policy_cfg_t cfg;
    pm_policy_default_cfg(&cfg);
    uint32_t interval_secs = 2;
    uint32_t set_mask = 0;

    if (args[ARG_NAP]) {
        uint8_t v = 0;
        if (!parse_on_off((const char *)args[ARG_NAP], &v)) {
            fprintf(stderr, "PowerMgr: NAP must be ON or OFF\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        cfg.nap_requested = v;
        set_mask |= PM_SET_NAP;
    }
    if (args[ARG_SPEED]) {
        uint8_t v = 0;
        if (!parse_speed((const char *)args[ARG_SPEED], &v)) {
            fprintf(stderr, "PowerMgr: SPEED must be AUTO, HIGH, or LOW\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        cfg.speed_mode = (pm_speed_mode_t)v;
        set_mask |= PM_SET_SPEED;
    }
    if (args[ARG_THROTTLE]) {
        uint8_t v = 0;
        if (!parse_on_off((const char *)args[ARG_THROTTLE], &v)) {
            fprintf(stderr, "PowerMgr: THROTTLE must be ON or OFF\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        cfg.throttle_enabled = v;
        set_mask |= PM_SET_THROTTLE;
    }
    if (args[ARG_WARN]) {
        int32_t w = *(int32 *)args[ARG_WARN];
        if (w < 40 || w > 95) {
            fprintf(stderr, "PowerMgr: WARN must be 40..95 C\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        cfg.warn_c = w;
        set_mask |= PM_SET_WARN;
    }
    if (args[ARG_CRIT]) {
        int32_t c = *(int32 *)args[ARG_CRIT];
        if (c < 50 || c > 105) {
            fprintf(stderr, "PowerMgr: CRIT must be 50..105 C\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        cfg.crit_c = c;
        set_mask |= PM_SET_CRIT;
    }
    if (args[ARG_INTERVAL]) {
        int32_t iv = *(int32 *)args[ARG_INTERVAL];
        if (iv < 1 || iv > 60) {
            fprintf(stderr, "PowerMgr: INTERVAL must be 1..60 seconds\n");
            IDOS->FreeArgs(rda);
            return RETURN_ERROR;
        }
        interval_secs = (uint32_t)iv;
        set_mask |= PM_SET_INTERVAL;
    }

    IDOS->FreeArgs(rda);

    if (opt_quit) {
        pm_ipc_msg_t m;
        memset(&m, 0, sizeof(m));
        m.cmd = PM_CMD_QUIT;
        if (send_ipc_cmd(&m)) {
            if (!opt_quiet)
                printf("PowerMgr: daemon stopped.\n");
            return RETURN_OK;
        }
        if (!opt_quiet)
            printf("PowerMgr: daemon is not running.\n");
        return RETURN_WARN;
    }

    if (opt_temp) {
        pm_ipc_msg_t m;
        memset(&m, 0, sizeof(m));
        m.cmd = PM_CMD_STATUS;
        if (send_ipc_cmd(&m)) {
            print_temp_line(&m.temp, (pm_machine_t)m.machine);
            return RETURN_OK;
        }
        uint64_t cpu_hz = 0, tb_hz = 0;
        pm_temp_reading_t t;
        query_cpu_clocks(&cpu_hz, &tb_hz);
        memset(&t, 0, sizeof(t));
        if (pm_sensor_init(tb_hz))
            pm_sensor_read(&t);
        print_temp_line(&t, pm_machine());
        return t.valid ? RETURN_OK : RETURN_WARN;
    }

    if (opt_status) {
        pm_ipc_msg_t m;
        memset(&m, 0, sizeof(m));
        m.cmd = PM_CMD_STATUS;
        if (send_ipc_cmd(&m)) {
            print_full_status(&m, 1);
            return RETURN_OK;
        }
        /* Direct live readout without daemon */
        pm_cpu_regs_t regs;
        pm_cpu_caps_t caps;
        pm_policy_state_t st;
        pm_temp_reading_t t;
        uint64_t cpu_hz = 0, tb_hz = 0;
        query_cpu_clocks(&cpu_hz, &tb_hz);
        pm_cpu_read_regs(&regs);
        pm_detect_cpu_caps(regs.pvr, regs.uninorth_rev, &caps);
        pm_policy_init_state(&st);
        memset(&t, 0, sizeof(t));
        if (pm_sensor_init(tb_hz))
            pm_sensor_read(&t);
        lock_dfs2_if_needed(&caps, regs.hid1);
        fill_snapshot(&m, &caps, &cfg, &st, &t, cpu_hz, tb_hz, 0, 0, 0, 0, interval_secs);
        print_full_status(&m, 0);
        return RETURN_OK;
    }

    /* If setting parameters and daemon is already running, send live update */
    if (!opt_daemon && set_mask != 0) {
        pm_ipc_msg_t m;
        memset(&m, 0, sizeof(m));
        m.cmd            = PM_CMD_SET;
        m.set_mask       = set_mask;
        m.set_nap        = cfg.nap_requested;
        m.set_speed      = (uint8_t)cfg.speed_mode;
        m.set_throttle   = cfg.throttle_enabled;
        m.set_warn_c     = cfg.warn_c;
        m.set_crit_c     = cfg.crit_c;
        m.set_interval_s = interval_secs;
        if (send_ipc_cmd(&m)) {
            if (!opt_quiet)
                print_full_status(&m, 1);
            return RETURN_OK;
        }
    }

    /* Otherwise run as resident daemon */
    return run_daemon(&cfg, interval_secs, opt_quiet);
}
