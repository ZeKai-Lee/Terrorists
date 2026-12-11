#include "app_track_debug.h"
#include "drv_grayscale.h"
#include "alg_mecanum.h"
#include "drv_motor.h"
#include <string.h>

#define TRACK_DEBUG_START_DELAY_TICKS   150U

volatile uint8_t g_track_debug_mode = TRACK_DEBUG_ACTIVE_MODE;
volatile uint8_t g_track_stage1_lock_chassis = TRACK_STAGE1_LOCK_CHASSIS;
volatile TrackDebug_Stage1_Watch_t g_track_debug_s1;
volatile TrackDebug_Stage2_Watch_t g_track_debug_s2;
Track_Config_t g_track_debug_s2_cfg;
volatile TrackDebug_Stage3_Watch_t g_track_debug_s3;
Track_Config_t g_track_debug_s3_cfg;
Track_Dashed_Cfg_t g_track_debug_s3_dashed_cfg;
volatile TrackDebug_Stage4_Watch_t g_track_debug_s4;
App_AutoTrack_Config_t g_track_debug_s4_cfg;
volatile float g_track_pulses_per_mm = TRACK_DEFAULT_PULSES_PER_MM;
volatile float g_track_odom_target_pulses = 500.0f * TRACK_DEFAULT_PULSES_PER_MM;

static uint8_t s_mode = TRACK_DEBUG_ACTIVE_MODE;
static uint8_t s_s3_busy;
static float s_fwd_delta, s_turn_delta;
static Track_Dashed_State_t s_dashed;

static void dbg_stop(volatile float *vx_w, volatile float *vw_w) {
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
    if (vx_w)
        *vx_w = 0.0f;
    if (vw_w)
        *vw_w = 0.0f;
}

static void dbg_drive(float vx, float vy, float vw, float max_spd,
                      volatile float *vx_w, volatile float *vw_w) {
    Mecanum_Wheel_Speed_t t;
    Mecanum_Calculate(vx, vy, vw, max_spd, &t);
    Drv_Motor_Set_All_Speed(t.lf, t.lb, t.rb, t.rf);
    if (vx_w)
        *vx_w = vx;
    if (vw_w)
        *vw_w = vw;
}

void App_TrackDebug_SyncS4(const App_AutoTrack_Output_t *out) {
    g_track_debug_s4.fsm_state = (uint8_t)out->fsm_state;
    g_track_debug_s4.track_state = (uint8_t)out->track_state;
    g_track_debug_s4.filtered_mask = out->filtered_mask;
    g_track_debug_s4.corner_flag = out->corner_flag;
    g_track_debug_s4.err = out->err;
    g_track_debug_s4.exit_armed = out->exit_armed;
    g_track_debug_s4.fork_seen = out->fork_seen;
    g_track_debug_s4.post_circle_turns = out->post_circle_turns;
    g_track_debug_s4.in_blank = out->in_blank;
    g_track_debug_s4.gap_cnt = out->gap_cnt;
    g_track_debug_s4.t_bar_seen = out->t_bar_seen;
    g_track_debug_s4.finished = out->finished;
    g_track_debug_s4.total_odom_mm = out->total_odom_mm;
    g_track_debug_s4.state_odom_mm = out->state_odom_mm;
    g_track_debug_s4.circle_odom_mm = out->circle_odom_mm;
    g_track_debug_s4.circle_yaw_pulses = out->circle_yaw_pulses;
}

void App_TrackDebug_Init(void) {
    if (g_track_debug_mode > TRACK_DEBUG_MODE_STAGE4_FSM)
        g_track_debug_mode = TRACK_DEBUG_MODE_NONE;
    s_mode = g_track_debug_mode;
    s_fwd_delta = 0.0f;
    s_turn_delta = 0.0f;
    s_s3_busy = 0U;
    dbg_stop(0, 0);

    if (s_mode == TRACK_DEBUG_MODE_NONE) {
        Drv_Grayscale_Deinit();
        return;
    }
    Drv_Grayscale_Init();
    if (s_mode == TRACK_DEBUG_MODE_STAGE1_GRAYSCALE) {
        memset((void *)&g_track_debug_s1, 0, sizeof(g_track_debug_s1));
    } else if (s_mode <= TRACK_DEBUG_MODE_STAGE2_ODOM_500MM) {
        Alg_Track_Init();
        Alg_Track_Get_Default_Config(&g_track_debug_s2_cfg);
        g_track_debug_s2_cfg.blind_turn_pulses = 0.0f;
        memset((void *)&g_track_debug_s2, 0, sizeof(g_track_debug_s2));
        g_track_debug_s2.run_enable = 1U;
    } else if (s_mode <= TRACK_DEBUG_MODE_STAGE3_DASHED) {
        Alg_Track_Init();
        Alg_Track_Get_Default_Config(&g_track_debug_s3_cfg);
        Alg_Track_Dashed_Get_Default_Config(&g_track_debug_s3_dashed_cfg);
        Alg_Track_Dashed_Init(&s_dashed);
        memset((void *)&g_track_debug_s3, 0, sizeof(g_track_debug_s3));
        g_track_debug_s3.run_enable = 1U;
    } else {
        Alg_Track_Init();
        App_AutoTrack_Get_Default_Config(&g_track_debug_s4_cfg);
        App_AutoTrack_Init(&g_track_debug_s4_cfg);
        memset((void *)&g_track_debug_s4, 0, sizeof(g_track_debug_s4));
        g_track_debug_s4.run_enable = 1U;
        g_track_debug_s4.side = (uint8_t)g_track_debug_s4_cfg.side;
        g_track_debug_s4.route = (uint8_t)g_track_debug_s4_cfg.route;
        g_track_debug_s4.fsm_state = (uint8_t)App_AutoTrack_Get_State();
    }
}

uint8_t App_TrackDebug_Is_Chassis_Override(void) {
    return s_mode >= TRACK_DEBUG_MODE_STAGE2_LINE_PD ||
           (s_mode == TRACK_DEBUG_MODE_STAGE1_GRAYSCALE && g_track_stage1_lock_chassis);
}

void App_TrackDebug_Step_10ms(void) {
    Grayscale_Data_t snap = {0};

    if (g_track_debug_mode != s_mode)
        App_TrackDebug_Init();
    if (s_mode != TRACK_DEBUG_MODE_NONE && s_mode != TRACK_DEBUG_MODE_STAGE2_ODOM_500MM) {
        Drv_Grayscale_Update();
        Drv_Grayscale_Get_Data(&snap);
    }

    switch (s_mode) {
    case TRACK_DEBUG_MODE_STAGE1_GRAYSCALE:
        g_track_debug_s1.raw_level_mask = snap.raw_level_mask;
        g_track_debug_s1.black_mask = snap.mask;
        g_track_debug_s1.active_cnt = snap.active_cnt;
        g_track_debug_s1.l2 = snap.ch[GRAYSCALE_CH_L2];
        g_track_debug_s1.l1 = snap.ch[GRAYSCALE_CH_L1];
        g_track_debug_s1.m = snap.ch[GRAYSCALE_CH_M];
        g_track_debug_s1.r1 = snap.ch[GRAYSCALE_CH_R1];
        g_track_debug_s1.r2 = snap.ch[GRAYSCALE_CH_R2];
        g_track_debug_s1.sample_ticks++;
        if (g_track_stage1_lock_chassis)
            dbg_stop(0, 0);
        break;
    case TRACK_DEBUG_MODE_STAGE2_LINE_PD: {
        Track_Output_t out;
        g_track_debug_s2.mask = snap.mask;
        g_track_debug_s2.active_cnt = snap.active_cnt;
        g_track_debug_s2.sample_ticks++;
        if (!g_track_debug_s2.run_enable || g_track_debug_s2.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS) {
            Alg_Track_Reset();
            dbg_stop(&g_track_debug_s2.vx_cmd, &g_track_debug_s2.vw_cmd);
            break;
        }
        Alg_Track_Step(snap.mask, s_fwd_delta, s_turn_delta, &g_track_debug_s2_cfg, &out);
        g_track_debug_s2.state = (uint8_t)out.state;
        g_track_debug_s2.corner_flag = out.corner_flag;
        g_track_debug_s2.err = out.err;
        g_track_debug_s2.d_err = out.d_err;
        g_track_debug_s2.last_valid_err = out.last_valid_err;
        dbg_drive(out.vx, 0.0f, out.vw, g_track_debug_s2_cfg.max_speed,
                  &g_track_debug_s2.vx_cmd, &g_track_debug_s2.vw_cmd);
        break;
    }
    case TRACK_DEBUG_MODE_STAGE2_ODOM_500MM:
        g_track_debug_s2.sample_ticks++;
        if (!g_track_debug_s2.run_enable || g_track_debug_s2.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS) {
            dbg_stop(&g_track_debug_s2.vx_cmd, &g_track_debug_s2.vw_cmd);
        } else if (g_track_debug_s2.odom_done || g_track_debug_s2.odom_pulses >= g_track_odom_target_pulses) {
            g_track_debug_s2.odom_done = 1U;
            dbg_stop(&g_track_debug_s2.vx_cmd, &g_track_debug_s2.vw_cmd);
        } else {
            dbg_drive(g_track_debug_s2_cfg.base_vx, 0.0f, 0.0f, g_track_debug_s2_cfg.max_speed,
                      &g_track_debug_s2.vx_cmd, &g_track_debug_s2.vw_cmd);
        }
        break;
    case TRACK_DEBUG_MODE_STAGE3_TURN_90: {
        Track_Output_t out;
        g_track_debug_s3.mask = snap.mask;
        g_track_debug_s3.active_cnt = snap.active_cnt;
        g_track_debug_s3.sample_ticks++;
        if (!g_track_debug_s3.run_enable || g_track_debug_s3.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS) {
            Alg_Track_Reset();
            s_s3_busy = 0U;
            dbg_stop(&g_track_debug_s3.vx_cmd, &g_track_debug_s3.vw_cmd);
            break;
        }
        if (g_track_debug_s3.manual_turn_req) {
            int8_t dir = (g_track_debug_s3.manual_turn_req > 0) ? 1 : -1;
            g_track_debug_s3.manual_turn_req = 0;
            Alg_Track_Start_Turn(dir, g_track_debug_s3_cfg.corner_advance_pulses, g_track_debug_s3_cfg.blind_turn_pulses);
        }
        Alg_Track_Step(snap.mask, s_fwd_delta, s_turn_delta, &g_track_debug_s3_cfg, &out);
        uint8_t busy = Alg_Track_Is_Busy();
        if (s_s3_busy && !busy) {
            g_track_debug_s3.turn_count++;
            g_track_debug_s3.last_turn_pulses = Alg_Track_Get_Last_Turn_Pulses();
        }
        s_s3_busy = busy;
        g_track_debug_s3.state = (uint8_t)out.state;
        g_track_debug_s3.corner_flag = out.corner_flag;
        g_track_debug_s3.err = out.err;
        dbg_drive(out.vx, 0.0f, out.vw, g_track_debug_s3_cfg.max_speed,
                  &g_track_debug_s3.vx_cmd, &g_track_debug_s3.vw_cmd);
        break;
    }
    case TRACK_DEBUG_MODE_STAGE3_DASHED: {
        Track_Output_t out;
        g_track_debug_s3.mask = snap.mask;
        g_track_debug_s3.active_cnt = snap.active_cnt;
        g_track_debug_s3.sample_ticks++;
        if (!g_track_debug_s3.run_enable || g_track_debug_s3.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS) {
            Alg_Track_Reset();
            Alg_Track_Dashed_Init(&s_dashed);
            dbg_stop(&g_track_debug_s3.vx_cmd, &g_track_debug_s3.vw_cmd);
            break;
        }
        uint8_t done = Alg_Track_Dashed_Step(&s_dashed, &g_track_debug_s3_dashed_cfg, &g_track_debug_s3_cfg,
                                             snap.mask, snap.active_cnt, s_fwd_delta, s_turn_delta, &out);
        g_track_debug_s3.state = (uint8_t)out.state;
        g_track_debug_s3.in_blank = s_dashed.in_blank;
        g_track_debug_s3.gap_cnt = s_dashed.gap_cnt;
        g_track_debug_s3.t_bar_seen = s_dashed.t_bar_seen;
        g_track_debug_s3.dashed_done = done;
        g_track_debug_s3.current_gap_pulses = s_dashed.current_gap_pulses;
        g_track_debug_s3.last_gap_pulses = s_dashed.last_gap_pulses;
        if (done)
            dbg_stop(&g_track_debug_s3.vx_cmd, &g_track_debug_s3.vw_cmd);
        else
            dbg_drive(out.vx, 0.0f, out.vw, g_track_debug_s3_cfg.max_speed,
                      &g_track_debug_s3.vx_cmd, &g_track_debug_s3.vw_cmd);
        break;
    }
    case TRACK_DEBUG_MODE_STAGE4_FSM: {
        App_AutoTrack_Output_t out;
        g_track_debug_s4.mask = snap.mask;
        g_track_debug_s4.active_cnt = snap.active_cnt;
        g_track_debug_s4.sample_ticks++;
        if (!g_track_debug_s4.run_enable || g_track_debug_s4.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS) {
            App_AutoTrack_Reset();
            dbg_stop(&g_track_debug_s4.vx_cmd, &g_track_debug_s4.vw_cmd);
            break;
        }
        App_AutoTrack_Set_Side((AutoTrack_Side_e)g_track_debug_s4.side);
        App_AutoTrack_Set_Route((AutoTrack_Route_e)g_track_debug_s4.route);
        App_AutoTrack_Step_10ms(snap.mask, snap.active_cnt, s_fwd_delta, s_turn_delta, &g_track_debug_s4_cfg, &out);
        App_TrackDebug_SyncS4(&out);
        if (out.finished)
            dbg_stop(&g_track_debug_s4.vx_cmd, &g_track_debug_s4.vw_cmd);
        else
            dbg_drive(out.vx, out.vy, out.vw, g_track_debug_s4_cfg.track_cfg.max_speed,
                      &g_track_debug_s4.vx_cmd, &g_track_debug_s4.vw_cmd);
        break;
    }
    default:
        break;
    }
}

void App_TrackDebug_PostLoop_10ms(void) {
    if (!App_TrackDebug_Is_Chassis_Override())
        return;
    float lf = Drv_Motor_Get_Current_Speed(Motor_LF);
    float lb = Drv_Motor_Get_Current_Speed(Motor_LB);
    float rb = Drv_Motor_Get_Current_Speed(Motor_RB);
    float rf = Drv_Motor_Get_Current_Speed(Motor_RF);
    s_fwd_delta = 0.25f * (lf + lb + rb + rf);
    s_turn_delta = 0.25f * (lf + lb - rb - rf);
    if ((s_mode == TRACK_DEBUG_MODE_STAGE2_LINE_PD || s_mode == TRACK_DEBUG_MODE_STAGE2_ODOM_500MM) &&
        g_track_debug_s2.run_enable && g_track_debug_s2.sample_ticks > TRACK_DEBUG_START_DELAY_TICKS) {
        g_track_debug_s2.odom_pulses += s_fwd_delta;
        if (g_track_pulses_per_mm > 0.0f)
            g_track_debug_s2.odom_mm = g_track_debug_s2.odom_pulses / g_track_pulses_per_mm;
    }
}
