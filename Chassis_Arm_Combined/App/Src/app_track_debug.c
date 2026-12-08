#include "app_track_debug.h"
#include "drv_grayscale.h"
#include "alg_mecanum.h"
#include "drv_motor.h"

#define TRACK_DEBUG_START_DELAY_TICKS   150U    /* 上电延时 1.5s 起步 */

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

static uint8_t s_active_debug_mode = TRACK_DEBUG_ACTIVE_MODE;
static float s_last_forward_delta = 0.0f;
static float s_last_turn_delta = 0.0f;
static Track_Dashed_State_t s_s3_dashed_state;
static uint8_t s_s3_prev_busy = 0U;

static void app_track_debug_stop_chassis(volatile float *vx_watch, volatile float *vw_watch)
{
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
    if (vx_watch != 0)
    {
        *vx_watch = 0.0f;
    }
    if (vw_watch != 0)
    {
        *vw_watch = 0.0f;
    }
}

static void app_track_debug_drive_chassis_xyw(float vx, float vy, float vw, float max_speed,
                                              volatile float *vx_watch, volatile float *vw_watch)
{
    Mecanum_Wheel_Speed_t wheel_target;
    float speed_cap = max_speed;

    if (speed_cap <= 0.0f || speed_cap > WHEEL_SPEED_LIMIT)
    {
        speed_cap = WHEEL_SPEED_LIMIT;
    }

    Mecanum_Calculate(vx, vy, vw, speed_cap, &wheel_target);
    Drv_Motor_Set_All_Speed(wheel_target.lf, wheel_target.lb,
                            wheel_target.rb, wheel_target.rf);
    if (vx_watch != 0)
    {
        *vx_watch = vx;
    }
    if (vw_watch != 0)
    {
        *vw_watch = vw;
    }
}

static void app_track_debug_drive_chassis(float vx, float vw, float max_speed,
                                          volatile float *vx_watch, volatile float *vw_watch)
{
    app_track_debug_drive_chassis_xyw(vx, 0.0f, vw, max_speed, vx_watch, vw_watch);
}

void App_TrackDebug_Init(void)
{
    uint8_t req_mode = g_track_debug_mode;

    if (req_mode > TRACK_DEBUG_MODE_STAGE4_FSM)
    {
        req_mode = TRACK_DEBUG_MODE_NONE;
        g_track_debug_mode = req_mode;
    }

    s_active_debug_mode = req_mode;
    s_last_forward_delta = 0.0f;
    s_last_turn_delta = 0.0f;
    s_s3_prev_busy = 0U;
    app_track_debug_stop_chassis(0, 0);

    if (s_active_debug_mode == TRACK_DEBUG_MODE_NONE)
    {
        Drv_Grayscale_Deinit();
        return;
    }

    if (s_active_debug_mode == TRACK_DEBUG_MODE_STAGE1_GRAYSCALE)
    {
        Drv_Grayscale_Init();

        g_track_debug_s1.raw_level_mask = 0U;
        g_track_debug_s1.black_mask = 0U;
        g_track_debug_s1.active_cnt = 0U;
        g_track_debug_s1.l2 = 0U;
        g_track_debug_s1.l1 = 0U;
        g_track_debug_s1.m  = 0U;
        g_track_debug_s1.r1 = 0U;
        g_track_debug_s1.r2 = 0U;
        g_track_debug_s1.sample_ticks = 0U;
    }
    else if (s_active_debug_mode == TRACK_DEBUG_MODE_STAGE2_LINE_PD ||
             s_active_debug_mode == TRACK_DEBUG_MODE_STAGE2_ODOM_500MM)
    {
        Drv_Grayscale_Init();
        Alg_Track_Init();
        Alg_Track_Get_Default_Config(&g_track_debug_s2_cfg);
        g_track_debug_s2_cfg.blind_turn_pulses = 0.0f;

        g_track_debug_s2.run_enable = 1U;
        g_track_debug_s2.odom_done = 0U;
        g_track_debug_s2.mask = 0U;
        g_track_debug_s2.active_cnt = 0U;
        g_track_debug_s2.state = (uint8_t)TRACK_STATE_FOLLOW;
        g_track_debug_s2.corner_flag = 0;
        g_track_debug_s2.err = 0;
        g_track_debug_s2.d_err = 0;
        g_track_debug_s2.last_valid_err = 0;
        g_track_debug_s2.vx_cmd = 0.0f;
        g_track_debug_s2.vw_cmd = 0.0f;
        g_track_debug_s2.odom_pulses = 0.0f;
        g_track_debug_s2.odom_mm = 0.0f;
        g_track_debug_s2.sample_ticks = 0U;
    }
    else if (s_active_debug_mode == TRACK_DEBUG_MODE_STAGE3_TURN_90 ||
             s_active_debug_mode == TRACK_DEBUG_MODE_STAGE3_DASHED)
    {
        Drv_Grayscale_Init();
        Alg_Track_Init();
        Alg_Track_Get_Default_Config(&g_track_debug_s3_cfg);

        Alg_Track_Dashed_Get_Default_Config(&g_track_debug_s3_dashed_cfg);
        Alg_Track_Dashed_Init(&s_s3_dashed_state);

        g_track_debug_s3.run_enable = 1U;
        g_track_debug_s3.manual_turn_req = 0;
        g_track_debug_s3.mask = 0U;
        g_track_debug_s3.active_cnt = 0U;
        g_track_debug_s3.state = (uint8_t)TRACK_STATE_FOLLOW;
        g_track_debug_s3.corner_flag = 0;
        g_track_debug_s3.err = 0;
        g_track_debug_s3.turn_count = 0U;
        g_track_debug_s3.last_turn_pulses = 0.0f;
        g_track_debug_s3.in_blank = 0U;
        g_track_debug_s3.gap_cnt = 0U;
        g_track_debug_s3.t_bar_seen = 0U;
        g_track_debug_s3.dashed_done = 0U;
        g_track_debug_s3.current_gap_pulses = 0.0f;
        g_track_debug_s3.last_gap_pulses = 0.0f;
        g_track_debug_s3.vx_cmd = 0.0f;
        g_track_debug_s3.vw_cmd = 0.0f;
        g_track_debug_s3.sample_ticks = 0U;
    }
    else if (s_active_debug_mode == TRACK_DEBUG_MODE_STAGE4_FSM)
    {
        Drv_Grayscale_Init();
        Alg_Track_Init();
        App_AutoTrack_Get_Default_Config(&g_track_debug_s4_cfg);
        App_AutoTrack_Init(&g_track_debug_s4_cfg);

        g_track_debug_s4.run_enable = 1U;
        g_track_debug_s4.side = (uint8_t)g_track_debug_s4_cfg.side;
        g_track_debug_s4.route = (uint8_t)g_track_debug_s4_cfg.route;
        g_track_debug_s4.fsm_state = (uint8_t)App_AutoTrack_Get_State();
        g_track_debug_s4.track_state = (uint8_t)TRACK_STATE_FOLLOW;
        g_track_debug_s4.mask = 0U;
        g_track_debug_s4.filtered_mask = 0U;
        g_track_debug_s4.active_cnt = 0U;
        g_track_debug_s4.corner_flag = 0;
        g_track_debug_s4.err = 0;
        g_track_debug_s4.exit_armed = 0U;
        g_track_debug_s4.fork_seen = 0U;
        g_track_debug_s4.post_circle_turns = 0U;
        g_track_debug_s4.in_blank = 0U;
        g_track_debug_s4.gap_cnt = 0U;
        g_track_debug_s4.t_bar_seen = 0U;
        g_track_debug_s4.finished = 0U;
        g_track_debug_s4.total_odom_mm = 0.0f;
        g_track_debug_s4.state_odom_mm = 0.0f;
        g_track_debug_s4.circle_odom_mm = 0.0f;
        g_track_debug_s4.circle_yaw_pulses = 0.0f;
        g_track_debug_s4.vx_cmd = 0.0f;
        g_track_debug_s4.vw_cmd = 0.0f;
        g_track_debug_s4.sample_ticks = 0U;
    }
}

uint8_t App_TrackDebug_Is_Chassis_Override(void)
{
    if (s_active_debug_mode >= TRACK_DEBUG_MODE_STAGE2_LINE_PD)
    {
        return 1U;
    }
    if (s_active_debug_mode == TRACK_DEBUG_MODE_STAGE1_GRAYSCALE &&
        g_track_stage1_lock_chassis != 0U)
    {
        return 1U;
    }
    return 0U;
}

void App_TrackDebug_Step_10ms(void)
{
    if (g_track_debug_mode != s_active_debug_mode)
    {
        App_TrackDebug_Init();
    }

    switch (s_active_debug_mode)
    {
        case TRACK_DEBUG_MODE_STAGE1_GRAYSCALE:
        {
            Grayscale_Data_t snap;

            Drv_Grayscale_Update();
            Drv_Grayscale_Get_Data(&snap);

            g_track_debug_s1.raw_level_mask = snap.raw_level_mask;
            g_track_debug_s1.black_mask     = snap.mask;
            g_track_debug_s1.active_cnt     = snap.active_cnt;
            g_track_debug_s1.l2             = snap.ch[GRAYSCALE_CH_L2];
            g_track_debug_s1.l1             = snap.ch[GRAYSCALE_CH_L1];
            g_track_debug_s1.m              = snap.ch[GRAYSCALE_CH_M];
            g_track_debug_s1.r1             = snap.ch[GRAYSCALE_CH_R1];
            g_track_debug_s1.r2             = snap.ch[GRAYSCALE_CH_R2];
            g_track_debug_s1.sample_ticks++;

            if (g_track_stage1_lock_chassis != 0U)
            {
                app_track_debug_stop_chassis(0, 0);
            }
            break;
        }

        case TRACK_DEBUG_MODE_STAGE2_LINE_PD:
        {
            Grayscale_Data_t snap;
            Track_Output_t track_out;

            Drv_Grayscale_Update();
            Drv_Grayscale_Get_Data(&snap);

            g_track_debug_s2.mask = snap.mask;
            g_track_debug_s2.active_cnt = snap.active_cnt;
            g_track_debug_s2.sample_ticks++;

            if (g_track_debug_s2.run_enable == 0U ||
                g_track_debug_s2.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS)
            {
                Alg_Track_Reset();
                app_track_debug_stop_chassis(&g_track_debug_s2.vx_cmd,
                                             &g_track_debug_s2.vw_cmd);
                break;
            }

            Alg_Track_Step(snap.mask,
                           s_last_forward_delta,
                           s_last_turn_delta,
                           &g_track_debug_s2_cfg,
                           &track_out);

            g_track_debug_s2.state = (uint8_t)track_out.state;
            g_track_debug_s2.corner_flag = track_out.corner_flag;
            g_track_debug_s2.err = track_out.err;
            g_track_debug_s2.d_err = track_out.d_err;
            g_track_debug_s2.last_valid_err = track_out.last_valid_err;

            app_track_debug_drive_chassis(track_out.vx, track_out.vw,
                                          g_track_debug_s2_cfg.max_speed,
                                          &g_track_debug_s2.vx_cmd,
                                          &g_track_debug_s2.vw_cmd);
            break;
        }

        case TRACK_DEBUG_MODE_STAGE2_ODOM_500MM:
        {
            g_track_debug_s2.sample_ticks++;

            if (g_track_debug_s2.run_enable == 0U ||
                g_track_debug_s2.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS)
            {
                app_track_debug_stop_chassis(&g_track_debug_s2.vx_cmd,
                                             &g_track_debug_s2.vw_cmd);
                break;
            }

            if (g_track_debug_s2.odom_done != 0U ||
                g_track_debug_s2.odom_pulses >= g_track_odom_target_pulses)
            {
                g_track_debug_s2.odom_done = 1U;
                app_track_debug_stop_chassis(&g_track_debug_s2.vx_cmd,
                                             &g_track_debug_s2.vw_cmd);
            }
            else
            {
                app_track_debug_drive_chassis(g_track_debug_s2_cfg.base_vx, 0.0f,
                                              g_track_debug_s2_cfg.max_speed,
                                              &g_track_debug_s2.vx_cmd,
                                              &g_track_debug_s2.vw_cmd);
            }
            break;
        }

        case TRACK_DEBUG_MODE_STAGE3_TURN_90:
        {
            Grayscale_Data_t snap;
            Track_Output_t track_out;

            Drv_Grayscale_Update();
            Drv_Grayscale_Get_Data(&snap);

            g_track_debug_s3.mask = snap.mask;
            g_track_debug_s3.active_cnt = snap.active_cnt;
            g_track_debug_s3.sample_ticks++;

            if (g_track_debug_s3.run_enable == 0U ||
                g_track_debug_s3.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS)
            {
                Alg_Track_Reset();
                s_s3_prev_busy = 0U;
                app_track_debug_stop_chassis(&g_track_debug_s3.vx_cmd,
                                             &g_track_debug_s3.vw_cmd);
                break;
            }

            if (g_track_debug_s3.manual_turn_req != 0)
            {
                int8_t dir = (g_track_debug_s3.manual_turn_req > 0) ? 1 : -1;
                g_track_debug_s3.manual_turn_req = 0;
                Alg_Track_Start_Turn(dir,
                                     g_track_debug_s3_cfg.corner_advance_pulses,
                                     g_track_debug_s3_cfg.blind_turn_pulses);
            }

            Alg_Track_Step(snap.mask,
                           s_last_forward_delta,
                           s_last_turn_delta,
                           &g_track_debug_s3_cfg,
                           &track_out);

            uint8_t busy_now = Alg_Track_Is_Busy();
            if (s_s3_prev_busy != 0U && busy_now == 0U)
            {
                g_track_debug_s3.turn_count++;
                g_track_debug_s3.last_turn_pulses = Alg_Track_Get_Last_Turn_Pulses();
            }
            s_s3_prev_busy = busy_now;
            g_track_debug_s3.state = (uint8_t)track_out.state;
            g_track_debug_s3.corner_flag = track_out.corner_flag;
            g_track_debug_s3.err = track_out.err;

            app_track_debug_drive_chassis(track_out.vx, track_out.vw,
                                          g_track_debug_s3_cfg.max_speed,
                                          &g_track_debug_s3.vx_cmd,
                                          &g_track_debug_s3.vw_cmd);
            break;
        }

        case TRACK_DEBUG_MODE_STAGE3_DASHED:
        {
            Grayscale_Data_t snap;
            Track_Output_t track_out;

            Drv_Grayscale_Update();
            Drv_Grayscale_Get_Data(&snap);

            g_track_debug_s3.mask = snap.mask;
            g_track_debug_s3.active_cnt = snap.active_cnt;
            g_track_debug_s3.sample_ticks++;

            if (g_track_debug_s3.run_enable == 0U ||
                g_track_debug_s3.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS)
            {
                Alg_Track_Reset();
                Alg_Track_Dashed_Init(&s_s3_dashed_state);
                app_track_debug_stop_chassis(&g_track_debug_s3.vx_cmd,
                                             &g_track_debug_s3.vw_cmd);
                break;
            }

            uint8_t done = Alg_Track_Dashed_Step(&s_s3_dashed_state,
                                                 &g_track_debug_s3_dashed_cfg,
                                                 &g_track_debug_s3_cfg,
                                                 snap.mask,
                                                 snap.active_cnt,
                                                 s_last_forward_delta,
                                                 s_last_turn_delta,
                                                 &track_out);

            g_track_debug_s3.state = (uint8_t)track_out.state;
            g_track_debug_s3.in_blank = s_s3_dashed_state.in_blank;
            g_track_debug_s3.gap_cnt = s_s3_dashed_state.gap_cnt;
            g_track_debug_s3.t_bar_seen = s_s3_dashed_state.t_bar_seen;
            g_track_debug_s3.dashed_done = done;
            g_track_debug_s3.current_gap_pulses = s_s3_dashed_state.current_gap_pulses;
            g_track_debug_s3.last_gap_pulses = s_s3_dashed_state.last_gap_pulses;

            if (done != 0U)
            {
                app_track_debug_stop_chassis(&g_track_debug_s3.vx_cmd,
                                             &g_track_debug_s3.vw_cmd);
            }
            else
            {
                app_track_debug_drive_chassis(track_out.vx, track_out.vw,
                                              g_track_debug_s3_cfg.max_speed,
                                              &g_track_debug_s3.vx_cmd,
                                              &g_track_debug_s3.vw_cmd);
            }
            break;
        }

        case TRACK_DEBUG_MODE_STAGE4_FSM:
        {
            Grayscale_Data_t snap;
            App_AutoTrack_Output_t auto_out;

            Drv_Grayscale_Update();
            Drv_Grayscale_Get_Data(&snap);

            g_track_debug_s4.mask = snap.mask;
            g_track_debug_s4.active_cnt = snap.active_cnt;
            g_track_debug_s4.sample_ticks++;

            if (g_track_debug_s4.run_enable == 0U ||
                g_track_debug_s4.sample_ticks <= TRACK_DEBUG_START_DELAY_TICKS)
            {
                App_AutoTrack_Reset();
                app_track_debug_stop_chassis(&g_track_debug_s4.vx_cmd,
                                             &g_track_debug_s4.vw_cmd);
                break;
            }

            if (g_track_debug_s4.side <= (uint8_t)AUTO_TRACK_SIDE_BLUE)
            {
                App_AutoTrack_Set_Side((AutoTrack_Side_e)g_track_debug_s4.side);
            }
            if (g_track_debug_s4.route >= (uint8_t)AUTO_TRACK_ROUTE_1 &&
                g_track_debug_s4.route <= (uint8_t)AUTO_TRACK_ROUTE_3)
            {
                App_AutoTrack_Set_Route((AutoTrack_Route_e)g_track_debug_s4.route);
            }

            App_AutoTrack_Step_10ms(snap.mask,
                                    snap.active_cnt,
                                    s_last_forward_delta,
                                    s_last_turn_delta,
                                    &g_track_debug_s4_cfg,
                                    &auto_out);

            g_track_debug_s4.fsm_state = (uint8_t)auto_out.fsm_state;
            g_track_debug_s4.track_state = (uint8_t)auto_out.track_state;
            g_track_debug_s4.filtered_mask = auto_out.filtered_mask;
            g_track_debug_s4.corner_flag = auto_out.corner_flag;
            g_track_debug_s4.err = auto_out.err;
            g_track_debug_s4.exit_armed = auto_out.exit_armed;
            g_track_debug_s4.fork_seen = auto_out.fork_seen;
            g_track_debug_s4.post_circle_turns = auto_out.post_circle_turns;
            g_track_debug_s4.in_blank = auto_out.in_blank;
            g_track_debug_s4.gap_cnt = auto_out.gap_cnt;
            g_track_debug_s4.t_bar_seen = auto_out.t_bar_seen;
            g_track_debug_s4.finished = auto_out.finished;
            g_track_debug_s4.total_odom_mm = auto_out.total_odom_mm;
            g_track_debug_s4.state_odom_mm = auto_out.state_odom_mm;
            g_track_debug_s4.circle_odom_mm = auto_out.circle_odom_mm;
            g_track_debug_s4.circle_yaw_pulses = auto_out.circle_yaw_pulses;

            if (auto_out.finished != 0U)
            {
                app_track_debug_stop_chassis(&g_track_debug_s4.vx_cmd,
                                             &g_track_debug_s4.vw_cmd);
            }
            else
            {
                app_track_debug_drive_chassis_xyw(auto_out.vx, auto_out.vy, auto_out.vw,
                                                  g_track_debug_s4_cfg.track_cfg.max_speed,
                                                  &g_track_debug_s4.vx_cmd,
                                                  &g_track_debug_s4.vw_cmd);
            }
            break;
        }

        case TRACK_DEBUG_MODE_NONE:
        default:
        {
            break;
        }
    }
}

void App_TrackDebug_PostLoop_10ms(void)
{
    if (App_TrackDebug_Is_Chassis_Override() == 0U)
    {
        return;
    }

    float lf = Drv_Motor_Get_Current_Speed(Motor_LF);
    float lb = Drv_Motor_Get_Current_Speed(Motor_LB);
    float rb = Drv_Motor_Get_Current_Speed(Motor_RB);
    float rf = Drv_Motor_Get_Current_Speed(Motor_RF);

    s_last_forward_delta = 0.25f * (lf + lb + rb + rf);
    s_last_turn_delta    = 0.25f * (lf + lb - rb - rf);

    if ((s_active_debug_mode == TRACK_DEBUG_MODE_STAGE2_LINE_PD ||
         s_active_debug_mode == TRACK_DEBUG_MODE_STAGE2_ODOM_500MM) &&
        g_track_debug_s2.run_enable != 0U &&
        g_track_debug_s2.sample_ticks > TRACK_DEBUG_START_DELAY_TICKS)
    {
        g_track_debug_s2.odom_pulses += s_last_forward_delta;
        if (g_track_pulses_per_mm > 0.0f)
        {
            g_track_debug_s2.odom_mm = g_track_debug_s2.odom_pulses / g_track_pulses_per_mm;
        }
    }
}
