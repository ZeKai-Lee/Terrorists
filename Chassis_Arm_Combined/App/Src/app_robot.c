#include "app_robot.h"
#include "app_arm.h"
#include "app_auto_track.h"
#include "app_track_debug.h"
#include "alg_mecanum.h"
#include "alg_track.h"
#include "drv_Lora.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include "drv_servo.h"
#include "bsp_vision.h"
#include <string.h>

volatile Robot_Watch_t g_robot_watch;

static Robot_Mode_e s_mode = APP_ROBOT_DEFAULT_MODE;
static uint8_t s_auto_claw_triggered = 0U;
static uint8_t s_mode_toggle_cooldown = 0U;             /* 模式切换防抖计数，10ms/拍 */
static float s_fwd_delta = 0.0f;
static float s_turn_delta = 0.0f;                       /* 差分自转增量，左转为正 */

static void robot_stop_chassis(void)
{
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
}

static void robot_drive_chassis_xyw(float vx, float vy, float vw, float speed_cap)
{
    Mecanum_Wheel_Speed_t wheel;

    if (speed_cap <= 0.0f || speed_cap > WHEEL_SPEED_LIMIT)
    {
        speed_cap = WHEEL_SPEED_LIMIT;
    }

    Mecanum_Calculate(vx, vy, vw, speed_cap, &wheel);
    Drv_Motor_Set_All_Speed(wheel.lf, wheel.lb, wheel.rb, wheel.rf);
}

static void robot_drive_manual_chassis(void)
{
    if (Drv_Lora_Is_Online() != 0U)
    {
        float vx = 0.0f;
        float vy = 0.0f;
        float vw = 0.0f;
#if ((APP_LORA_SPIN_CCW_KEY_MASK != 0U) || (APP_LORA_SPIN_CW_KEY_MASK != 0U))
        float spin_spd = WHEEL_RPM_TO_CNT(APP_CHASSIS_MANUAL_SPIN_RPM);
#endif

        Drv_Lora_Get_Chassis_Speed(WHEEL_SPEED_LIMIT, &vx, &vy);
        vx *= APP_CHASSIS_MANUAL_VX_SIGN;
        vy *= APP_CHASSIS_MANUAL_VY_SIGN;
#if (APP_LORA_SPIN_CCW_KEY_MASK != 0U)
        if ((g_lora.key_bits & (uint8_t)APP_LORA_SPIN_CCW_KEY_MASK) != 0U)
        {
            vw += spin_spd;
        }
#endif
#if (APP_LORA_SPIN_CW_KEY_MASK != 0U)
        if ((g_lora.key_bits & (uint8_t)APP_LORA_SPIN_CW_KEY_MASK) != 0U)
        {
            vw -= spin_spd;
        }
#endif
        robot_drive_chassis_xyw(vx, vy, vw, WHEEL_SPEED_LIMIT);
    }
    else
    {
        robot_stop_chassis();
    }
}

static void robot_drive_manual_arm(void)
{
    uint8_t key_bits = 0U;
    uint8_t joy_rx = 128U;
    uint8_t joy_ry = 128U;

    Drv_Lora_Get_Arm_Input(&key_bits, &joy_rx, &joy_ry);
    App_Arm_ManualStep_10ms(key_bits, joy_rx, joy_ry);
}

static void robot_init_auto_mission_state(void)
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

/* 更新视觉观测；启用联动后返回 1U 表示需要暂停底盘 */
static uint8_t robot_vision_coord_10ms(AutoTrack_State_e chassis_state)
{
    VisionFrame_t vis;
    uint32_t rx_cnt = 0U;
    uint32_t err_cnt = 0U;
    uint8_t stage = Bsp_Vision_GetStage();
    uint8_t hold_chassis = 0U;

    Bsp_Vision_GetFiltered(stage, &vis);
    Bsp_Vision_GetStats(&rx_cnt, &err_cnt, 0);

    g_robot_watch.vision_stage = stage;
    g_robot_watch.vision_rx_cnt = rx_cnt;
    g_robot_watch.vision_err_cnt = err_cnt;
    g_robot_watch.vision = vis;

#if (APP_VISION_ENABLE_AUTO_HOOKS != 0U)
    /* 起跑阶段按识别到的车牌 1/2/3 锁存支路 */
    if (chassis_state == AUTO_STATE_LEAVE_START &&
        vis.plate >= (uint8_t)AUTO_TRACK_ROUTE_1 &&
        vis.plate <= (uint8_t)AUTO_TRACK_ROUTE_3)
    {
        App_AutoTrack_Set_Route((AutoTrack_Route_e)vis.plate);
    }

    /* 进隧道前切到 stage 2 并连发 3 次通知视觉切换模型 */
    if (stage == 1U &&
        (chassis_state == AUTO_STATE_CIRCLE_EXIT || chassis_state == AUTO_STATE_TO_TUNNEL))
    {
        Bsp_Vision_SetStage(2U);
        Bsp_Vision_SendCmd(2U);
        Bsp_Vision_SendCmd(2U);
        Bsp_Vision_SendCmd(2U);
    }

    /* 隧道口红黄灯停车，绿灯放行，light: 1红 2绿 3黄 */
    if (chassis_state == AUTO_STATE_TO_TUNNEL && (vis.light == 1U || vis.light == 3U))
    {
        hold_chassis = 1U;
    }
#else
    (void)chassis_state;
#endif

    return hold_chassis;
}

static void robot_step_auto_mission(uint8_t vision_hold_chassis)
{
    Grayscale_Data_t snap;
    App_AutoTrack_Output_t auto_out;

    Drv_Grayscale_Update();
    Drv_Grayscale_Get_Data(&snap);

    g_track_debug_s4.mask = snap.mask;
    g_track_debug_s4.active_cnt = snap.active_cnt;
    g_track_debug_s4.sample_ticks++;

    if (g_track_debug_s4.run_enable == 0U ||
        g_track_debug_s4.sample_ticks <= APP_AUTO_START_DELAY_TICKS)
    {
        App_AutoTrack_Reset();
        s_auto_claw_triggered = 0U;
        robot_stop_chassis();
        g_track_debug_s4.vx_cmd = 0.0f;
        g_track_debug_s4.vw_cmd = 0.0f;
        return;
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

    if (vision_hold_chassis != 0U)
    {
        robot_stop_chassis();
        g_track_debug_s4.vx_cmd = 0.0f;
        g_track_debug_s4.vw_cmd = 0.0f;
        return;
    }

    App_AutoTrack_Step_10ms(snap.mask,
                            snap.active_cnt,
                            s_fwd_delta,
                            s_turn_delta,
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
        robot_stop_chassis();
        g_track_debug_s4.vx_cmd = 0.0f;
        g_track_debug_s4.vw_cmd = 0.0f;

        if (s_auto_claw_triggered == 0U)
        {
            s_auto_claw_triggered = 1U;
            App_Arm_OpenClaw(APP_ARM_CLAW_OPEN_PWM, APP_ARM_CLAW_OPEN_TIME_MS);
        }

#if (APP_AUTO_FINISH_ALLOW_MANUAL_ARM != 0U)
        robot_drive_manual_arm();
#endif
    }
    else
    {
        robot_drive_chassis_xyw(auto_out.vx, auto_out.vy, auto_out.vw,
                                g_track_debug_s4_cfg.track_cfg.max_speed);
        g_track_debug_s4.vx_cmd = auto_out.vx;
        g_track_debug_s4.vw_cmd = auto_out.vw;
    }
}

void App_Robot_SetMode(Robot_Mode_e mode)
{
    if (mode > ROBOT_MODE_TRACK_DEBUG)
    {
        return;
    }

    s_mode = mode;
    s_auto_claw_triggered = 0U;
    s_fwd_delta = 0.0f;
    s_turn_delta = 0.0f;

    robot_stop_chassis();
    App_Arm_CancelSequence();

    if (s_mode == ROBOT_MODE_AUTO_MISSION)
    {
        robot_init_auto_mission_state();
    }
    else if (s_mode == ROBOT_MODE_TRACK_DEBUG)
    {
        App_TrackDebug_Init();
    }
    else
    {
        Drv_Grayscale_Deinit();
        Alg_Track_Reset();
        App_AutoTrack_Reset();
        g_track_debug_s4.run_enable = 0U;
        g_track_debug_s4.mask = 0U;
        g_track_debug_s4.active_cnt = 0U;
    }

    g_robot_watch.mode = (uint8_t)s_mode;
}

Robot_Mode_e App_Robot_GetMode(void)
{
    return s_mode;
}

void App_Robot_Init(void)
{
    memset((void *)&g_robot_watch, 0, sizeof(g_robot_watch));

    Drv_Motor_Init();
    Drv_Lora_Init();
    Drv_Servo_Init();
    Bsp_Vision_Init(APP_VISION_SEND_BOOT_BANNER);
    App_Arm_Init();

    s_mode_toggle_cooldown = 0U;
    App_Robot_SetMode(APP_ROBOT_DEFAULT_MODE);

    g_robot_watch.lora_joy_rx = 128U;
    g_robot_watch.lora_joy_ry = 128U;
    g_robot_watch.vision_stage = Bsp_Vision_GetStage();
}

void App_Robot_Step_10ms(void)
{
    uint8_t vision_hold_chassis;

    g_robot_watch.tick_cnt++;
    Drv_Lora_Process();

    /* 允许在 CubeMonitor 中直接修改 g_robot_watch.mode 切换运行模式 */
    if (g_robot_watch.mode != (uint8_t)s_mode)
    {
        if (g_robot_watch.mode <= (uint8_t)ROBOT_MODE_TRACK_DEBUG)
        {
            App_Robot_SetMode((Robot_Mode_e)g_robot_watch.mode);
        }
        else
        {
            g_robot_watch.mode = (uint8_t)s_mode;
        }
    }

#if (APP_LORA_MODE_TOGGLE_KEY_MASK != 0U)
    if (s_mode_toggle_cooldown > 0U)
    {
        s_mode_toggle_cooldown--;
    }
    if (s_mode_toggle_cooldown == 0U &&
        Drv_Lora_Get_KeyPressedEdge(APP_LORA_MODE_TOGGLE_KEY_MASK) != 0U)
    {
        Robot_Mode_e next = (s_mode == ROBOT_MODE_MANUAL)
                                ? ROBOT_MODE_AUTO_MISSION
                                : ROBOT_MODE_MANUAL;
        App_Robot_SetMode(next);
        s_mode_toggle_cooldown = APP_MODE_TOGGLE_COOLDOWN_TICKS;
    }
#endif

#if (APP_LORA_HOME_ARM_KEY_MASK != 0U)
    if (s_mode == ROBOT_MODE_MANUAL &&
        Drv_Lora_Get_KeyPressedEdge(APP_LORA_HOME_ARM_KEY_MASK) != 0U)
    {
        App_Arm_MoveToPreset(APP_ARM_PRESET_TIME_MS);
    }
#endif

    vision_hold_chassis = robot_vision_coord_10ms(App_AutoTrack_Get_State());

    switch (s_mode)
    {
        case ROBOT_MODE_AUTO_MISSION:
        {
            robot_step_auto_mission(vision_hold_chassis);
            break;
        }

        case ROBOT_MODE_MANUAL:
        {
            robot_drive_manual_chassis();
            robot_drive_manual_arm();
            break;
        }

        case ROBOT_MODE_TRACK_DEBUG:
        {
            App_TrackDebug_Step_10ms();
            if (App_TrackDebug_Is_Chassis_Override() == 0U)
            {
                robot_drive_manual_chassis();
            }
            robot_drive_manual_arm();
            break;
        }

        default:
        {
            robot_stop_chassis();
            break;
        }
    }

    App_Arm_Step_10ms();

    g_robot_watch.mode = (uint8_t)s_mode;
    g_robot_watch.auto_finished = App_AutoTrack_Is_Finished();
    g_robot_watch.auto_claw_triggered = s_auto_claw_triggered;
    g_robot_watch.lora_online = Drv_Lora_Is_Online();
    g_robot_watch.lora_keys = g_lora.key_bits;
    g_robot_watch.lora_keys_seen = g_lora.key_seen_mask;
    g_robot_watch.lora_joy_rx = g_lora.joy_rx_raw;
    g_robot_watch.lora_joy_ry = g_lora.joy_ry_raw;
}

void App_Robot_PostLoop_10ms(void)
{
    if (s_mode == ROBOT_MODE_AUTO_MISSION)
    {
        float lf = Drv_Motor_Get_Current_Speed(Motor_LF);
        float lb = Drv_Motor_Get_Current_Speed(Motor_LB);
        float rb = Drv_Motor_Get_Current_Speed(Motor_RB);
        float rf = Drv_Motor_Get_Current_Speed(Motor_RF);

        s_fwd_delta  = 0.25f * (lf + lb + rb + rf);
        s_turn_delta = 0.25f * (lf + lb - rb - rf);
    }
    else if (s_mode == ROBOT_MODE_TRACK_DEBUG)
    {
        App_TrackDebug_PostLoop_10ms();
    }
}
