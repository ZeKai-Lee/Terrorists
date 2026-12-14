#include "app_robot.h"
#include "app_arm.h"
#include "app_auto_track.h"
#include "alg_mecanum.h"
#include "alg_track.h"
#include "drv_Lora.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include "bsp_vision.h"

volatile Robot_State_t g_robot;

static Robot_Mode_e cur_mode = ROBOT_DEFAULT_MODE;
static uint16_t start_tick;
#if (VISION_AUTO_HOOKS != 0U)
static uint8_t start_st;        /* 0=等车牌, 1=已收牌等满1s, 2=已发车并关串口 */
#endif
static uint8_t arm_done;
static uint8_t claw_done;
static uint8_t prev_side;
static uint8_t prev_route;
static uint8_t mode_cd;
static uint8_t mode_cnt;
static uint8_t mode_latch;
static uint8_t preset_cnt;
static uint8_t preset_latch;
static float fwd_delta;
static float turn_delta;

static void stop_chassis(void)
{
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
}

static void drive_xyw(float vx, float vy, float vw, float cap)
{
    Mecanum_Wheel_Speed_t wheel;

    Mecanum_Calculate(vx, vy, vw, cap, &wheel);
    Drv_Motor_Set_All_Speed(wheel.lf, wheel.lb, wheel.rb, wheel.rf);
}

/** @brief 手动模式底盘控制：读 LoRa 摇杆和自转按键输出麦轮速度，掉线立即停车 */
static void manual_chassis(void)
{
    float vx = 0.0f;
    float vy = 0.0f;
    float vw = 0.0f;
    uint8_t keys;
    float spin;

    if (!Drv_Lora_Is_Online()) {
        stop_chassis();
        return;
    }

    keys = Drv_Lora_Get_KeyBits();
    spin = WHEEL_RPM_TO_CNT(MANUAL_SPIN_RPM);
    Drv_Lora_Get_Chassis_Speed(WHEEL_SPEED_LIMIT, &vx, &vy);
    vx *= MANUAL_VX_SIGN;
    vy *= MANUAL_VY_SIGN;

    if ((keys & LORA_KEY_SPIN_CCW_MASK) != 0U) {
        vw += spin;
    }
    if ((keys & LORA_KEY_SPIN_CW_MASK) != 0U) {
        vw -= spin;
    }
    drive_xyw(vx, vy, vw, WHEEL_SPEED_LIMIT);
}

static void manual_arm(void)
{
    uint8_t keys = 0U;
    uint8_t rx = 128U;
    uint8_t ry = 128U;

    Drv_Lora_Get_Arm_Input(&keys, &rx, &ry);
    app_arm_task(keys, rx, ry);
}

/* 按键连续两拍确认并锁存，避免通信毛刺误触发 */
static uint8_t key_confirm(uint8_t down, uint8_t ready, uint8_t *cnt, uint8_t *latch)
{
    if (!down) {
        *cnt = 0U;
        *latch = 0U;
        return 0U;
    }
    if (*cnt < 2U) {
        (*cnt)++;
    }
    if (ready && !*latch) {
        if (*cnt >= 2U) {
            *latch = 1U;
            return 1U;
        }
    }
    return 0U;
}

/* 复位视觉为阶段 1（车牌识别）并清空旧帧、重开串口接收 */
static void vision_reset(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    if (bsp_vision_get_stage() != 1U) {
        for (uint8_t i = 0U; i < 3U; i++) {
            bsp_vision_send_cmd(1U);
        }
    }
    bsp_vision_reset();
#endif
}

static void init_auto(void)
{
    vision_reset();
#if (VISION_AUTO_HOOKS != 0U)
    start_st = 0U;
#endif
    Drv_Grayscale_Init();
    Alg_Track_Init();
    App_AutoTrack_Init((AutoTrack_Side_e)g_robot.side, (AutoTrack_Route_e)g_robot.route);

    start_tick = 0U;
    prev_side = (uint8_t)App_AutoTrack_Get_Side();
    prev_route = (uint8_t)App_AutoTrack_Get_Route();
    g_robot.side = prev_side;
    g_robot.route = prev_route;
    g_robot.auto_state = (uint8_t)App_AutoTrack_Get_State();
}

/** @brief 自动模式单拍调度：先等发车延时与视觉信号，再执行全流程循迹和机械臂联动 */
static void auto_step(void)
{
    Grayscale_Data_t gray;
    App_AutoTrack_Output_t out;
    uint8_t vis_hold;

    Drv_Grayscale_Update();
    Drv_Grayscale_Get_Data(&gray);

    if (g_robot.side != prev_side) {
        App_AutoTrack_Set_Side((AutoTrack_Side_e)g_robot.side);
        prev_side = (uint8_t)App_AutoTrack_Get_Side();
        g_robot.side = prev_side;
    }
    if (g_robot.route != prev_route) {
        App_AutoTrack_Set_Route((AutoTrack_Route_e)g_robot.route);
        prev_route = (uint8_t)App_AutoTrack_Get_Route();
        g_robot.route = prev_route;
    }

#if (VISION_AUTO_HOOKS != 0U)
    if (start_st < 2U) {
        VisionFrame_t vis;
        if (start_tick < AUTO_START_DELAY_TICKS) {
            start_tick++;
        }
        bsp_vision_get_filtered(1U, &vis);
        if (vis.plate >= AUTO_TRACK_ROUTE_1 && vis.plate <= AUTO_TRACK_ROUTE_3) {
            App_AutoTrack_Set_Route((AutoTrack_Route_e)vis.plate);
            g_robot.route = vis.plate;
            prev_route = vis.plate;
            start_st = 1U;
        }
        if (start_tick >= AUTO_START_DELAY_TICKS && start_st == 1U) {
            start_st = 2U;
            bsp_vision_rx_enable(0U);
        } else {
            stop_chassis();
            return;
        }
    }
#else
    if (start_tick < AUTO_START_DELAY_TICKS) {
        start_tick++;
        stop_chassis();
        return;
    }
#endif

    vis_hold = App_AutoTrack_VisionStep();
    if (vis_hold) {
        Alg_Track_Reset_Ramp();
        stop_chassis();
        return;
    }

    App_AutoTrack_Step_10ms(gray.mask, gray.active_cnt, fwd_delta, turn_delta, &out);
    g_robot.auto_state = (uint8_t)out.fsm_state;

    if (!arm_done && out.fork_seen) {
        arm_done = 1U;
        app_arm_preset_hold_claw(ARM_PRESET_MS);
    }

    if (out.finished) {
        stop_chassis();
        if (!claw_done) {
            claw_done = 1U;
            app_arm_open_claw(ARM_CLAW_OPEN_PWM, ARM_CLAW_OPEN_MS);
        }
#if (AUTO_FINISH_MANUAL_ARM != 0U)
        manual_arm();
#endif
    } else {
        drive_xyw(out.vx, out.vy, out.vw, out.max_speed);
    }
}

void App_Robot_SetMode(Robot_Mode_e mode)
{
    cur_mode = mode;
    arm_done = 0U;
    claw_done = 0U;
    fwd_delta = 0.0f;
    turn_delta = 0.0f;
    stop_chassis();

    if (cur_mode == ROBOT_MODE_AUTO_MISSION) {
        init_auto();
    } else {
        vision_reset();
        Drv_Grayscale_Deinit();
        Alg_Track_Reset();
        App_AutoTrack_Reset();
        g_robot.auto_state = (uint8_t)AUTO_STATE_IDLE;
    }
    g_robot.mode = (uint8_t)cur_mode;
}

void App_Robot_Init(void)
{
    g_robot.mode = (uint8_t)ROBOT_DEFAULT_MODE;
    g_robot.side = (uint8_t)APP_AUTO_TRACK_DEFAULT_SIDE;
    g_robot.route = (uint8_t)APP_AUTO_TRACK_DEFAULT_ROUTE;
    g_robot.auto_state = (uint8_t)AUTO_STATE_IDLE;

    Drv_Motor_Init();
    Drv_Lora_Init();
    bsp_vision_init(VISION_BOOT_BANNER);
    app_arm_init();
    App_Robot_SetMode(ROBOT_DEFAULT_MODE);
}

void App_Robot_Step_10ms(void)
{
    uint8_t preset_hit = 0U;
    uint8_t keys;
    uint8_t online;
    uint8_t mode_key;
    uint8_t preset_key = 0U;

    Drv_Lora_Process();
    keys = Drv_Lora_Get_KeyBits();
    online = Drv_Lora_Is_Online();

    if (g_robot.mode != (uint8_t)cur_mode) {
        if (g_robot.mode <= ROBOT_MODE_AUTO_MISSION) {
            App_Robot_SetMode((Robot_Mode_e)g_robot.mode);
        } else {
            g_robot.mode = (uint8_t)cur_mode;
        }
    }

    if (mode_cd > 0U) {
        mode_cd--;
    }

    mode_key = online && ((keys & LORA_KEY_MODE) != 0U);
    if (key_confirm(mode_key, mode_cd == 0U, &mode_cnt, &mode_latch)) {
        if (cur_mode == ROBOT_MODE_MANUAL) {
            App_Robot_SetMode(ROBOT_MODE_AUTO_MISSION);
        } else {
            App_Robot_SetMode(ROBOT_MODE_MANUAL);
        }
        mode_cd = MODE_COOLDOWN_TICKS;
    }

    if (cur_mode == ROBOT_MODE_MANUAL && online) {
        preset_key = (keys & LORA_KEY_PRESET) != 0U;
    }
    if (key_confirm(preset_key, 1U, &preset_cnt, &preset_latch)) {
        preset_hit = 1U;
        app_arm_preset(ARM_PRESET_MS);
    }

    if (cur_mode == ROBOT_MODE_AUTO_MISSION) {
        auto_step();
    } else {
        manual_chassis();
        if (!preset_hit) {
            manual_arm();
        }
    }
    app_arm_tick();
}

void App_Robot_PostLoop_10ms(void)
{
    float lf;
    float lb;
    float rb;
    float rf;

    if (cur_mode != ROBOT_MODE_AUTO_MISSION) {
        return;
    }

    lf = Drv_Motor_Get_Current_Speed(Motor_LF);
    lb = Drv_Motor_Get_Current_Speed(Motor_LB);
    rb = Drv_Motor_Get_Current_Speed(Motor_RB);
    rf = Drv_Motor_Get_Current_Speed(Motor_RF);
    fwd_delta = 0.25f * (lf + lb + rb + rf);
    turn_delta = 0.25f * (lf + lb - rb - rf);
}
