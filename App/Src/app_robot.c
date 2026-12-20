#include "app_robot.h"
#include "app_arm.h"
#include "app_auto_track.h"
#include "app_vision_hook.h"
#include "alg_mecanum.h"
#include "alg_track.h"
#include "drv_Lora.h"
#include "drv_grayscale.h"
#include "drv_motor.h"

volatile Robot_Status_t g_robot_status;

static Robot_Mode_e current_mode = ROBOT_DEFAULT_MODE;
static uint16_t auto_start_delay_counter = 0U;
static uint8_t auto_start_gate_passed = 0U;
static uint8_t vision_route_received = 0U;
static uint8_t fork_arm_folded = 0U;
static uint8_t finish_claw_opened = 0U;
static uint8_t synced_field_color = DEFAULT_FIELD_COLOR;
static uint8_t synced_route = DEFAULT_ROUTE_ID;
static uint8_t mode_key_cooldown = 0U;
static uint8_t mode_key_confirm_ticks = 0U;
static uint8_t mode_key_latched = 0U;
static uint8_t preset_key_confirm_ticks = 0U;
static uint8_t preset_key_latched = 0U;
static float forward_pulse_delta = 0.0f;
static float turn_pulse_delta = 0.0f;

static void stop_chassis(void)
{
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
}

static void drive_chassis_xyw(float forward_speed, float lateral_speed, float turn_speed, float speed_limit)
{
    Mecanum_Wheel_Speed_t wheel_speed;

    Mecanum_Calculate(forward_speed, lateral_speed, turn_speed, speed_limit, &wheel_speed);
    Drv_Motor_Set_All_Speed(wheel_speed.lf, wheel_speed.lb, wheel_speed.rb, wheel_speed.rf);
}

/* 手动模式底盘控制：读取 LoRa 左摇杆和自转按键，遥控掉线时立即停车 */
static void run_manual_chassis(void)
{
    float forward_speed = 0.0f;
    float lateral_speed = 0.0f;
    float turn_speed = 0.0f;
    uint8_t key_bits;
    float spin_speed;

    if (Drv_Lora_Is_Online() == 0U) {
        stop_chassis();
        return;
    }

    key_bits = Drv_Lora_Get_KeyBits();
    spin_speed = WHEEL_RPM_TO_CNT(MANUAL_SPIN_RPM);
    Drv_Lora_Get_Chassis_Speed(WHEEL_SPEED_LIMIT, &forward_speed, &lateral_speed);
    forward_speed *= MANUAL_VX_SIGN;
    lateral_speed *= MANUAL_VY_SIGN;

    if ((key_bits & LORA_KEY_SPIN_CCW_MASK) != 0U) {
        turn_speed += spin_speed;
    }
    if ((key_bits & LORA_KEY_SPIN_CW_MASK) != 0U) {
        turn_speed -= spin_speed;
    }

    drive_chassis_xyw(forward_speed, lateral_speed, turn_speed, WHEEL_SPEED_LIMIT);
}

static void run_manual_arm(void)
{
    uint8_t key_bits = 0U;
    uint8_t joy_right_x = ARM_JOY_CENTER;
    uint8_t joy_right_y = ARM_JOY_CENTER;

    Drv_Lora_Get_Arm_Input(&key_bits, &joy_right_x, &joy_right_y);
    app_arm_task(key_bits, joy_right_x, joy_right_y);
}

/* 按键连续按下 2 拍且冷却允许时触发一次并锁存，防止单次按住重复切换 */
static uint8_t confirm_button_press(uint8_t is_pressed,
                                    uint8_t allow_trigger,
                                    uint8_t *press_ticks,
                                    uint8_t *latched)
{
    if (is_pressed == 0U) {
        *press_ticks = 0U;
        *latched = 0U;
        return 0U;
    }

    if (*press_ticks < KEY_CONFIRM_TICKS) {
        (*press_ticks)++;
    }
    if (allow_trigger == 0U) {
        return 0U;
    }
    if (*latched != 0U) {
        return 0U;
    }
    if (*press_ticks >= KEY_CONFIRM_TICKS) {
        *latched = 1U;
        return 1U;
    }
    return 0U;
}

static void init_auto_mission(void)
{
    App_VisionHook_StartAuto();
    Drv_Grayscale_Init();
    Alg_Track_Init();
    App_AutoTrack_Init((Field_Color_e)g_robot_status.field_color,
                       (Track_Route_e)g_robot_status.selected_route);

    auto_start_delay_counter = 0U;
    auto_start_gate_passed = 0U;
    vision_route_received = 0U;
    synced_field_color = g_robot_status.field_color;
    synced_route = g_robot_status.selected_route;
    g_robot_status.track_stage = (uint8_t)TRACK_STAGE_LEAVE_START;
}

static void sync_watch_track_settings(void)
{
    if (g_robot_status.field_color != synced_field_color) {
        App_AutoTrack_SetFieldColor((Field_Color_e)g_robot_status.field_color);
        synced_field_color = g_robot_status.field_color;
    }

    if (g_robot_status.selected_route != synced_route) {
        App_AutoTrack_SetRoute((Track_Route_e)g_robot_status.selected_route);
        synced_route = g_robot_status.selected_route;
    }
}

/* 自动模式单拍执行：先通过发车延时与视觉车牌闸门，随后推进全流程循迹与机械臂联动 */
static void run_auto_mission_step(void)
{
    Grayscale_Data_t grayscale_data;
    AutoTrack_Command_t track_command;

    Drv_Grayscale_Update();
    Drv_Grayscale_Get_Data(&grayscale_data);
    sync_watch_track_settings();

    /* 发车闸门：满 1.0 秒；开启视觉联动时还需收到有效车牌（1/2/3）后才发车 */
    if (auto_start_gate_passed == 0U) {
        uint8_t vision_route = 0U;

        if (auto_start_delay_counter < AUTO_START_DELAY_TICKS) {
            auto_start_delay_counter++;
        }
        if (App_VisionHook_TrySelectRoute(&vision_route) != 0U) {
            App_AutoTrack_SetRoute((Track_Route_e)vision_route);
            synced_route = vision_route;
            g_robot_status.selected_route = vision_route;
            vision_route_received = 1U;
        }

        if (auto_start_delay_counter < AUTO_START_DELAY_TICKS) {
            stop_chassis();
            return;
        }
#if (VISION_AUTO_HOOKS != 0U)
        if (vision_route_received == 0U) {
            stop_chassis();
            return;
        }
#endif
        auto_start_gate_passed = 1U;
        App_VisionHook_FinishStartGate();
    }

    App_AutoTrack_Step_10ms(grayscale_data.mask,
                            grayscale_data.active_cnt,
                            forward_pulse_delta,
                            turn_pulse_delta,
                            &track_command);
    g_robot_status.track_stage = (uint8_t)track_command.stage;

    /* 经过三岔路口时自动收臂，同时将 4 号夹爪收紧至标定脉宽 */
    if (fork_arm_folded == 0U) {
        if (track_command.fork_reached != 0U) {
            fork_arm_folded = 1U;
            app_arm_preset_with_claw(ARM_FORK_CLAW_PWM, ARM_PRESET_MS);
        }
    }

    /* 倒车进搭建区停稳后张开夹爪放块（仅触发一次） */
    if (finish_claw_opened == 0U) {
        if (track_command.finish_claw_open != 0U) {
            finish_claw_opened = 1U;
            app_arm_open_claw(ARM_CLAW_OPEN_PWM, ARM_CLAW_OPEN_TIME_MS);
        }
    }

    if (track_command.mission_finished != 0U) {
        stop_chassis();
#if (AUTO_FINISH_ALLOW_MANUAL_ARM != 0U)
        run_manual_arm();
#endif
        return;
    }

    drive_chassis_xyw(track_command.forward_speed,
                      track_command.lateral_speed,
                      track_command.turn_speed,
                      track_command.max_wheel_speed);
}

void App_Robot_SetMode(Robot_Mode_e mode)
{
    current_mode = mode;
    fork_arm_folded = 0U;
    finish_claw_opened = 0U;
    forward_pulse_delta = 0.0f;
    turn_pulse_delta = 0.0f;
    stop_chassis();

    if (current_mode == ROBOT_MODE_AUTO_MISSION) {
        init_auto_mission();
    } else {
        App_VisionHook_StopAuto();
        Drv_Grayscale_Deinit();
        Alg_Track_Reset();
        App_AutoTrack_Reset();
        g_robot_status.track_stage = (uint8_t)TRACK_STAGE_IDLE;
    }

    g_robot_status.run_mode = (uint8_t)current_mode;
}

void App_Robot_Init(void)
{
    g_robot_status.run_mode = (uint8_t)ROBOT_DEFAULT_MODE;
    g_robot_status.field_color = DEFAULT_FIELD_COLOR;
    g_robot_status.selected_route = DEFAULT_ROUTE_ID;
    g_robot_status.track_stage = (uint8_t)TRACK_STAGE_IDLE;

    Drv_Motor_Init();
    Drv_Lora_Init();
    App_VisionHook_Init();
    app_arm_init();
    App_Robot_SetMode(ROBOT_DEFAULT_MODE);
}

void App_Robot_Step_10ms(void)
{
    uint8_t preset_triggered = 0U;
    uint8_t key_bits;
    uint8_t lora_online;
    uint8_t mode_key_pressed = 0U;
    uint8_t preset_key_pressed = 0U;
    uint8_t cooldown_ready;

    Drv_Lora_Process();
    key_bits = Drv_Lora_Get_KeyBits();
    lora_online = Drv_Lora_Is_Online();

    if (g_robot_status.run_mode != (uint8_t)current_mode) {
        if (g_robot_status.run_mode <= (uint8_t)ROBOT_MODE_AUTO_MISSION) {
            App_Robot_SetMode((Robot_Mode_e)g_robot_status.run_mode);
        } else {
            g_robot_status.run_mode = (uint8_t)current_mode;
        }
    }

    if (mode_key_cooldown > 0U) {
        mode_key_cooldown--;
    }
    cooldown_ready = (uint8_t)(mode_key_cooldown == 0U);

    if (lora_online != 0U) {
        if ((key_bits & LORA_KEY_MODE) != 0U) {
            mode_key_pressed = 1U;
        }
    }

    if (confirm_button_press(mode_key_pressed,
                             cooldown_ready,
                             &mode_key_confirm_ticks,
                             &mode_key_latched) != 0U)
    {
        if (current_mode == ROBOT_MODE_MANUAL) {
            App_Robot_SetMode(ROBOT_MODE_AUTO_MISSION);
        } else {
            App_Robot_SetMode(ROBOT_MODE_MANUAL);
        }
        mode_key_cooldown = MODE_COOLDOWN_TICKS;
    }

    if (current_mode == ROBOT_MODE_MANUAL) {
        if (lora_online != 0U) {
            if ((key_bits & LORA_KEY_PRESET) != 0U) {
                preset_key_pressed = 1U;
            }
        }
    }
    if (confirm_button_press(preset_key_pressed,
                             1U,
                             &preset_key_confirm_ticks,
                             &preset_key_latched) != 0U) {
        preset_triggered = 1U;
        app_arm_preset(ARM_PRESET_MS);
    }

    if (current_mode == ROBOT_MODE_AUTO_MISSION) {
        run_auto_mission_step();
    } else {
        run_manual_chassis();
        if (preset_triggered == 0U) {
            run_manual_arm();
        }
    }

    app_arm_tick();
}

void App_Robot_PostLoop_10ms(void)
{
    float left_front_speed;
    float left_back_speed;
    float right_back_speed;
    float right_front_speed;

    if (current_mode != ROBOT_MODE_AUTO_MISSION) {
        return;
    }

    left_front_speed = Drv_Motor_Get_Current_Speed(Motor_LF);
    left_back_speed = Drv_Motor_Get_Current_Speed(Motor_LB);
    right_back_speed = Drv_Motor_Get_Current_Speed(Motor_RB);
    right_front_speed = Drv_Motor_Get_Current_Speed(Motor_RF);

    forward_pulse_delta = 0.25f * (left_front_speed + left_back_speed + right_back_speed + right_front_speed);
    turn_pulse_delta = 0.25f * (left_front_speed + left_back_speed - right_back_speed - right_front_speed);
}
