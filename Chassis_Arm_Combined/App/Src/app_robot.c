#include "app_robot.h"
#include "app_arm.h"
#include "app_auto_track.h"
#include "app_track_debug.h"
#include "alg_mecanum.h"
#include "alg_track.h"
#include "drv_Lora.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include "bsp_vision.h"
#include <string.h>

volatile Robot_Watch_t g_robot_watch;

static Robot_Mode_e s_mode = ROBOT_DEFAULT_MODE;
static uint8_t fork_arm_done, claw_done;
static uint8_t mode_cd, mode_cnt, mode_latch, preset_cnt, preset_latch;
static float s_fwd_delta, s_turn_delta;

static void stop_chassis(void) { Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f); }

static void stop_auto(void) {
    stop_chassis();
    g_track_debug_s4.vx_cmd = 0.0f;
    g_track_debug_s4.vw_cmd = 0.0f;
}

static void drive_xyw(float vx, float vy, float vw, float cap) {
    Mecanum_Wheel_Speed_t w;
    Mecanum_Calculate(vx, vy, vw, cap, &w);
    Drv_Motor_Set_All_Speed(w.lf, w.lb, w.rb, w.rf);
}

static void manual_chassis(void) {
    if (!Drv_Lora_Is_Online()) {
        stop_chassis();
        return;
    }
    float vx = 0.0f, vy = 0.0f, vw = 0.0f;
    uint8_t keys = Drv_Lora_Get_KeyBits();
    float spin = WHEEL_RPM_TO_CNT(MANUAL_SPIN_RPM);

    Drv_Lora_Get_Chassis_Speed(WHEEL_SPEED_LIMIT, &vx, &vy);
    vx *= MANUAL_VX_SIGN;
    vy *= MANUAL_VY_SIGN;
    if (keys & LORA_KEY_SPIN_CCW_MASK)
        vw += spin;
    if (keys & LORA_KEY_SPIN_CW_MASK)
        vw -= spin;
    drive_xyw(vx, vy, vw, WHEEL_SPEED_LIMIT);
}

static void manual_arm(void) {
    uint8_t keys = 0U, rx = 128U, ry = 128U;
    Drv_Lora_Get_Arm_Input(&keys, &rx, &ry);
    app_arm_task(keys, rx, ry);
}

static uint8_t key_confirm(uint8_t down, uint8_t ready, uint8_t *cnt, uint8_t *latch) {
    if (!down) {
        *cnt = 0U;
        *latch = 0U;
        return 0U;
    }
    if (*cnt < 2U)
        (*cnt)++;
    if (ready && !*latch && *cnt >= 2U) {
        *latch = 1U;
        return 1U;
    }
    return 0U;
}

static void init_auto(void) {
    Drv_Grayscale_Init();
    Alg_Track_Init();
    App_AutoTrack_Get_Default_Config(&g_track_debug_s4_cfg);
    App_AutoTrack_Init(&g_track_debug_s4_cfg);

    memset((void *)&g_track_debug_s4, 0, sizeof(g_track_debug_s4));
    g_track_debug_s4.run_enable = 1U;
    g_track_debug_s4.side = (uint8_t)g_track_debug_s4_cfg.side;
    g_track_debug_s4.route = (uint8_t)g_track_debug_s4_cfg.route;
    g_track_debug_s4.fsm_state = (uint8_t)App_AutoTrack_Get_State();
}

static uint8_t vision_step(AutoTrack_State_e chassis_state) {
    VisionFrame_t vis;
    uint32_t rx_cnt = 0U, err_cnt = 0U;
    uint8_t stage = bsp_vision_get_stage();
    uint8_t hold = 0U;

    bsp_vision_get_filtered(stage, &vis);
    bsp_vision_get_stats(&rx_cnt, &err_cnt);
    g_robot_watch.vision_stage = stage;
    g_robot_watch.vision_rx_cnt = rx_cnt;
    g_robot_watch.vision_err_cnt = err_cnt;
    g_robot_watch.vision = vis;

#if (VISION_AUTO_HOOKS != 0U)
    if (chassis_state == AUTO_STATE_LEAVE_START &&
        vis.plate >= AUTO_TRACK_ROUTE_1 && vis.plate <= AUTO_TRACK_ROUTE_3)
        App_AutoTrack_Set_Route((AutoTrack_Route_e)vis.plate);
    if (stage == 1U && (chassis_state == AUTO_STATE_CIRCLE_EXIT || chassis_state == AUTO_STATE_TO_TUNNEL)) {
        bsp_vision_set_stage(2U);
        for (uint8_t i = 0U; i < 3U; i++)
            bsp_vision_send_cmd(2U);
    }
    if (chassis_state == AUTO_STATE_TO_TUNNEL && (vis.light == 1U || vis.light == 3U))
        hold = 1U;
#else
    (void)chassis_state;
#endif
    return hold;
}

static void auto_step(uint8_t vis_hold) {
    Grayscale_Data_t snap;
    App_AutoTrack_Output_t out;

    Drv_Grayscale_Update();
    Drv_Grayscale_Get_Data(&snap);
    g_track_debug_s4.mask = snap.mask;
    g_track_debug_s4.active_cnt = snap.active_cnt;
    g_track_debug_s4.sample_ticks++;

    if (!g_track_debug_s4.run_enable || g_track_debug_s4.sample_ticks <= AUTO_START_DELAY_TICKS) {
        App_AutoTrack_Reset();
        fork_arm_done = 0U;
        claw_done = 0U;
        stop_auto();
        return;
    }

    App_AutoTrack_Set_Side((AutoTrack_Side_e)g_track_debug_s4.side);
    App_AutoTrack_Set_Route((AutoTrack_Route_e)g_track_debug_s4.route);
    if (vis_hold) {
        stop_auto();
        return;
    }

    App_AutoTrack_Step_10ms(snap.mask, snap.active_cnt, s_fwd_delta, s_turn_delta, &g_track_debug_s4_cfg, &out);
    App_TrackDebug_SyncS4(&out);

    if (!fork_arm_done && out.fork_seen) {
        fork_arm_done = 1U;
        app_arm_preset_hold_claw(ARM_PRESET_MS);
    }

    if (out.finished) {
        stop_auto();
        if (!claw_done) {
            claw_done = 1U;
            app_arm_open_claw(ARM_CLAW_OPEN_PWM, ARM_CLAW_OPEN_MS);
        }
#if (AUTO_FINISH_MANUAL_ARM != 0U)
        manual_arm();
#endif
    } else {
        drive_xyw(out.vx, out.vy, out.vw, g_track_debug_s4_cfg.track_cfg.max_speed);
        g_track_debug_s4.vx_cmd = out.vx;
        g_track_debug_s4.vw_cmd = out.vw;
    }
}

void App_Robot_SetMode(Robot_Mode_e mode) {
    s_mode = mode;
    fork_arm_done = 0U;
    claw_done = 0U;
    s_fwd_delta = 0.0f;
    s_turn_delta = 0.0f;
    stop_chassis();

    if (s_mode == ROBOT_MODE_AUTO_MISSION) {
        init_auto();
    } else if (s_mode == ROBOT_MODE_TRACK_DEBUG) {
        App_TrackDebug_Init();
    } else {
        Drv_Grayscale_Deinit();
        Alg_Track_Reset();
        App_AutoTrack_Reset();
        g_track_debug_s4.run_enable = 0U;
        g_track_debug_s4.mask = 0U;
        g_track_debug_s4.active_cnt = 0U;
    }
    g_robot_watch.mode = (uint8_t)s_mode;
}

void App_Robot_Init(void) {
    memset((void *)&g_robot_watch, 0, sizeof(g_robot_watch));
    Drv_Motor_Init();
    Drv_Lora_Init();
    bsp_vision_init(VISION_BOOT_BANNER);
    app_arm_init();
    App_Robot_SetMode(ROBOT_DEFAULT_MODE);
    g_robot_watch.lora_joy_rx = 128U;
    g_robot_watch.lora_joy_ry = 128U;
    g_robot_watch.vision_stage = bsp_vision_get_stage();
}

void App_Robot_Step_10ms(void) {
    uint8_t keys, online, preset_hit = 0U;

    g_robot_watch.tick_cnt++;
    Drv_Lora_Process();
    keys = Drv_Lora_Get_KeyBits();
    online = Drv_Lora_Is_Online();

    if (g_robot_watch.mode != (uint8_t)s_mode) {
        if (g_robot_watch.mode <= ROBOT_MODE_TRACK_DEBUG)
            App_Robot_SetMode((Robot_Mode_e)g_robot_watch.mode);
        else
            g_robot_watch.mode = (uint8_t)s_mode;
    }

    if (mode_cd > 0U)
        mode_cd--;
    if (key_confirm(online && (keys & LORA_KEY_MODE), mode_cd == 0U, &mode_cnt, &mode_latch)) {
        App_Robot_SetMode((s_mode == ROBOT_MODE_MANUAL) ? ROBOT_MODE_AUTO_MISSION : ROBOT_MODE_MANUAL);
        mode_cd = MODE_COOLDOWN_TICKS;
    }
    if (key_confirm(s_mode == ROBOT_MODE_MANUAL && online && (keys & LORA_KEY_PRESET), 1U, &preset_cnt, &preset_latch)) {
        preset_hit = 1U;
        app_arm_preset(ARM_PRESET_MS);
    }

    uint8_t vis_hold = vision_step(App_AutoTrack_Get_State());
    if (s_mode == ROBOT_MODE_AUTO_MISSION) {
        auto_step(vis_hold);
    } else if (s_mode == ROBOT_MODE_MANUAL) {
        manual_chassis();
        if (!preset_hit)
            manual_arm();
    } else if (s_mode == ROBOT_MODE_TRACK_DEBUG) {
        App_TrackDebug_Step_10ms();
        if (!App_TrackDebug_Is_Chassis_Override())
            manual_chassis();
        manual_arm();
    } else {
        stop_chassis();
    }

    app_arm_tick();
    g_robot_watch.mode = (uint8_t)s_mode;
    g_robot_watch.auto_finished = App_AutoTrack_Is_Finished();
    g_robot_watch.auto_claw_triggered = claw_done;
    g_robot_watch.lora_online = online;
    g_robot_watch.lora_keys = g_lora.key_bits;
    g_robot_watch.lora_keys_seen = g_lora.key_seen_mask;
    g_robot_watch.lora_joy_rx = g_lora.joy_rx_raw;
    g_robot_watch.lora_joy_ry = g_lora.joy_ry_raw;
}

void App_Robot_PostLoop_10ms(void) {
    if (s_mode == ROBOT_MODE_AUTO_MISSION) {
        float lf = Drv_Motor_Get_Current_Speed(Motor_LF);
        float lb = Drv_Motor_Get_Current_Speed(Motor_LB);
        float rb = Drv_Motor_Get_Current_Speed(Motor_RB);
        float rf = Drv_Motor_Get_Current_Speed(Motor_RF);
        s_fwd_delta = 0.25f * (lf + lb + rb + rf);
        s_turn_delta = 0.25f * (lf + lb - rb - rf);
    } else if (s_mode == ROBOT_MODE_TRACK_DEBUG) {
        App_TrackDebug_PostLoop_10ms();
    }
}
