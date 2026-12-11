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

static Robot_Mode_e curMode = ROBOT_DEFAULT_MODE;
static uint16_t startDelay;
static uint8_t forkArmDone, clawDone, prevSide, prevRoute;
static uint8_t modeCd, modeCnt, modeLatch, presetCnt, presetLatch;
static float fwdDelta, turnDelta;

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
    float vx = 0.0f, vy = 0.0f, vw = 0.0f;

    if (!Drv_Lora_Is_Online()) {
        stop_chassis();
        return;
    }
    uint8_t keys = Drv_Lora_Get_KeyBits();
    float spin = WHEEL_RPM_TO_CNT(MANUAL_SPIN_RPM);
    Drv_Lora_Get_Chassis_Speed(WHEEL_SPEED_LIMIT, &vx, &vy);
    vx *= MANUAL_VX_SIGN;
    vy *= MANUAL_VY_SIGN;

    if ((keys & LORA_KEY_SPIN_CCW_MASK) != 0U)
        vw += spin;
    if ((keys & LORA_KEY_SPIN_CW_MASK) != 0U)
        vw -= spin;
    drive_xyw(vx, vy, vw, WHEEL_SPEED_LIMIT);
}

static void manual_arm(void)
{
    uint8_t keys = 0U, rx = 128U, ry = 128U;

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
    if (*cnt < 2U)
        (*cnt)++;
    if (ready && !*latch) {
        if (*cnt >= 2U) {
            *latch = 1U;
            return 1U;
        }
    }
    return 0U;
}

static void init_auto(void)
{
    Drv_Grayscale_Init();
    Alg_Track_Init();
    App_AutoTrack_Init((AutoTrack_Side_e)g_robot.side, (AutoTrack_Route_e)g_robot.route);

    startDelay = 0U;
    prevSide = g_robot.side;
    prevRoute = (uint8_t)App_AutoTrack_Get_Route();
    g_robot.route = prevRoute;
    g_robot.autoState = (uint8_t)App_AutoTrack_Get_State();
}

/** @brief 自动模式单拍调度：先等发车延时与视觉信号，再执行全流程循迹和机械臂联动 */
static void auto_step(void)
{
    Grayscale_Data_t gray;
    App_AutoTrack_Output_t out;

    Drv_Grayscale_Update();
    Drv_Grayscale_Get_Data(&gray);

    if (g_robot.side != prevSide) {
        App_AutoTrack_Set_Side((AutoTrack_Side_e)g_robot.side);
        prevSide = g_robot.side;
    }
    if (g_robot.route != prevRoute) {
        App_AutoTrack_Set_Route((AutoTrack_Route_e)g_robot.route);
        prevRoute = g_robot.route;
    }

    uint8_t visHold = App_AutoTrack_VisionStep();
    prevRoute = (uint8_t)App_AutoTrack_Get_Route();
    g_robot.route = prevRoute;

    if (startDelay < AUTO_START_DELAY_TICKS) {
        startDelay++;
        stop_chassis();
        return;
    }
    if (visHold) {
        stop_chassis();
        return;
    }

    App_AutoTrack_Step_10ms(gray.mask, gray.active_cnt, fwdDelta, turnDelta, &out);
    g_robot.autoState = (uint8_t)out.fsmState;

    if (!forkArmDone && out.forkSeen) {
        forkArmDone = 1U;
        app_arm_preset_hold_claw(ARM_PRESET_MS);
    }

    if (out.finished) {
        stop_chassis();
        if (!clawDone) {
            clawDone = 1U;
            app_arm_open_claw(ARM_CLAW_OPEN_PWM, ARM_CLAW_OPEN_MS);
        }
#if (AUTO_FINISH_MANUAL_ARM != 0U)
        manual_arm();
#endif
    } else {
        drive_xyw(out.vx, out.vy, out.vw, out.maxSpeed);
    }
}

/** @brief 切换手/自动模式，立即停车并重置状态机和里程增量 */
void App_Robot_SetMode(Robot_Mode_e mode)
{
    curMode = mode;
    forkArmDone = 0U;
    clawDone = 0U;
    fwdDelta = 0.0f;
    turnDelta = 0.0f;
    stop_chassis();

    if (curMode == ROBOT_MODE_AUTO_MISSION) {
        init_auto();
    } else {
        Drv_Grayscale_Deinit();
        Alg_Track_Reset();
        App_AutoTrack_Reset();
        g_robot.autoState = (uint8_t)AUTO_STATE_IDLE;
    }
    g_robot.mode = (uint8_t)curMode;
}

/** @brief 整车上电初始化：依次启动电机、LoRa、视觉串口与机械臂 */
void App_Robot_Init(void)
{
    g_robot.mode = (uint8_t)ROBOT_DEFAULT_MODE;
    g_robot.side = (uint8_t)APP_AUTO_TRACK_DEFAULT_SIDE;
    g_robot.route = (uint8_t)APP_AUTO_TRACK_DEFAULT_ROUTE;
    g_robot.autoState = (uint8_t)AUTO_STATE_IDLE;

    Drv_Motor_Init();
    Drv_Lora_Init();
    bsp_vision_init(VISION_BOOT_BANNER);
    app_arm_init();
    App_Robot_SetMode(ROBOT_DEFAULT_MODE);
}

/** @brief 10ms 主控制节拍：处理遥控指令、手自动切换、底盘/机械臂任务和定时锁定 */
void App_Robot_Step_10ms(void)
{
    uint8_t presetHit = 0U;

    Drv_Lora_Process();
    uint8_t keys = Drv_Lora_Get_KeyBits();
    uint8_t online = Drv_Lora_Is_Online();

    if (g_robot.mode != (uint8_t)curMode) {
        if (g_robot.mode <= ROBOT_MODE_AUTO_MISSION)
            App_Robot_SetMode((Robot_Mode_e)g_robot.mode);
        else
            g_robot.mode = (uint8_t)curMode;
    }

    if (modeCd > 0U)
        modeCd--;

    uint8_t modeKey = online && ((keys & LORA_KEY_MODE) != 0U);
    if (key_confirm(modeKey, modeCd == 0U, &modeCnt, &modeLatch)) {
        if (curMode == ROBOT_MODE_MANUAL)
            App_Robot_SetMode(ROBOT_MODE_AUTO_MISSION);
        else
            App_Robot_SetMode(ROBOT_MODE_MANUAL);
        modeCd = MODE_COOLDOWN_TICKS;
    }

    uint8_t presetKey = 0U;
    if (curMode == ROBOT_MODE_MANUAL && online)
        presetKey = (keys & LORA_KEY_PRESET) != 0U;
    if (key_confirm(presetKey, 1U, &presetCnt, &presetLatch)) {
        presetHit = 1U;
        app_arm_preset(ARM_PRESET_MS);
    }

    if (curMode == ROBOT_MODE_AUTO_MISSION) {
        auto_step();
    } else {
        manual_chassis();
        if (!presetHit)
            manual_arm();
    }
    app_arm_tick();
}

/** @brief 电机闭环后的 10ms 里程更新，把四轮速度合成直行与转向脉冲增量 */
void App_Robot_PostLoop_10ms(void)
{
    if (curMode != ROBOT_MODE_AUTO_MISSION)
        return;

    float lf = Drv_Motor_Get_Current_Speed(Motor_LF);
    float lb = Drv_Motor_Get_Current_Speed(Motor_LB);
    float rb = Drv_Motor_Get_Current_Speed(Motor_RB);
    float rf = Drv_Motor_Get_Current_Speed(Motor_RF);
    fwdDelta = 0.25f * (lf + lb + rb + rf);
    turnDelta = 0.25f * (lf + lb - rb - rf);
}
