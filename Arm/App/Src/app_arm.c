#include "app_arm.h"
#include "drv_servo.h"
#include <string.h>

volatile App_Arm_Watch_t g_arm_watch;

static uint16_t s_pos[APP_ARM_SERVO_COUNT] = {
    APP_ARM_HOME_POS_1,
    APP_ARM_HOME_POS_2,
    APP_ARM_HOME_POS_3,
    APP_ARM_HOME_POS_4
};

static uint8_t  s_tx_pending = 0U;                      /* 1=有舵机帧等待发送 */
static uint16_t s_pending_time_ms = 0U;                 /* 待发送帧的运动时间 ms */

static const App_Arm_PoseStep_t *s_seq_steps = 0;
static uint8_t  s_seq_count = 0U;
static uint8_t  s_seq_idx = 0U;
static uint8_t  s_seq_active = 0U;
static uint8_t  s_seq_step_sent = 0U;                   /* 当前步骤已发出，进入驻留计数 */
static uint16_t s_seq_hold_cnt = 0U;                    /* 驻留节拍数，10ms/拍 */

static uint16_t arm_clamp_pos(int32_t val)
{
    if (val < (int32_t)APP_ARM_POS_MIN)
    {
        return APP_ARM_POS_MIN;
    }
    if (val > (int32_t)APP_ARM_POS_MAX)
    {
        return APP_ARM_POS_MAX;
    }
    return (uint16_t)val;
}

static void arm_sync_watch(void)
{
    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        g_arm_watch.pos[i] = s_pos[i];
    }
    g_arm_watch.tx_pending = s_tx_pending;
    g_arm_watch.seq_active = s_seq_active;
    g_arm_watch.seq_step_idx = s_seq_idx;
    g_arm_watch.servo_ack_ok_cnt = Drv_Servo_GetOkCount();
}

static void arm_queue_tx(uint16_t time_ms)
{
    s_pending_time_ms = time_ms;
    s_tx_pending = 1U;
}

static void arm_try_flush_tx(void)
{
    if (s_tx_pending == 0U)
    {
        return;
    }

    if (Drv_Servo_MoveSync4(s_pos, s_pending_time_ms) != 0U)
    {
        s_tx_pending = 0U;
        g_arm_watch.tx_ok_cnt++;
        if (s_seq_active != 0U)
        {
            s_seq_step_sent = 1U;
        }
    }
    else
    {
        g_arm_watch.tx_busy_retry_cnt++;
    }
}

/* 上电后以 1s 平稳归中 */
void App_Arm_Init(void)
{
    s_pos[ARM_JOINT_BASE]     = APP_ARM_HOME_POS_1;
    s_pos[ARM_JOINT_SHOULDER] = APP_ARM_HOME_POS_2;
    s_pos[ARM_JOINT_ELBOW]    = APP_ARM_HOME_POS_3;
    s_pos[ARM_JOINT_GRIPPER]  = APP_ARM_HOME_POS_4;

    s_seq_steps = 0;
    s_seq_count = 0U;
    s_seq_idx = 0U;
    s_seq_active = 0U;
    s_seq_step_sent = 0U;
    s_seq_hold_cnt = 0U;

    memset((void *)&g_arm_watch, 0, sizeof(g_arm_watch));

    arm_queue_tx(APP_ARM_INIT_TIME_MS);
    arm_try_flush_tx();
    arm_sync_watch();
}

/* 手动增量控制，10ms 调用一次 */
void App_Arm_ManualStep_10ms(uint8_t key_bits, uint8_t joy_rx, uint8_t joy_ry)
{
    int32_t next_pos[APP_ARM_SERVO_COUNT];
    uint8_t changed = 0U;

    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        next_pos[i] = (int32_t)s_pos[i];
    }

    /* 按键由 app_config.h 配置，右摇杆控制 2 号肩部与 3 号肘部 */
    if ((key_bits & (uint8_t)APP_LORA_ARM_BASE_RIGHT_KEY_MASK) != 0U) { next_pos[ARM_JOINT_BASE]    += (int32_t)APP_ARM_MANUAL_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_BASE_LEFT_KEY_MASK)  != 0U) { next_pos[ARM_JOINT_BASE]    -= (int32_t)APP_ARM_MANUAL_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_CLAW_OPEN_KEY_MASK)  != 0U) { next_pos[ARM_JOINT_GRIPPER] += (int32_t)APP_ARM_MANUAL_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_CLAW_CLOSE_KEY_MASK) != 0U) { next_pos[ARM_JOINT_GRIPPER] -= (int32_t)APP_ARM_MANUAL_STEP_P; }

    if (joy_rx > APP_ARM_JOY_HIGH_THRESH)     { next_pos[ARM_JOINT_ELBOW] += (int32_t)APP_ARM_MANUAL_STEP_P; }
    else if (joy_rx < APP_ARM_JOY_LOW_THRESH) { next_pos[ARM_JOINT_ELBOW] -= (int32_t)APP_ARM_MANUAL_STEP_P; }

    if (joy_ry > APP_ARM_JOY_HIGH_THRESH)     { next_pos[ARM_JOINT_SHOULDER] += (int32_t)APP_ARM_MANUAL_STEP_P; }
    else if (joy_ry < APP_ARM_JOY_LOW_THRESH) { next_pos[ARM_JOINT_SHOULDER] -= (int32_t)APP_ARM_MANUAL_STEP_P; }

    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        uint16_t clamped = arm_clamp_pos(next_pos[i]);
        if (clamped != s_pos[i])
        {
            s_pos[i] = clamped;
            changed = 1U;
        }
    }

    if (changed != 0U)
    {
        /* 人工接管时退出自动序列并标记下发 T=0 跟手帧 */
        s_seq_active = 0U;
        arm_queue_tx(0U);
    }
}

void App_Arm_SetPose(const uint16_t target[APP_ARM_SERVO_COUNT], uint16_t time_ms)
{
    if (target == 0)
    {
        return;
    }

    s_seq_active = 0U;
    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        s_pos[i] = arm_clamp_pos((int32_t)target[i]);
    }
    arm_queue_tx(time_ms);
}

void App_Arm_Home(uint16_t time_ms)
{
    const uint16_t home[APP_ARM_SERVO_COUNT] = {
        APP_ARM_HOME_POS_1,
        APP_ARM_HOME_POS_2,
        APP_ARM_HOME_POS_3,
        APP_ARM_HOME_POS_4
    };
    g_arm_watch.claw_opened = 0U;
    App_Arm_SetPose(home, time_ms);
}

void App_Arm_MoveToPreset(uint16_t time_ms)
{
    const uint16_t preset[APP_ARM_SERVO_COUNT] = {
        APP_ARM_PRESET_POS_1,
        APP_ARM_PRESET_POS_2,
        APP_ARM_PRESET_POS_3,
        APP_ARM_PRESET_POS_4
    };
    g_arm_watch.claw_opened = 0U;
    App_Arm_SetPose(preset, time_ms);
}

void App_Arm_OpenClaw(uint16_t open_pwm, uint16_t time_ms)
{
    s_seq_active = 0U;
    s_pos[ARM_JOINT_GRIPPER] = arm_clamp_pos((int32_t)open_pwm);
    g_arm_watch.claw_opened = 1U;
    arm_queue_tx(time_ms);
}

void App_Arm_CloseClaw(uint16_t close_pwm, uint16_t time_ms)
{
    s_seq_active = 0U;
    s_pos[ARM_JOINT_GRIPPER] = arm_clamp_pos((int32_t)close_pwm);
    g_arm_watch.claw_opened = 0U;
    arm_queue_tx(time_ms);
}

uint8_t App_Arm_StartSequence(const App_Arm_PoseStep_t *steps, uint8_t step_count)
{
    if (steps == 0 || step_count == 0U)
    {
        return 0U;
    }

    s_seq_steps = steps;
    s_seq_count = step_count;
    s_seq_idx = 0U;
    s_seq_active = 1U;
    s_seq_step_sent = 0U;
    s_seq_hold_cnt = 0U;

    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        s_pos[i] = arm_clamp_pos((int32_t)s_seq_steps[0].pos[i]);
    }
    arm_queue_tx(s_seq_steps[0].duration_ms);
    return 1U;
}

void App_Arm_CancelSequence(void)
{
    s_seq_active = 0U;
    s_seq_step_sent = 0U;
    s_seq_hold_cnt = 0U;
}

uint8_t App_Arm_IsBusy(void)
{
    return (s_seq_active != 0U || s_tx_pending != 0U) ? 1U : 0U;
}

void App_Arm_GetCurrentPos(uint16_t out_pos[APP_ARM_SERVO_COUNT])
{
    if (out_pos == 0)
    {
        return;
    }
    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        out_pos[i] = s_pos[i];
    }
}

/* 10ms 周期调度：轮询回传、推进动作序列与发送排队帧 */
void App_Arm_Step_10ms(void)
{
    Drv_Servo_Poll();

    if (s_seq_active != 0U && s_seq_steps != 0)
    {
        if (s_seq_step_sent != 0U)
        {
            s_seq_hold_cnt++;
            if (s_seq_hold_cnt >= s_seq_steps[s_seq_idx].hold_ticks)
            {
                s_seq_idx++;
                if (s_seq_idx >= s_seq_count)
                {
                    s_seq_active = 0U;
                }
                else
                {
                    s_seq_step_sent = 0U;
                    s_seq_hold_cnt = 0U;
                    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
                    {
                        s_pos[i] = arm_clamp_pos((int32_t)s_seq_steps[s_seq_idx].pos[i]);
                    }
                    arm_queue_tx(s_seq_steps[s_seq_idx].duration_ms);
                }
            }
        }
    }

    arm_try_flush_tx();
    arm_sync_watch();
}
