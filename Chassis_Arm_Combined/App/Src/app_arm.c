#include "app_arm.h"
#include "drv_servo.h"
#include <string.h>

volatile App_Arm_Watch_t g_arm_watch;

/* 这个数组用于存放四个舵机的pos值 */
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

/**
 * @brief  把任意脉宽夹紧到 500~2500us 的合法区间
 * @param  val  待夹紧的目标脉宽，允许为负
 * @return 夹紧后的脉宽，可直接下发舵机
 */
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

/**
 * @brief  把内部状态刷进 g_arm_watch，供调试器或 CubeMonitor 观察
 * @note   关键变量：s_pos、s_tx_pending、s_seq_active、s_seq_idx
 */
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

/**
 * @brief  登记一帧待发送的同步运动指令，本拍不实际发送
 * @param  time_ms  该帧的运动时间 T，单位 ms
 * @note   关键变量：s_pending_time_ms、s_tx_pending
 */
static void arm_queue_tx(uint16_t time_ms)
{
    s_pending_time_ms = time_ms;
    s_tx_pending = 1U;
}

/**
 * @brief  尝试把排队帧通过 UART3 DMA 下发，成功即清 pending
 * @note   关键变量：s_tx_pending、tx_ok_cnt、tx_busy_retry_cnt
 * @note   序列运行中下发成功会置 s_seq_step_sent；返回 0 视为 DMA 忙，留待下一拍重试
 */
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

/**
 * @brief  上电初始化：四路回中，并以 1000ms 平稳归中
 * @note   关键变量：s_pos、s_seq_*、g_arm_watch
 */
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

/**
 * @brief  按摇杆偏离中位的幅度选步长：小幅走慢档，大幅走基准档
 * @param  joy  右摇杆原始值，中位 128
 * @return 本拍应叠加的脉宽增量，单位 us
 * @note   关键变量：APP_ARM_JOY_SLOW_DEV(65)、APP_ARM_MANUAL_STEP_SLOW(2)、APP_ARM_MANUAL_STEP_P(4)
 * @note   调用方已用 88/168 挡掉死区，这里只负责分档，不判死区
 */
static uint8_t arm_joy_step(uint8_t joy)
{
    uint8_t dev = (joy >= 128U) ? (uint8_t)(joy - 128U) : (uint8_t)(128U - joy);

    return (dev > (uint8_t)APP_ARM_JOY_SLOW_DEV) ? (uint8_t)APP_ARM_MANUAL_STEP_P
                                                 : (uint8_t)APP_ARM_MANUAL_STEP_SLOW;
}

/**
 * @brief  手动增量控制，10ms 调用一次；按键与右摇杆增量叠加到目标脉宽
 * @param  key_bits  LoRa 按键位图，用到 #3/#4 夹爪、#5/#6 底座
 * @param  joy_rx    右摇杆 X 原始值，中位 128，控制 3 号肘部
 * @param  joy_ry    右摇杆 Y 原始值，中位 128，控制 2 号肩部
 * @note   关键变量：s_pos、摇杆阈值 88/168；步长分三档，底座与摇杆 2~4us，夹爪沿用 7us
 * @note   仅有数值变化时才以 T=0 跟手帧下发，同时置 s_seq_active=0 退出自动序列
 */
void App_Arm_ManualStep_10ms(uint8_t key_bits, uint8_t joy_rx, uint8_t joy_ry)
{
    int32_t next_pos[APP_ARM_SERVO_COUNT];
    uint8_t changed = 0U;

    for (uint8_t i = 0U; i < APP_ARM_SERVO_COUNT; i++)
    {
        next_pos[i] = (int32_t)s_pos[i];
    }

    if ((key_bits & (uint8_t)APP_LORA_ARM_BASE_RIGHT_KEY_MASK) != 0U) { next_pos[ARM_JOINT_BASE]    += (int32_t)APP_ARM_MANUAL_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_BASE_LEFT_KEY_MASK)  != 0U) { next_pos[ARM_JOINT_BASE]    -= (int32_t)APP_ARM_MANUAL_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_CLAW_OPEN_KEY_MASK)  != 0U) { next_pos[ARM_JOINT_GRIPPER] += (int32_t)APP_ARM_CLAW_STEP_P; }
    if ((key_bits & (uint8_t)APP_LORA_ARM_CLAW_CLOSE_KEY_MASK) != 0U) { next_pos[ARM_JOINT_GRIPPER] -= (int32_t)APP_ARM_CLAW_STEP_P; }

    if (joy_rx > APP_ARM_JOY_HIGH_THRESH)     { next_pos[ARM_JOINT_ELBOW] += (int32_t)arm_joy_step(joy_rx); }
    else if (joy_rx < APP_ARM_JOY_LOW_THRESH) { next_pos[ARM_JOINT_ELBOW] -= (int32_t)arm_joy_step(joy_rx); }

    if (joy_ry > APP_ARM_JOY_HIGH_THRESH)     { next_pos[ARM_JOINT_SHOULDER] += (int32_t)arm_joy_step(joy_ry); }
    else if (joy_ry < APP_ARM_JOY_LOW_THRESH) { next_pos[ARM_JOINT_SHOULDER] -= (int32_t)arm_joy_step(joy_ry); }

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

/**
 * @brief  四路整体设置目标姿态，并退出正在执行的序列
 * @param  target   4 路目标脉宽，按 ARM_JOINT_* 顺序，内部逐路夹紧
 * @param  time_ms  运动时间 T，单位 ms
 * @note   关键变量：s_pos、s_seq_active
 */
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

/**
 * @brief  回到中位姿态（四路 1500us）
 * @param  time_ms  运动时间 T，单位 ms
 * @note   关键变量：APP_ARM_HOME_POS_1~4、g_arm_watch.claw_opened 清 0
 */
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

/**
 * @brief  运动到 #7 键预设姿态（1500/1948/500/1668）
 * @param  time_ms  运动时间 T，单位 ms
 * @note   关键变量：APP_ARM_PRESET_POS_1~4、g_arm_watch.claw_opened 清 0
 */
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

/**
 * @brief  只张开夹爪，其余三路保持当前目标不动
 * @param  open_pwm  夹爪张开脉宽，内部夹紧到 500~2500
 * @param  time_ms   运动时间 T，单位 ms
 * @note   关键变量：s_pos[ARM_JOINT_GRIPPER]、g_arm_watch.claw_opened 置 1
 */
void App_Arm_OpenClaw(uint16_t open_pwm, uint16_t time_ms)
{
    s_seq_active = 0U;
    s_pos[ARM_JOINT_GRIPPER] = arm_clamp_pos((int32_t)open_pwm);
    g_arm_watch.claw_opened = 1U;
    arm_queue_tx(time_ms);
}

/**
 * @brief  只闭合夹爪，其余三路保持当前目标不动
 * @param  close_pwm  夹爪闭合脉宽，内部夹紧到 500~2500
 * @param  time_ms    运动时间 T，单位 ms
 * @note   关键变量：s_pos[ARM_JOINT_GRIPPER]、g_arm_watch.claw_opened 清 0
 */
void App_Arm_CloseClaw(uint16_t close_pwm, uint16_t time_ms)
{
    s_seq_active = 0U;
    s_pos[ARM_JOINT_GRIPPER] = arm_clamp_pos((int32_t)close_pwm);
    g_arm_watch.claw_opened = 0U;
    arm_queue_tx(time_ms);
}

/**
 * @brief  启动多步动作序列，立即装载第 0 步并排队
 * @param  steps       步骤数组首地址，必须为静态寿命内存（本模块只存指针不拷贝）
 * @param  step_count  步骤数，需与数组实际长度一致（内部不校验上界）
 * @return 1=已启动；0=参数非法（空指针或 0 步）
 * @note   关键变量：s_seq_steps、s_seq_count、s_seq_idx、s_seq_active、s_seq_step_sent、s_seq_hold_cnt
 */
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

/**
 * @brief  中止序列推进，保留 steps 指针与当前下标（只停，不卸载）
 * @note   关键变量：s_seq_active、s_seq_step_sent、s_seq_hold_cnt
 */
void App_Arm_CancelSequence(void)
{
    s_seq_active = 0U;
    s_seq_step_sent = 0U;
    s_seq_hold_cnt = 0U;
}

/**
 * @brief  查询机械臂是否仍在忙（序列未走完 或 有帧未发出去）
 * @return 1=忙；0=空闲
 * @note   关键变量：s_seq_active、s_tx_pending
 */
uint8_t App_Arm_IsBusy(void)
{
    return (s_seq_active != 0U || s_tx_pending != 0U) ? 1U : 0U;
}

/**
 * @brief  导出四路目标脉宽（非舵机回读值）
 * @param  out_pos  输出缓冲，长度须为 APP_ARM_SERVO_COUNT
 * @note   关键变量：s_pos
 */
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

/**
 * @brief  10ms 周期调度：收舵机回传、推进动作序列、下发排队帧、刷新观测
 * @note   关键变量：s_seq_*、s_tx_pending、hold_ticks（10ms/拍，从帧被接收起算）
 * @note   顺序不可调换：本拍新生成的帧当拍就会发出
 */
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
