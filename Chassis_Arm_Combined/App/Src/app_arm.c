#include "app_arm.h"
#include "drv_servo.h"

/* 四个关节目标脉宽：1底座 2肩 3肘 4夹爪 */
static uint16_t armPos[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};
static uint16_t lockTicks = 0U;
static uint8_t idleCnt = 0U;

static const uint16_t posMin[ARM_NUM] = {ARM_POS_1_MIN, ARM_POS_2_MIN, ARM_POS_3_MIN, ARM_POS_4_MIN};
static const uint16_t posMax[ARM_NUM] = {ARM_POS_1_MAX, ARM_POS_2_MAX, ARM_POS_3_MAX, ARM_POS_4_MAX};

static uint16_t arm_clamp(uint8_t idx, int32_t val)
{
    if (val < posMin[idx]) {
        return posMin[idx];
    }
    if (val > posMax[idx]) {
        return posMax[idx];
    }
    return (uint16_t)val;
}

static void arm_send(uint16_t tMs)
{
    drv_servo_send_sync(armPos, tMs);
    idleCnt = 0U;
    if (tMs > 0U) {
        lockTicks = (uint16_t)((tMs + 9U) / 10U);
    }
}

static void arm_set_pose(const uint16_t target[ARM_NUM], uint8_t count, uint16_t tMs)
{
    for (uint8_t i = 0U; i < count; i++) {
        armPos[i] = arm_clamp(i, target[i]);
    }
    arm_send(tMs);
}

static uint8_t arm_joy_step(uint8_t joy)
{
    uint8_t dev;

    if (joy >= 128U) {
        dev = (uint8_t)(joy - 128U);
    } else {
        dev = (uint8_t)(128U - joy);
    }
    if (dev > ARM_JOY_SLOW_DEV) {
        return ARM_STEP_FAST;
    }
    return ARM_STEP_SLOW;
}

/** @brief 机械臂上电复位到中位，耗时 ARM_INIT_MS 毫秒 */
void app_arm_init(void)
{
    static const uint16_t home[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};

    lockTicks = 0U;
    idleCnt = 0U;
    arm_set_pose(home, ARM_NUM, ARM_INIT_MS);
}

/**
 * @brief 手动机械臂 10ms 控制：解析遥控按键与右摇杆增量，静止时每 100ms 刷新一帧保位
 * @param keyBits 遥控按键位图
 * @param rx,ry   右摇杆原始值 0~255，中位 128
 */
void app_arm_task(uint8_t keyBits, uint8_t rx, uint8_t ry)
{
    int32_t next[ARM_NUM];
    uint8_t changed = 0U;

    /* 定时插补期间屏蔽 T=0 手动帧，防止打断动作导致甩臂 */
    if (lockTicks > 0U) {
        return;
    }

    for (uint8_t i = 0U; i < ARM_NUM; i++) {
        next[i] = armPos[i];
    }

    if (keyBits & LORA_KEY_BASE_RIGHT) {
        next[0] += ARM_STEP_FAST;
    }
    if (keyBits & LORA_KEY_BASE_LEFT) {
        next[0] -= ARM_STEP_FAST;
    }
    if (keyBits & LORA_KEY_CLAW_OPEN) {
        next[3] += STEP_P;
    }
    if (keyBits & LORA_KEY_CLAW_CLOSE) {
        next[3] -= STEP_P;
    }

    if (rx > ARM_JOY_HIGH) {
        next[2] += arm_joy_step(rx);
    } else if (rx < ARM_JOY_LOW) {
        next[2] -= arm_joy_step(rx);
    }

    if (ry > ARM_JOY_HIGH) {
        next[1] += arm_joy_step(ry);
    } else if (ry < ARM_JOY_LOW) {
        next[1] -= arm_joy_step(ry);
    }

    for (uint8_t i = 0U; i < ARM_NUM; i++) {
        uint16_t val = arm_clamp(i, next[i]);
        if (val != armPos[i]) {
            armPos[i] = val;
            changed = 1U;
        }
    }

    if (changed) {
        arm_send(0U);
    } else {
        idleCnt++;
        if (idleCnt >= 10U) {
            arm_send(0U);
        }
    }
}

/** @brief 10ms 定时锁定倒计时，需在主循环每拍调用 */
void app_arm_tick(void)
{
    if (lockTicks > 0U) {
        lockTicks--;
    }
}

/** @brief 一键回到 #7 预设姿态（四轴全部动作） */
void app_arm_preset(uint16_t tMs)
{
    static const uint16_t preset[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, ARM_PRESET_4};

    arm_set_pose(preset, ARM_NUM, tMs);
}

/** @brief 自动阶段三岔口收臂：只动 1~3 号关节，保持 4 号夹爪当前夹紧状态 */
void app_arm_preset_hold_claw(uint16_t tMs)
{
    static const uint16_t preset[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, ARM_PRESET_4};

    arm_set_pose(preset, 3U, tMs);
}

/** @brief 自动阶段终点张爪放块，只更新 4 号舵机脉宽 */
void app_arm_open_claw(uint16_t pwm, uint16_t tMs)
{
    armPos[3] = arm_clamp(3U, pwm);
    arm_send(tMs);
}
