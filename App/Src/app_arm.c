#include "app_arm.h"
#include "drv_servo.h"

/* 四个关节目标脉宽：1底座 2肩 3肘 4夹爪 */
static uint16_t arm_pos[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};
static uint16_t lock_ticks = 0U;
static uint8_t idle_cnt = 0U;

static const uint16_t pos_min[ARM_NUM] = {ARM_POS_1_MIN, ARM_POS_2_MIN, ARM_POS_3_MIN, ARM_POS_4_MIN};
static const uint16_t pos_max[ARM_NUM] = {ARM_POS_1_MAX, ARM_POS_2_MAX, ARM_POS_3_MAX, ARM_POS_4_MAX};
static const uint16_t arm_preset_pos[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, ARM_PRESET_4};

static uint16_t arm_clamp(uint8_t idx, int32_t val)
{
    if (val < pos_min[idx]) {
        return pos_min[idx];
    }
    if (val > pos_max[idx]) {
        return pos_max[idx];
    }
    return (uint16_t)val;
}

static void arm_send(uint16_t t_ms)
{
    drv_servo_send_sync(arm_pos, t_ms);
    idle_cnt = 0U;
    if (t_ms > 0U) {
        lock_ticks = (uint16_t)((t_ms + 9U) / 10U);
    }
}

static void arm_set_pose(const uint16_t target[ARM_NUM], uint8_t count, uint16_t t_ms)
{
    for (uint8_t i = 0U; i < count; i++) {
        arm_pos[i] = arm_clamp(i, target[i]);
    }
    arm_send(t_ms);
}

static uint8_t arm_joy_step(uint8_t joy)
{
    uint8_t dev;

    if (joy >= ARM_JOY_CENTER) {
        dev = (uint8_t)(joy - ARM_JOY_CENTER);
    } else {
        dev = (uint8_t)(ARM_JOY_CENTER - joy);
    }
    if (dev > ARM_JOY_SLOW_DEV) {
        return ARM_STEP_FAST;
    }
    return ARM_STEP_SLOW;
}

void app_arm_init(void)
{
    static const uint16_t home[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};

    lock_ticks = 0U;
    idle_cnt = 0U;
    arm_set_pose(home, ARM_NUM, ARM_INIT_MS);
}

void app_arm_task(uint8_t key_bits, uint8_t rx, uint8_t ry)
{
    int32_t next[ARM_NUM];
    uint8_t changed = 0U;

    /* 定时插补期间屏蔽手动增量帧，防止打断动作导致甩臂 */
    if (lock_ticks > 0U) {
        return;
    }

    for (uint8_t i = 0U; i < ARM_NUM; i++) {
        next[i] = arm_pos[i];
    }

    if (key_bits & LORA_KEY_BASE_RIGHT) {
        next[0] += ARM_STEP_FAST;
    }
    if (key_bits & LORA_KEY_BASE_LEFT) {
        next[0] -= ARM_STEP_FAST;
    }
    if (key_bits & LORA_KEY_CLAW_OPEN) {
        next[3] += STEP_P;
    }
    if (key_bits & LORA_KEY_CLAW_CLOSE) {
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
        if (val != arm_pos[i]) {
            arm_pos[i] = val;
            changed = 1U;
        }
    }

    if (changed) {
        arm_send(ARM_MANUAL_MOVE_MS);
    } else {
        idle_cnt++;
        if (idle_cnt >= ARM_IDLE_REFRESH_TICKS) {
            arm_send(ARM_MANUAL_MOVE_MS);
        }
    }
}

void app_arm_tick(void)
{
    if (lock_ticks > 0U) {
        lock_ticks--;
    }
}

void app_arm_preset(uint16_t t_ms)
{
    arm_set_pose(arm_preset_pos, ARM_NUM, t_ms);
}

void app_arm_preset_with_claw(uint16_t claw_pwm, uint16_t t_ms)
{
    uint16_t target_pose[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, claw_pwm};

    arm_set_pose(target_pose, ARM_NUM, t_ms);
}

void app_arm_open_claw(uint16_t pwm, uint16_t t_ms)
{
    arm_pos[3] = arm_clamp(3U, pwm);
    arm_send(t_ms);
}
