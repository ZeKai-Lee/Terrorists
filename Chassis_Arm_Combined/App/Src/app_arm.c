#include "app_arm.h"
#include "drv_servo.h"
#include <string.h>

volatile Arm_Watch_t g_arm_watch;

/* 四个关节目标脉宽: 1底座 2肩 3肘 4夹爪 */
static uint16_t pos[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};
static uint16_t lock_ticks = 0U;
static uint8_t  idle_cnt = 0U;

static const uint16_t pos_min[ARM_NUM] = {ARM_POS_1_MIN, ARM_POS_2_MIN, ARM_POS_3_MIN, ARM_POS_4_MIN};
static const uint16_t pos_max[ARM_NUM] = {ARM_POS_1_MAX, ARM_POS_2_MAX, ARM_POS_3_MAX, ARM_POS_4_MAX};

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
    if (drv_servo_send_sync(pos, t_ms)) {
        g_arm_watch.tx_cnt++;
    }
    idle_cnt = 0U;
    if (t_ms > 0U) {
        lock_ticks = (uint16_t)((t_ms + 9U) / 10U);
    }
}

static void arm_set_pose(const uint16_t target[ARM_NUM], uint8_t count, uint16_t t_ms)
{
    for (uint8_t i = 0U; i < count; i++) {
        pos[i] = arm_clamp(i, target[i]);
    }
    arm_send(t_ms);
}

static uint8_t arm_joy_step(uint8_t joy)
{
    uint8_t dev = (joy >= 128U) ? (uint8_t)(joy - 128U) : (uint8_t)(128U - joy);
    return (dev > ARM_JOY_SLOW_DEV) ? ARM_STEP_FAST : ARM_STEP_SLOW;
}

static void arm_sync_watch(void)
{
    for (uint8_t i = 0U; i < ARM_NUM; i++) {
        g_arm_watch.pos[i] = pos[i];
    }
    g_arm_watch.lock_ticks = lock_ticks;
}

void app_arm_init(void)
{
    static const uint16_t home[ARM_NUM] = {ARM_HOME_1, ARM_HOME_2, ARM_HOME_3, ARM_HOME_4};

    lock_ticks = 0U;
    idle_cnt = 0U;
    memset((void *)&g_arm_watch, 0, sizeof(g_arm_watch));
    arm_set_pose(home, ARM_NUM, ARM_INIT_MS);
    arm_sync_watch();
}

void app_arm_task(uint8_t key_bits, uint8_t rx, uint8_t ry)
{
    int32_t next[ARM_NUM];
    uint8_t changed = 0U;

    /* 定时插补运动期间不发 T=0，避免打断甩臂 */
    if (lock_ticks > 0U) {
        return;
    }

    for (uint8_t i = 0U; i < ARM_NUM; i++) {
        next[i] = pos[i];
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
        if (val != pos[i]) {
            pos[i] = val;
            changed = 1U;
        }
    }

    /* 变动立刻跟手，静止每 100ms 刷新一次锁定帧抗干扰 */
    if (changed || ++idle_cnt >= 10U) {
        arm_send(0U);
    }
}

void app_arm_tick(void)
{
    if (lock_ticks > 0U) {
        lock_ticks--;
    }
    arm_sync_watch();
}

void app_arm_preset(uint16_t t_ms)
{
    static const uint16_t preset[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, ARM_PRESET_4};

    g_arm_watch.claw_open = 0U;
    arm_set_pose(preset, ARM_NUM, t_ms);
}

void app_arm_preset_hold_claw(uint16_t t_ms)
{
    static const uint16_t preset[ARM_NUM] = {ARM_PRESET_1, ARM_PRESET_2, ARM_PRESET_3, ARM_PRESET_4};

    arm_set_pose(preset, 3U, t_ms);
}

void app_arm_open_claw(uint16_t pwm, uint16_t t_ms)
{
    pos[3] = arm_clamp(3U, pwm);
    g_arm_watch.claw_open = 1U;
    arm_send(t_ms);
}
