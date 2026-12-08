#include "app_arm.h"
#include "drv_servo.h"

/* 四个关节现在在哪：底座 肩 肘 夹爪 */
static uint16_t pos[4] = {1500, 1500, 1500, 1500};

/* 每次挪 7 个 P（约 0.95 度） */
#define STEP_P   7

/* 舵机的合法范围 */
#define POS_MIN  500
#define POS_MAX  2500

/* ------------------------------------------------------------------
 * 上电：四个关节回中位，用 1 秒慢慢走过去（防止猛地甩头）
 * ------------------------------------------------------------------ */
void app_arm_init(void)
{
    drv_servo_send_sync(pos, 1000);
}

/* ------------------------------------------------------------------
 * 每 10ms 一次
 *   bit0 底座右   bit1 底座左
 *   bit2 肩抬     bit3 肩放
 *   bit4 肘伸     bit5 肘收
 *   bit6 夹爪开   bit7 夹爪合
 * ------------------------------------------------------------------ */
void app_arm_task(uint8_t key_bits, uint8_t joy_rx, uint8_t joy_ry)
{
    uint8_t i;

    /* ① 按住就一点点挪 */
    if (key_bits & 0x01) { pos[0] += STEP_P; }//1号舵机
    if (key_bits & 0x02) { pos[0] -= STEP_P; }//1号舵机
    if (key_bits & 0x40) { pos[3] += STEP_P; }//4号舵机
    if (key_bits & 0x80) { pos[3] -= STEP_P; }//4号舵机
    if (joy_rx > 168)      { pos[2] += STEP_P; }
    else if (joy_rx < 88)  { pos[2] -= STEP_P; }
    if (joy_ry > 168)      { pos[1] += STEP_P; }
    else if (joy_ry < 88)  { pos[1] -= STEP_P; }

    /* ② 防撞：夹在 500~2500 之间 */
    for (i = 0; i < 4; i++)
    {
        if (pos[i] < POS_MIN) { pos[i] = POS_MIN; }
        if (pos[i] > POS_MAX) { pos[i] = POS_MAX; }
    }

    /* ③ 发给舵机，T=0 表示立刻跟手 */
    drv_servo_send_sync(pos, 0);
}