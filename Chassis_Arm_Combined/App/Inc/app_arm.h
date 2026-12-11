#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>
#include "app_config.h"

/* 机械臂观测结构体 */
typedef struct {
    uint16_t pos[ARM_NUM];      /* 当前目标脉宽 500~2500 */
    uint16_t lock_ticks;        /* 定时动作剩余锁定拍数（>0 禁止 T=0 手动帧打断） */
    uint8_t  claw_open;         /* 1=自动张爪已触发 */
    uint32_t tx_cnt;            /* 同步帧下发成功计数 */
} Arm_Watch_t;

extern volatile Arm_Watch_t g_arm_watch;

/* 机械臂控制接口 */
void app_arm_init(void);
void app_arm_task(uint8_t key_bits, uint8_t rx, uint8_t ry);
void app_arm_tick(void);

/* 自动与预设动作 */
void app_arm_preset(uint16_t t_ms);
void app_arm_preset_hold_claw(uint16_t t_ms);
void app_arm_open_claw(uint16_t pwm, uint16_t t_ms);

#endif
