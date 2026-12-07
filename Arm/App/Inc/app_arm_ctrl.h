#ifndef ARM_APP_ARM_CTRL_H
#define ARM_APP_ARM_CTRL_H

#include <stdint.h>
#include "app_config.h"

/* 机械臂独立运行调用约定（主循环 10ms 节拍）：
 *   初始化阶段：App_ArmCtrl_Init();
 *   10ms 周期：App_ArmCtrl_Step_10ms();
 */

/* 机械臂总控状态观测结构体 */
typedef struct {
    uint8_t  lora_online;       /* 1=LoRa 在线 */
    uint8_t  lora_keys;         /* 当前按键位图 frame[1] */
    uint8_t  lora_keys_seen;    /* 累计捕获到的按键位图 */
    uint8_t  lora_joy_rx;       /* 右摇杆 X，frame[5] */
    uint8_t  lora_joy_ry;       /* 右摇杆 Y，frame[6] */
    uint32_t tick_cnt;          /* 10ms 调度计数 */
} Arm_Ctrl_Watch_t;

extern volatile Arm_Ctrl_Watch_t g_arm_ctrl_watch;

void App_ArmCtrl_Init(void);
void App_ArmCtrl_Step_10ms(void);

#endif /* ARM_APP_ARM_CTRL_H */
