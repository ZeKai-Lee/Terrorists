#ifndef CHASSIS_APP_CHASSIS_H
#define CHASSIS_APP_CHASSIS_H

#include <stdint.h>
#include "app_config.h"
#include "alg_vision.h"

/* 底盘独立运行调用约定（主循环 10ms 节拍）：
 *   初始化阶段：App_Chassis_Init();
 *   10ms 周期：App_Chassis_Step_10ms();
 *             Drv_Motor_Loop();
 *             App_Chassis_PostLoop_10ms();
 *   TIM7 中断：Bsp_Motor_TIM7_IRQHandler();
 */

/* 底盘状态观测结构体 */
typedef struct {
    uint8_t       mode;                 /* 运行模式，支持在线改写 */
    uint8_t       auto_finished;        /* 1=自动循迹已到达终点停稳 */
    uint8_t       lora_online;          /* 1=LoRa 在线 */
    uint8_t       lora_keys;            /* 当前按键位图 frame[1] */
    uint8_t       lora_keys_seen;       /* 累计捕获到的按键位图 */
    uint8_t       vision_stage;         /* 视觉阶段: 1=车牌, 2=红绿灯 */
    uint32_t      vision_rx_cnt;        /* 视觉有效帧计数 */
    uint32_t      vision_err_cnt;       /* 视觉串口错误计数 */
    VisionFrame_t vision;               /* 过滤后的最新视觉帧 */
    uint32_t      tick_cnt;             /* 10ms 调度计数 */
} Chassis_Watch_t;

extern volatile Chassis_Watch_t g_chassis_watch;

void App_Chassis_Init(void);
void App_Chassis_Step_10ms(void);
void App_Chassis_PostLoop_10ms(void);

void App_Chassis_SetMode(Chassis_Mode_e mode);
Chassis_Mode_e App_Chassis_GetMode(void);

#endif /* CHASSIS_APP_CHASSIS_H */
