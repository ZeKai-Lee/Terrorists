#ifndef CHASSIS_ARM_COMBINED_APP_ROBOT_H
#define CHASSIS_ARM_COMBINED_APP_ROBOT_H

#include <stdint.h>
#include "app_config.h"
#include "alg_vision.h"

/* 整车状态观测结构体 */
typedef struct {
    uint8_t       mode;                 /* 运行模式，支持在线改写 */
    uint8_t       auto_finished;        /* 1=自动循迹已到达终点停稳 */
    uint8_t       auto_claw_triggered;  /* 1=终点已触发张爪 */
    uint8_t       lora_online;          /* 1=LoRa 在线 */
    uint8_t       lora_keys;            /* 当前按键位图 frame[1] */
    uint8_t       lora_keys_seen;       /* 累计捕获到的按键位图 */
    uint8_t       lora_joy_rx;          /* 右摇杆 X，frame[5] */
    uint8_t       lora_joy_ry;          /* 右摇杆 Y，frame[6] */
    uint8_t       vision_stage;         /* 视觉阶段: 1=车牌, 2=红绿灯 */
    uint32_t      vision_rx_cnt;        /* 视觉有效帧计数 */
    uint32_t      vision_err_cnt;       /* 视觉串口错误计数 */
    VisionFrame_t vision;               /* 过滤后的最新视觉帧 */
    uint32_t      tick_cnt;             /* 10ms 调度计数 */
} Robot_Watch_t;

extern volatile Robot_Watch_t g_robot_watch;

void App_Robot_Init(void);
void App_Robot_Step_10ms(void);
void App_Robot_PostLoop_10ms(void);

void App_Robot_SetMode(Robot_Mode_e mode);
Robot_Mode_e App_Robot_GetMode(void);

#endif /* CHASSIS_ARM_COMBINED_APP_ROBOT_H */
