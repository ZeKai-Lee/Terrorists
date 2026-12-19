#ifndef APP_ROBOT_H
#define APP_ROBOT_H

#include <stdint.h>
#include "app_config.h"

/* 整车运行状态 */
typedef struct {
    uint8_t run_mode;           /* 当前模式：0=手动，1=自动 */
    uint8_t field_color;        /* 当前场边：0=红方，1=蓝方 */
    uint8_t selected_route;     /* 当前支路：1=折线，2=方波，3=S弯 */
    uint8_t track_stage;        /* 当前自动循迹所处阶段编号 */
} Robot_Status_t;

extern volatile Robot_Status_t g_robot_status;

/** @brief 整车上电初始化：依次启动电机、LoRa 遥控、视觉串口与机械臂 */
void App_Robot_Init(void);

/** @brief 10ms 主控制节拍：处理遥控指令、手自动切换、循迹与机械臂控制 */
void App_Robot_Step_10ms(void);

/** @brief 电机闭环后 10ms 里程更新：将四轮实测速度合成为直行与转向脉冲增量 */
void App_Robot_PostLoop_10ms(void);

/** @brief 切换手/自动模式，立即刹车并重置自动循迹状态 */
void App_Robot_SetMode(Robot_Mode_e mode);

#endif /* APP_ROBOT_H */
