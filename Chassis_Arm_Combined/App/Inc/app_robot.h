#ifndef APP_ROBOT_H
#define APP_ROBOT_H

#include <stdint.h>
#include "app_config.h"

/* 整车最小运行态（便于调试器查看/切换场边与路线） */
typedef struct {
    uint8_t mode;       /* 当前模式: 0=手动, 1=自动 */
    uint8_t side;       /* 场边: 0=红方, 1=蓝方 */
    uint8_t route;      /* 当前路线: 1/2/3 */
    uint8_t auto_state; /* 自动循迹状态机编号 */
} Robot_State_t;

extern volatile Robot_State_t g_robot;

/** @brief 整车上电初始化：依次启动电机、LoRa、视觉串口与机械臂 */
void App_Robot_Init(void);

/** @brief 10ms 主控制节拍：处理遥控指令、手自动切换、底盘/机械臂任务和定时锁定 */
void App_Robot_Step_10ms(void);

/** @brief 电机闭环后的 10ms 里程更新，把四轮速度合成直行与转向脉冲增量 */
void App_Robot_PostLoop_10ms(void);

/** @brief 切换手/自动模式，立即停车并重置状态机和里程增量 */
void App_Robot_SetMode(Robot_Mode_e mode);

#endif
