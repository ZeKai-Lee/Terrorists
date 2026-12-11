#ifndef APP_ROBOT_H
#define APP_ROBOT_H

#include <stdint.h>
#include "app_config.h"

/* 整车最小运行态（便于调试器查看/切换场边与路线） */
typedef struct {
    uint8_t mode;       /* 当前模式: 0=手动, 1=自动 */
    uint8_t side;       /* 场边: 0=红方, 1=蓝方 */
    uint8_t route;      /* 当前路线: 1/2/3 */
    uint8_t autoState;  /* 自动循迹状态机编号 */
} Robot_State_t;

extern volatile Robot_State_t g_robot;

void App_Robot_Init(void);
void App_Robot_Step_10ms(void);
void App_Robot_PostLoop_10ms(void);
void App_Robot_SetMode(Robot_Mode_e mode);

#endif
