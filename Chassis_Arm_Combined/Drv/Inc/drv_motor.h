#ifndef CHASSIS_CONTROL_DRV_MOTOR_H
#define CHASSIS_CONTROL_DRV_MOTOR_H

#include "bsp_motor.h"
#include "alg_pid.h"

/* 单个闭环电机设备对象 */
typedef struct {
    Motor_ID_e id;
    volatile float target_speed;    /* 期望速度，单位 脉冲/10ms */
    float current_speed;            /* 实测速度 */
    PID_Typedef pid;
} Motor_Device_t;

/* 13 线四倍频 x 1:20 减速比 = 1040 计数/圈; 10ms 周期下 cnt = rpm * 0.17333 */
#define ENCODER_CNT_PER_REV     1040.0f
#define CTRL_PERIOD_S           0.01f

/* RPM 转每 10ms 编码器脉冲数 */
#define WHEEL_RPM_TO_CNT(rpm)   ((rpm) * ENCODER_CNT_PER_REV * CTRL_PERIOD_S / 60.0f)

/* 输出轴转速上限 220 RPM (约 38.13 脉冲/10ms) */
#define WHEEL_RPM_LIMIT         220.0f
#define WHEEL_SPEED_LIMIT       WHEEL_RPM_TO_CNT(WHEEL_RPM_LIMIT)

/** @brief 初始化四路电机硬件、编码器和速度环 PID */
void Drv_Motor_Init(void);

/** @brief 设置四轮目标转速（单位 脉冲/10ms，自动限幅） */
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf);

/** @brief 获取单轮速度；若该轮处于丢码接管，则用麦轮运动学约束反推 */
float Drv_Motor_Get_Current_Speed(Motor_ID_e id);

/** @brief 10ms 四轮速度闭环主循环（采样、丢码接管、PID 计算与 PWM 输出） */
void Drv_Motor_Loop(void);

#endif
