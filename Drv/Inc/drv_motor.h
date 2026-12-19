#ifndef CHASSIS_ARM_COMBINED_DRV_MOTOR_H
#define CHASSIS_ARM_COMBINED_DRV_MOTOR_H

#include "bsp_motor.h"
#include "alg_pid.h"

/* 单个闭环电机对象 */
typedef struct {
    Motor_ID_e id;
    volatile float target_speed;    /* 期望速度，单位：编码器脉冲 / 10ms */
    float current_speed;            /* 实测速度，单位：编码器脉冲 / 10ms */
    PID_Typedef pid;
} Motor_Device_t;

/* 编码器分辨率：13 线四倍频 x 1:20 减速比 = 1040 脉冲/圈 */
#define ENCODER_CNT_PER_REV     1040.0f
#define CTRL_PERIOD_S           0.01f

/* 将电机输出轴 RPM 换算为每 10ms 周期的编码器脉冲数 */
#define WHEEL_RPM_TO_CNT(rpm)   ((rpm) * ENCODER_CNT_PER_REV * CTRL_PERIOD_S / 60.0f)

/* 整车轮速安全上限：160 RPM */
#define WHEEL_RPM_LIMIT         160.0f
#define WHEEL_SPEED_LIMIT       WHEEL_RPM_TO_CNT(WHEEL_RPM_LIMIT)

/** @brief 初始化四路电机硬件、编码器与速度环 PID */
void Drv_Motor_Init(void);

/** @brief 设置四轮目标转速（单位：脉冲/10ms，自动限幅在安全上限内） */
void Drv_Motor_Set_All_Speed(float left_front, float left_back, float right_back, float right_front);

/** @brief 读取指定电机的最新实测速度（单位：脉冲/10ms） */
float Drv_Motor_Get_Current_Speed(Motor_ID_e motor_id);

/** @brief 10ms 四轮速度闭环主循环：采样编码器、计算 PID 并输出 PWM */
void Drv_Motor_Loop(void);

#endif /* CHASSIS_ARM_COMBINED_DRV_MOTOR_H */
