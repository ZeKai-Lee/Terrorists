#ifndef CHASSIS_CONTROL_DRV_MOTOR_H
#define CHASSIS_CONTROL_DRV_MOTOR_H

#include "bsp_motor.h"
#include "alg_pid.h"

// 单个闭环电机设备对象结构体
typedef struct {
    Motor_ID_e id;                   // 电机编号
    volatile float target_speed;     // 期望速度（单位：采样周期内的编码器脉冲数）
    float current_speed;             // 实际反馈速度
    PID_Typedef pid;                 // 该电机独立的PID控制器
} Motor_Device_t;

void Drv_Motor_Init(void);
void Drv_Motor_Set_Target_Speed(Motor_ID_e id, float speed);
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf);
float Drv_Motor_Get_Current_Speed(Motor_ID_e id);
void Drv_Motor_Stop_All(void);
void Drv_Motor_Loop(void);

#endif //CHASSIS_CONTROL_DRV_MOTOR_H
