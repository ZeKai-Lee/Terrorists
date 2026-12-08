#ifndef CHASSIS_CONTROL_DRV_MOTOR_H
#define CHASSIS_CONTROL_DRV_MOTOR_H

#include "bsp_motor.h"
#include "alg_pid.h"

// 单个闭环电机设备对象
typedef struct {
    Motor_ID_e id;
    volatile float target_speed;     // 期望速度，单位 脉冲/10ms
    float current_speed;             // 反馈速度
    PID_Typedef pid;
} Motor_Device_t;

/* 13 线四倍频 x 1:20 减速比 = 1040 计数/圈; 10ms 周期下 cnt = rpm * 0.17333 */
#define ENCODER_CNT_PER_REV   1040.0f
#define CTRL_PERIOD_S         0.01f

/* rpm 转每控制周期编码器计数 */
#define WHEEL_RPM_TO_CNT(rpm) ((rpm) * ENCODER_CNT_PER_REV * CTRL_PERIOD_S / 60.0f)

/* 输出轴转速上限 160 RPM，约 27.73 脉冲/10ms */
#define WHEEL_RPM_LIMIT       160.0f
#define WHEEL_SPEED_LIMIT     WHEEL_RPM_TO_CNT(WHEEL_RPM_LIMIT)

/* 软接管状态位掩码: bit0=Motor_LF, bit2=Motor_RB */
extern volatile uint8_t g_m0_fallback_active;
extern volatile float g_m0_est_speed;

void Drv_Motor_Init(void);
void Drv_Motor_Set_Target_Speed(Motor_ID_e id, float speed);
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf);
float Drv_Motor_Get_Current_Speed(Motor_ID_e id);
uint8_t Drv_Motor_Is_M0_Fallback(void);
void Drv_Motor_Stop_All(void);
void Drv_Motor_Loop(void);
void Drv_Motor_Set_PID(Motor_ID_e id, float kp, float ki, float kd);

#endif //CHASSIS_CONTROL_DRV_MOTOR_H
