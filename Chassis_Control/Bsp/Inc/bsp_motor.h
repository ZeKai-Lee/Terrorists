#ifndef CHASSIS_CONTROL_BSP_MOTOR_H
#define CHASSIS_CONTROL_BSP_MOTOR_H

#include <stdint.h>

#define BSP_MAX_PWM 7200.0f //限制最大的PWM值（对应TIM8中的ARR=7200-1）

//四个麦轮的统一编号（方便接入麦轮进行解算）
typedef enum {
    Motor_LF = 0,   //左前轮（M1）
    Motor_LB,       //左后轮（M2）
    Motor_RB,       //右后轮（M3）
    Motor_RF,       //右前轮（M4）
    Motor_NUM       //电机总数4个
}Motor_ID_e;

void Bsp_Motor_Init(void);
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value);
float Bsp_Motor_Read_Speed(Motor_ID_e id);

#endif //CHASSIS_CONTROL_BSP_MOTOR_H
