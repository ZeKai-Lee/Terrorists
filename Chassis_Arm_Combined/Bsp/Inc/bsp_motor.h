#ifndef CHASSIS_CONTROL_BSP_MOTOR_H
#define CHASSIS_CONTROL_BSP_MOTOR_H

#include <stdint.h>

#define BSP_MAX_PWM                 7200.0f /* TIM8 ARR=7199 */

/* 通过 TIM7 软 PWM 驱动 IN2 实现四轮对称衰减 */
#define BSP_MOTOR_DECAY_MODE_SLOW   0U
#define BSP_MOTOR_DECAY_MODE        BSP_MOTOR_DECAY_MODE_SLOW

typedef enum {
    Motor_LF = 0,   /* 左前轮 M1 */
    Motor_LB,       /* 左后轮 M2 */
    Motor_RB,       /* 右后轮 M3 */
    Motor_RF,       /* 右前轮 M4 */
    Motor_NUM
} Motor_ID_e;

void Bsp_Motor_Init(void);
void Bsp_Motor_Brake(Motor_ID_e id);
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwmValue);
float Bsp_Motor_Read_Speed(Motor_ID_e id);
void Bsp_Motor_TIM7_IRQHandler(void);

#endif
