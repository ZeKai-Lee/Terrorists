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

/** @brief 启动四路硬件 PWM、编码器（带最大输入滤波）和 TIM7 软 PWM 中断 */
void Bsp_Motor_Init(void);

/** @brief 电磁短接刹车（IN1/IN2 同时拉高） */
void Bsp_Motor_Brake(Motor_ID_e id);

/** @brief 按衰减模式与死区补偿表向指定电机输出 PWM */
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value);

/** @brief 读取并清零指定轮编码器脉冲增量（已按安装方向归一化，向前为正） */
float Bsp_Motor_Read_Speed(Motor_ID_e id);

/** @brief TIM7 事件驱动软 PWM 中断处理函数 */
void Bsp_Motor_TIM7_IRQHandler(void);

#endif
