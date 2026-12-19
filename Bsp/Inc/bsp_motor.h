#ifndef CHASSIS_ARM_COMBINED_BSP_MOTOR_H
#define CHASSIS_ARM_COMBINED_BSP_MOTOR_H

#include <stdint.h>

/* TIM8 自动重装值为 7199，对应满占空比 PWM 数值 */
#define BSP_MAX_PWM                 7200.0f

typedef enum {
    Motor_LF = 0,   /* 左前轮 M1 */
    Motor_LB,       /* 左后轮 M2 */
    Motor_RB,       /* 右后轮 M3 */
    Motor_RF,       /* 右前轮 M4 */
    Motor_NUM
} Motor_ID_e;

/** @brief 初始化四路硬件 PWM、编码器滤波与 TIM7 软 PWM 定时中断 */
void Bsp_Motor_Init(void);

/** @brief 电磁短接刹车（IN1 与 IN2 同时输出高电平） */
void Bsp_Motor_Brake(Motor_ID_e motor_id);

/** @brief 按慢衰减模式与起转死区补偿表向指定电机输出 PWM */
void Bsp_Motor_Set_PWM(Motor_ID_e motor_id, float pwm_value);

/** @brief 读取并清零指定轮编码器脉冲增量（已统一为向前为正） */
float Bsp_Motor_Read_Speed(Motor_ID_e motor_id);

/** @brief TIM7 软 PWM 中断服务函数，需在 TIM7_IRQHandler 中调用 */
void Bsp_Motor_TIM7_IRQHandler(void);

#endif /* CHASSIS_ARM_COMBINED_BSP_MOTOR_H */
