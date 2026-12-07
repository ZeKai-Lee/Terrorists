#ifndef CHASSIS_CONTROL_BSP_MOTOR_H
#define CHASSIS_CONTROL_BSP_MOTOR_H

#include <stdint.h>

#define BSP_MAX_PWM 7200.0f // TIM8 ARR=7199

/* 依托 TIM7 软 PWM 驱动 IN2 实现四轮对称衰减 */
#define BSP_MOTOR_DECAY_MODE_SLOW   0U  /* 全慢衰减: 正转 IN1=1/IN2 软 PWM，反转 IN2=1/IN1 硬件 PWM */
#define BSP_MOTOR_DECAY_MODE_FAST   1U  /* 全快衰减: 正转 IN2=0/IN1 硬件 PWM，反转 IN1=0/IN2 软 PWM */
#define BSP_MOTOR_DECAY_MODE        BSP_MOTOR_DECAY_MODE_SLOW

typedef enum {
    Motor_LF = 0,   // 左前轮 M1
    Motor_LB,       // 左后轮 M2
    Motor_RB,       // 右后轮 M3
    Motor_RF,       // 右前轮 M4
    Motor_NUM
}Motor_ID_e;

/* 单轮正反转死区起转补偿 */
typedef struct {
    float fwd_min_pwm;  /* target > 0 最小起转补偿 */
    float rev_min_pwm;  /* target < 0 最小起转补偿 */
} Bsp_Motor_Deadzone_t;

/* 四轮全慢衰减 / 全快衰减补偿表，下标依次为 LF, LB, RB, RF */
extern volatile Bsp_Motor_Deadzone_t g_fast_decay_min_pwm[Motor_NUM];
extern volatile Bsp_Motor_Deadzone_t g_slow_decay_min_pwm[Motor_NUM];

void Bsp_Motor_Init(void);
void Bsp_Motor_Brake(Motor_ID_e id);
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value);
float Bsp_Motor_Read_Speed(Motor_ID_e id);
void Bsp_Motor_TIM7_IRQHandler(void);

#endif //CHASSIS_CONTROL_BSP_MOTOR_H
