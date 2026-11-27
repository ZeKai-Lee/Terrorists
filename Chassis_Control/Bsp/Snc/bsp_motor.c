#include "bsp_motor.h"
#include "tim.h"

#define PWM_BRAKE_DEADZONE  10.0f   // 低于此值视为停车，进入短接制动

typedef struct {
    TIM_HandleTypeDef *pwm_htim; // PWM定时器
    uint32_t pwm_channel;        // PWM通道
    TIM_HandleTypeDef *enc_htim; // 编码器定时器
    GPIO_TypeDef *dir_port;      // 方向引脚端口 (接 AT8236 IN2)
    uint16_t dir_pin;            // 方向引脚号
    int8_t pwm_dir;              // PWM转向极性校正: 1 或 -1
    int8_t enc_dir;              // 编码器计数极性校正: 1 或 -1
} Bsp_Motor_Hw_t;

//按 M1=左前、M2=左后、M3=右后、M4=右前 映射；
static const Bsp_Motor_Hw_t s_motor_hw[Motor_NUM] = {
    [Motor_LF] = {&htim8, TIM_CHANNEL_2, &htim5, GPIOB, GPIO_PIN_5,  1,  1},
    [Motor_LB] = {&htim8, TIM_CHANNEL_1, &htim3, GPIOB, GPIO_PIN_0,  1,  1},
    [Motor_RB] = {&htim8, TIM_CHANNEL_3, &htim2, GPIOB, GPIO_PIN_1, -1, 1},
    [Motor_RF] = {&htim8, TIM_CHANNEL_4, &htim4, GPIOB, GPIO_PIN_4, -1, -1}
};

/**
 * @brief 启动四路PWM输出与四路编码器
 */
void Bsp_Motor_Init(void)
{
    for (uint8_t i = 0; i < Motor_NUM; i++) {
        HAL_TIM_PWM_Start(s_motor_hw[i].pwm_htim, s_motor_hw[i].pwm_channel);
        HAL_TIM_Encoder_Start(s_motor_hw[i].enc_htim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(s_motor_hw[i].enc_htim, 0);        // 上电默认进入短接制动状态，防止乱转
        Bsp_Motor_Set_PWM((Motor_ID_e)i, 0.0f);
    }
}

/**
 * @brief 设置指定电机的PWM占空比与转向（适配 AT8236: IN1=PWM, IN2=DIR）
 * @param id 电机编号 (MOTOR_LF ~ MOTOR_RF)
 * @param pwm_value 带符号的PWM值 (-7200 ~ +7200)
 */
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value)
{
    if (id >= Motor_NUM) return;

    // 1. 硬件极性归一化
    pwm_value *= (float)s_motor_hw[id].pwm_dir;

    // 2. 限幅保护
    if (pwm_value > BSP_MAX_PWM)
    {
        pwm_value = BSP_MAX_PWM;
    }
    else if (pwm_value < -BSP_MAX_PWM)
    {
        pwm_value = -BSP_MAX_PWM;
    }

    // 3. AT8236 驱动 + 驻车短接制动
    if (pwm_value > PWM_BRAKE_DEADZONE)
    {
        HAL_GPIO_WritePin(s_motor_hw[id].dir_port, s_motor_hw[id].dir_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, (uint32_t)pwm_value);
    }
    else if (pwm_value < -PWM_BRAKE_DEADZONE)
    {
        // 【慢衰减分支 IN2=1】：本身线性度好，直接互补输出
        uint32_t compare_val = (uint32_t)(BSP_MAX_PWM + pwm_value);
        HAL_GPIO_WritePin(s_motor_hw[id].dir_port, s_motor_hw[id].dir_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, compare_val);
    }
    else
    {
        // 【死区内驻车制动】：IN2=1 且 IN1=100%高电平，防上下坡溜车
        HAL_GPIO_WritePin(s_motor_hw[id].dir_port, s_motor_hw[id].dir_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, (uint32_t)BSP_MAX_PWM);
    }
}

/**
 *  @brief 读取指定电机本周期的编码器脉冲增量（并自动清零）
 */
float Bsp_Motor_Read_Speed(Motor_ID_e id)
{
    if (id >= Motor_NUM) return 0.0f;

    int16_t current_cnt = (int16_t)__HAL_TIM_GET_COUNTER(s_motor_hw[id].enc_htim);
    __HAL_TIM_SET_COUNTER(s_motor_hw[id].enc_htim, 0);

    return (float)(current_cnt * s_motor_hw[id].enc_dir);
}