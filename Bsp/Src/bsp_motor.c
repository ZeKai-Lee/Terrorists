#include "bsp_motor.h"
#include "tim.h"

#define MOTOR_PWM_DEADZONE          10.0f   /* 小于该 PWM 指令时进入滑行停止 */
#define SOFT_PWM_PERIOD_US          500U    /* TIM7 软 PWM 周期 500us (2kHz) */
#define SOFT_PWM_MIN_EDGE_US        6U      /* 最小边沿间隔，避开中断切换盲区 */

/* 单个电机的正反转最小起转 PWM 补偿 */
typedef struct {
    float forward_min_pwm;
    float reverse_min_pwm;
} Motor_Deadzone_t;

/* 单个电机的硬件定时器与方向引脚映射 */
typedef struct {
    TIM_HandleTypeDef *pwm_timer;
    uint32_t pwm_channel;
    TIM_HandleTypeDef *encoder_timer;
    GPIO_TypeDef *direction_port;
    uint16_t direction_pin;
    int8_t pwm_polarity;
    int8_t encoder_polarity;
} Motor_Hardware_t;

/* IN2 引脚的软件 PWM 输出模式 */
typedef enum {
    SOFT_PWM_STATIC_0 = 0U,
    SOFT_PWM_STATIC_1,
    SOFT_PWM_ACTIVE_LOW     /* 周期前半段低电平、后半段高电平（用于慢衰减正转） */
} SoftPwm_Mode_e;

typedef struct {
    SoftPwm_Mode_e mode;
    uint16_t toggle_tick_us;
} SoftPwm_Channel_t;

typedef struct {
    uint16_t tick_us;
    uint32_t bsrr_mask;
} SoftPwm_Event_t;

/* 实车标定：慢衰减模式四轮正反转起转死区补偿 */
static const Motor_Deadzone_t motor_deadzone_table[Motor_NUM] = {
    [Motor_LF] = {1220.0f, 1000.0f},
    [Motor_LB] = {900.0f,  1050.0f},
    [Motor_RB] = {850.0f,   980.0f},
    [Motor_RF] = {900.0f,  1120.0f}
};

/* 实车硬件映射：IN2 统一接 GPIOB，便于 TIM7 用单次 BSRR 同步翻转 */
static const Motor_Hardware_t motor_hardware_table[Motor_NUM] = {
    [Motor_LF] = {&htim8, TIM_CHANNEL_2, &htim5, GPIOB, GPIO_PIN_5, 1, -1},
    [Motor_LB] = {&htim8, TIM_CHANNEL_1, &htim3, GPIOB, GPIO_PIN_0, 1, -1},
    [Motor_RB] = {&htim8, TIM_CHANNEL_3, &htim2, GPIOB, GPIO_PIN_1, 1, -1},
    [Motor_RF] = {&htim8, TIM_CHANNEL_4, &htim4, GPIOB, GPIO_PIN_4, 1,  1}
};

static volatile SoftPwm_Channel_t soft_pwm_shadow[Motor_NUM];
static volatile uint8_t shadow_needs_rebuild = 0U;

static SoftPwm_Event_t edge_event_list[Motor_NUM];
static uint8_t edge_event_count = 0U;
static uint8_t edge_event_index = 0U;
static uint32_t cycle_start_bsrr = 0U;
static uint16_t next_wake_tick_us = SOFT_PWM_PERIOD_US;

/** @brief 把有效 PWM 映射到起转死区以上，消除低速不转 */
static float map_pwm_with_deadzone(float magnitude, float min_start_pwm)
{
    float numerator = (magnitude - MOTOR_PWM_DEADZONE) * (BSP_MAX_PWM - min_start_pwm);
    float denominator = BSP_MAX_PWM - MOTOR_PWM_DEADZONE;
    float mapped_pwm = min_start_pwm + (numerator / denominator);

    if (mapped_pwm > BSP_MAX_PWM) {
        return BSP_MAX_PWM;
    }
    return mapped_pwm;
}

/** @brief 更新一路软 PWM 的配置，等下一周期生效 */
static void set_soft_pwm_channel(Motor_ID_e motor_id, SoftPwm_Mode_e mode, float mapped_pwm)
{
    SoftPwm_Channel_t channel_cfg;

    channel_cfg.mode = mode;
    channel_cfg.toggle_tick_us = 0U;

    if (mode == SOFT_PWM_ACTIVE_LOW) {
        float raw_ticks = (mapped_pwm / BSP_MAX_PWM) * (float)SOFT_PWM_PERIOD_US + 0.5f;
        uint16_t ticks = 0U;

        if (raw_ticks > 0.0f) {
            ticks = (uint16_t)raw_ticks;
        }

        if (ticks < SOFT_PWM_MIN_EDGE_US) {
            channel_cfg.mode = SOFT_PWM_STATIC_1;
        } else if (ticks > (uint16_t)(SOFT_PWM_PERIOD_US - SOFT_PWM_MIN_EDGE_US)) {
            channel_cfg.mode = SOFT_PWM_STATIC_0;
        } else {
            channel_cfg.toggle_tick_us = ticks;
        }
    }

    /* 关中断改配置，防止 TIM7 读到一半 */
    __disable_irq();
    soft_pwm_shadow[motor_id] = channel_cfg;
    shadow_needs_rebuild = 1U;
    __enable_irq();
}

/** @brief 按当前配置排出本周期的引脚翻转时间表 */
static void rebuild_soft_pwm_events(void)
{
    SoftPwm_Event_t raw_events[Motor_NUM];
    uint8_t raw_count = 0U;
    uint32_t init_bsrr = 0U;

    for (uint8_t index = 0U; index < (uint8_t)Motor_NUM; index++) {
        SoftPwm_Channel_t channel = soft_pwm_shadow[index];
        uint32_t pin_mask = (uint32_t)motor_hardware_table[index].direction_pin;

        if (channel.mode == SOFT_PWM_STATIC_0) {
            init_bsrr |= (pin_mask << 16U);
        } else if (channel.mode == SOFT_PWM_STATIC_1) {
            init_bsrr |= pin_mask;
        } else {
            init_bsrr |= (pin_mask << 16U);
            raw_events[raw_count].tick_us = channel.toggle_tick_us;
            raw_events[raw_count].bsrr_mask = pin_mask;
            raw_count++;
        }
    }

    /* 按翻转时刻从早到晚插入排序 */
    for (uint8_t i = 1U; i < raw_count; i++) {
        SoftPwm_Event_t current_event = raw_events[i];
        int8_t scan = (int8_t)i - 1;

        while (scan >= 0) {
            if (raw_events[scan].tick_us <= current_event.tick_us) {
                break;
            }
            raw_events[scan + 1] = raw_events[scan];
            scan--;
        }
        raw_events[scan + 1] = current_event;
    }

    /* 间隔小于 6us 的相邻边沿合并为一次 BSRR 写操作 */
    edge_event_count = 0U;
    for (uint8_t i = 0U; i < raw_count; i++) {
        if (edge_event_count > 0U) {
            uint16_t prev_tick = edge_event_list[edge_event_count - 1U].tick_us;
            uint16_t delta_us = (uint16_t)(raw_events[i].tick_us - prev_tick);
            if (delta_us < SOFT_PWM_MIN_EDGE_US) {
                edge_event_list[edge_event_count - 1U].bsrr_mask |= raw_events[i].bsrr_mask;
                continue;
            }
        }
        edge_event_list[edge_event_count] = raw_events[i];
        edge_event_count++;
    }

    cycle_start_bsrr = init_bsrr;
    shadow_needs_rebuild = 0U;
}

/** @brief 开始新的软 PWM 周期并输出起始电平 */
static void start_soft_pwm_cycle(void)
{
    edge_event_index = 0U;
    if (shadow_needs_rebuild != 0U) {
        rebuild_soft_pwm_events();
    }
    GPIOB->BSRR = cycle_start_bsrr;
}

/** @brief 初始化电机 PWM、编码器和 TIM7 软 PWM */
void Bsp_Motor_Init(void)
{
    for (uint8_t index = 0U; index < (uint8_t)Motor_NUM; index++) {
        TIM_TypeDef *encoder_regs = motor_hardware_table[index].encoder_timer->Instance;

        HAL_TIM_PWM_Start(motor_hardware_table[index].pwm_timer, motor_hardware_table[index].pwm_channel);

        /* 打开编码器最大输入滤波，抑制电机换向毛刺 */
        MODIFY_REG(encoder_regs->CR1, TIM_CR1_CKD, TIM_CLOCKDIVISION_DIV4);
        MODIFY_REG(encoder_regs->CCMR1,
                   TIM_CCMR1_IC1F | TIM_CCMR1_IC2F,
                   (15U << TIM_CCMR1_IC1F_Pos) | (15U << TIM_CCMR1_IC2F_Pos));

        HAL_TIM_Encoder_Start(motor_hardware_table[index].encoder_timer, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(motor_hardware_table[index].encoder_timer, 0);
        Bsp_Motor_Brake((Motor_ID_e)index);
    }

    rebuild_soft_pwm_events();
    edge_event_index = 0U;
    next_wake_tick_us = SOFT_PWM_PERIOD_US;

    /* TIM7 时钟 72MHz / 72 = 1MHz（1us/计数） */
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = TIM_CR1_URS;
    TIM7->PSC = 71U;
    TIM7->ARR = SOFT_PWM_PERIOD_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UIE;

    HAL_NVIC_SetPriority(TIM7_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->CR1 |= TIM_CR1_CEN;
}

/** @brief 电机短接刹车（IN1 和 IN2 都拉高） */
void Bsp_Motor_Brake(Motor_ID_e motor_id)
{
    set_soft_pwm_channel(motor_id, SOFT_PWM_STATIC_1, 0.0f);
    HAL_GPIO_WritePin(motor_hardware_table[motor_id].direction_port,
                      motor_hardware_table[motor_id].direction_pin,
                      GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(motor_hardware_table[motor_id].pwm_timer,
                          motor_hardware_table[motor_id].pwm_channel,
                          (uint32_t)BSP_MAX_PWM);
}

/** @brief 设置单路电机 PWM，正反转都走慢衰减 */
void Bsp_Motor_Set_PWM(Motor_ID_e motor_id, float pwm_value)
{
    float min_start_pwm;
    float signed_pwm;

    if (pwm_value >= 0.0f) {
        min_start_pwm = motor_deadzone_table[motor_id].forward_min_pwm;
    } else {
        min_start_pwm = motor_deadzone_table[motor_id].reverse_min_pwm;
    }

    signed_pwm = pwm_value * (float)motor_hardware_table[motor_id].pwm_polarity;
    if (signed_pwm > BSP_MAX_PWM) {
        signed_pwm = BSP_MAX_PWM;
    } else if (signed_pwm < -BSP_MAX_PWM) {
        signed_pwm = -BSP_MAX_PWM;
    }

    /* 慢衰减对称驱动：正转 IN1 常高 + IN2 软 PWM，反转 IN2 常高 + IN1 硬件 PWM */
    if (signed_pwm > MOTOR_PWM_DEADZONE) {
        float mapped_pwm = map_pwm_with_deadzone(signed_pwm, min_start_pwm);
        __HAL_TIM_SET_COMPARE(motor_hardware_table[motor_id].pwm_timer,
                              motor_hardware_table[motor_id].pwm_channel,
                              (uint32_t)BSP_MAX_PWM);
        set_soft_pwm_channel(motor_id, SOFT_PWM_ACTIVE_LOW, mapped_pwm);
    } else if (signed_pwm < -MOTOR_PWM_DEADZONE) {
        float mapped_pwm = map_pwm_with_deadzone(-signed_pwm, min_start_pwm);
        set_soft_pwm_channel(motor_id, SOFT_PWM_STATIC_1, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hardware_table[motor_id].pwm_timer,
                              motor_hardware_table[motor_id].pwm_channel,
                              (uint32_t)(BSP_MAX_PWM - mapped_pwm));
    } else {
        set_soft_pwm_channel(motor_id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hardware_table[motor_id].pwm_timer,
                              motor_hardware_table[motor_id].pwm_channel,
                              0U);
    }
}

/** @brief TIM7 软 PWM 中断，按时间表翻转 IN2 引脚 */
void Bsp_Motor_TIM7_IRQHandler(void)
{
    uint16_t current_tick_us;
    uint16_t target_tick_us;
    uint16_t wait_us;
    uint16_t edge_window_us;

    if ((TIM7->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM7->SR = 0U;

    /* 加上当前 CNT 补上进中断的延迟，满周期就开新一轮 */
    current_tick_us = (uint16_t)(next_wake_tick_us + (uint16_t)TIM7->CNT);
    if (current_tick_us >= SOFT_PWM_PERIOD_US) {
        current_tick_us = 0U;
        start_soft_pwm_cycle();
    }

    /* 把 6us 内要翻转的引脚一起处理，避免连续进中断 */
    edge_window_us = (uint16_t)(current_tick_us + (SOFT_PWM_MIN_EDGE_US - 1U));
    while (edge_event_index < edge_event_count) {
        if (edge_event_list[edge_event_index].tick_us > edge_window_us) {
            break;
        }
        GPIOB->BSRR = edge_event_list[edge_event_index].bsrr_mask;
        edge_event_index++;
    }

    if (edge_event_index < edge_event_count) {
        target_tick_us = edge_event_list[edge_event_index].tick_us;
    } else {
        target_tick_us = SOFT_PWM_PERIOD_US;
    }

    if (target_tick_us <= edge_window_us) {
        current_tick_us = 0U;
        start_soft_pwm_cycle();
        while (edge_event_index < edge_event_count) {
            if (edge_event_list[edge_event_index].tick_us > (uint16_t)(SOFT_PWM_MIN_EDGE_US - 1U)) {
                break;
            }
            GPIOB->BSRR = edge_event_list[edge_event_index].bsrr_mask;
            edge_event_index++;
        }
        if (edge_event_index < edge_event_count) {
            target_tick_us = edge_event_list[edge_event_index].tick_us;
        } else {
            target_tick_us = SOFT_PWM_PERIOD_US;
        }
    }

    /* 算好到下次翻转的等待时间，直接重装 ARR */
    wait_us = (uint16_t)(target_tick_us - current_tick_us);
    next_wake_tick_us = target_tick_us;
    TIM7->ARR = (uint16_t)(wait_us - 1U);
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
}

/** @brief 读取并清零编码器脉冲数，向前为正 */
float Bsp_Motor_Read_Speed(Motor_ID_e motor_id)
{
    /* 转成 int16_t，反转向下溢出正好是负数 */
    int16_t pulse_delta = (int16_t)__HAL_TIM_GET_COUNTER(motor_hardware_table[motor_id].encoder_timer);
    __HAL_TIM_SET_COUNTER(motor_hardware_table[motor_id].encoder_timer, 0);
    return (float)(pulse_delta * motor_hardware_table[motor_id].encoder_polarity);
}
