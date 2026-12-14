#include "bsp_motor.h"
#include "tim.h"

#define PWM_DRIVE_DEADZONE  10.0f
#define SPWM_PERIOD_US      500U    /* TIM7 软 PWM 周期 500us (2kHz) */
#define SPWM_MIN_EDGE_US    6U      /* 最小边沿间隔，避开中断切换盲区 */

typedef struct {
    float fwd_min;
    float rev_min;
} Motor_Deadzone_t;

typedef struct {
    TIM_HandleTypeDef *pwm_htim;
    uint32_t pwm_ch;
    TIM_HandleTypeDef *enc_htim;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    int8_t pwm_dir;
    int8_t enc_dir;
} Motor_Hw_t;

typedef enum {
    SOFT_PWM_STATIC_0 = 0U,
    SOFT_PWM_STATIC_1,
    SOFT_PWM_ACTIVE_LOW,    /* 先低后高，用于慢衰减正转 */
    SOFT_PWM_ACTIVE_HIGH    /* 先高后低，用于快衰减反转 */
} Spwm_Mode_e;

typedef struct {
    Spwm_Mode_e mode;
    uint16_t on_ticks;
} Spwm_Ch_t;

typedef struct {
    uint16_t tick;
    uint32_t bsrr;
} Spwm_Evt_t;

#if (BSP_MOTOR_DECAY_MODE == BSP_MOTOR_DECAY_MODE_SLOW)
/* 慢衰减四轮正反转起转死区补偿: LF, LB, RB, RF */
static const Motor_Deadzone_t min_pwm_tbl[Motor_NUM] = {
    [Motor_LF] = {1220.0f, 1000.0f},
    [Motor_LB] = {900.0f,  1050.0f},
    [Motor_RB] = {850.0f,   980.0f},
    [Motor_RF] = {900.0f,  1120.0f}
};
#else
static const Motor_Deadzone_t min_pwm_tbl[Motor_NUM] = {
    [Motor_LF] = {2800.0f, 2800.0f},
    [Motor_LB] = {2800.0f, 2800.0f},
    [Motor_RB] = {2800.0f, 2800.0f},
    [Motor_RF] = {2800.0f, 2800.0f}
};
#endif

/* IN2 统一接 GPIOB，便于 TIM7 用单次 BSRR 同步翻转 */
static const Motor_Hw_t motor_hw[Motor_NUM] = {
    [Motor_LF] = {&htim8, TIM_CHANNEL_2, &htim5, GPIOB, GPIO_PIN_5,  1, -1},
    [Motor_LB] = {&htim8, TIM_CHANNEL_1, &htim3, GPIOB, GPIO_PIN_0,  1, -1},
    [Motor_RB] = {&htim8, TIM_CHANNEL_3, &htim2, GPIOB, GPIO_PIN_1,  1, -1},
    [Motor_RF] = {&htim8, TIM_CHANNEL_4, &htim4, GPIOB, GPIO_PIN_4,  1,  1}
};

static volatile Spwm_Ch_t pwm_shadow[Motor_NUM];
static volatile uint8_t shadow_dirty = 0U;

static Spwm_Evt_t evt_list[Motor_NUM];
static uint8_t evt_cnt = 0U;
static uint8_t evt_idx = 0U;
static uint32_t start_bsrr = 0U;
static uint16_t wake_tick = SPWM_PERIOD_US;

static float map_pwm(float mag, float min_pwm)
{
    float mapped;

    if (min_pwm < 0.0f) {
        min_pwm = 0.0f;
    } else if (min_pwm > BSP_MAX_PWM) {
        min_pwm = BSP_MAX_PWM;
    }
    mapped = min_pwm + (mag - PWM_DRIVE_DEADZONE) * (BSP_MAX_PWM - min_pwm) / (BSP_MAX_PWM - PWM_DRIVE_DEADZONE);
    if (mapped > BSP_MAX_PWM) {
        return BSP_MAX_PWM;
    }
    return mapped;
}

static void spwm_set(Motor_ID_e id, Spwm_Mode_e mode, float mapped_pwm)
{
    Spwm_Ch_t cfg;

    cfg.mode = mode;
    cfg.on_ticks = 0U;
    if (mode == SOFT_PWM_ACTIVE_LOW || mode == SOFT_PWM_ACTIVE_HIGH) {
        float raw_ticks = (mapped_pwm / BSP_MAX_PWM) * (float)SPWM_PERIOD_US + 0.5f;
        uint16_t ticks = 0U;

        if (raw_ticks > 0.0f) {
            ticks = (uint16_t)raw_ticks;
        }
        if (ticks < SPWM_MIN_EDGE_US) {
            if (mode == SOFT_PWM_ACTIVE_LOW) {
                cfg.mode = SOFT_PWM_STATIC_1;
            } else {
                cfg.mode = SOFT_PWM_STATIC_0;
            }
        } else if (ticks > (uint16_t)(SPWM_PERIOD_US - SPWM_MIN_EDGE_US)) {
            if (mode == SOFT_PWM_ACTIVE_LOW) {
                cfg.mode = SOFT_PWM_STATIC_0;
            } else {
                cfg.mode = SOFT_PWM_STATIC_1;
            }
        } else {
            cfg.on_ticks = ticks;
        }
    }

    __disable_irq();
    pwm_shadow[id] = cfg;
    shadow_dirty = 1U;
    __enable_irq();
}

/* 按影子配置重建本周期起点电平与时间排序的 BSRR 事件表 */
static void spwm_rebuild(void)
{
    Spwm_Evt_t raw[Motor_NUM];
    uint8_t raw_cnt = 0U;
    uint32_t bsrr = 0U;

    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++) {
        Spwm_Ch_t ch = pwm_shadow[i];
        uint32_t pin = (uint32_t)motor_hw[i].dir_pin;

        if (ch.mode == SOFT_PWM_STATIC_0) {
            bsrr |= (pin << 16U);
        } else if (ch.mode == SOFT_PWM_STATIC_1) {
            bsrr |= pin;
        } else if (ch.mode == SOFT_PWM_ACTIVE_LOW) {
            bsrr |= (pin << 16U);
            raw[raw_cnt].tick = ch.on_ticks;
            raw[raw_cnt].bsrr = pin;
            raw_cnt++;
        } else {
            bsrr |= pin;
            raw[raw_cnt].tick = ch.on_ticks;
            raw[raw_cnt].bsrr = (pin << 16U);
            raw_cnt++;
        }
    }

    for (uint8_t i = 1U; i < raw_cnt; i++) {
        Spwm_Evt_t key = raw[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && raw[j].tick > key.tick) {
            raw[j + 1] = raw[j];
            j--;
        }
        raw[j + 1] = key;
    }

    /* 相邻边沿小于 6us 合并为一次 BSRR 写 */
    evt_cnt = 0U;
    for (uint8_t i = 0U; i < raw_cnt; i++) {
        if (evt_cnt > 0U && (uint16_t)(raw[i].tick - evt_list[evt_cnt - 1U].tick) < SPWM_MIN_EDGE_US) {
            evt_list[evt_cnt - 1U].bsrr |= raw[i].bsrr;
        } else {
            evt_list[evt_cnt++] = raw[i];
        }
    }

    start_bsrr = bsrr;
    shadow_dirty = 0U;
}

static void spwm_start_cycle(void)
{
    evt_idx = 0U;
    if (shadow_dirty != 0U) {
        spwm_rebuild();
    }
    GPIOB->BSRR = start_bsrr;
}

void Bsp_Motor_Init(void)
{
    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++) {
        TIM_TypeDef *enc_inst = motor_hw[i].enc_htim->Instance;

        HAL_TIM_PWM_Start(motor_hw[i].pwm_htim, motor_hw[i].pwm_ch);
        MODIFY_REG(enc_inst->CR1, TIM_CR1_CKD, TIM_CLOCKDIVISION_DIV4);
        MODIFY_REG(enc_inst->CCMR1,
                   TIM_CCMR1_IC1F | TIM_CCMR1_IC2F,
                   (15U << TIM_CCMR1_IC1F_Pos) | (15U << TIM_CCMR1_IC2F_Pos));
        HAL_TIM_Encoder_Start(motor_hw[i].enc_htim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(motor_hw[i].enc_htim, 0);
        Bsp_Motor_Brake((Motor_ID_e)i);
    }

    spwm_rebuild();
    evt_idx = 0U;
    wake_tick = SPWM_PERIOD_US;

    /* TIM7 计数时钟 72MHz/72 = 1MHz */
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = TIM_CR1_URS;
    TIM7->PSC = 71U;
    TIM7->ARR = SPWM_PERIOD_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UIE;

    HAL_NVIC_SetPriority(TIM7_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->CR1 |= TIM_CR1_CEN;
}

void Bsp_Motor_Brake(Motor_ID_e id)
{
    if (id >= Motor_NUM) {
        return;
    }
    spwm_set(id, SOFT_PWM_STATIC_1, 0.0f);
    HAL_GPIO_WritePin(motor_hw[id].dir_port, motor_hw[id].dir_pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, (uint32_t)BSP_MAX_PWM);
}

void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value)
{
    float min_pwm;

    if (id >= Motor_NUM) {
        return;
    }
    if (pwm_value >= 0.0f) {
        min_pwm = min_pwm_tbl[id].fwd_min;
    } else {
        min_pwm = min_pwm_tbl[id].rev_min;
    }
    pwm_value *= (float)motor_hw[id].pwm_dir;
    if (pwm_value > BSP_MAX_PWM) {
        pwm_value = BSP_MAX_PWM;
    } else if (pwm_value < -BSP_MAX_PWM) {
        pwm_value = -BSP_MAX_PWM;
    }

#if (BSP_MOTOR_DECAY_MODE == BSP_MOTOR_DECAY_MODE_SLOW)
    if (pwm_value > PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(pwm_value, min_pwm);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, (uint32_t)BSP_MAX_PWM);
        spwm_set(id, SOFT_PWM_ACTIVE_LOW, mapped);
    } else if (pwm_value < -PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(-pwm_value, min_pwm);
        spwm_set(id, SOFT_PWM_STATIC_1, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, (uint32_t)(BSP_MAX_PWM - mapped));
    } else {
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, 0U);
    }
#else
    if (pwm_value > PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(pwm_value, min_pwm);
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, (uint32_t)mapped);
    } else if (pwm_value < -PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(-pwm_value, min_pwm);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, 0U);
        spwm_set(id, SOFT_PWM_ACTIVE_HIGH, mapped);
    } else {
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motor_hw[id].pwm_htim, motor_hw[id].pwm_ch, 0U);
    }
#endif
}

void Bsp_Motor_TIM7_IRQHandler(void)
{
    uint16_t now_tick;
    uint16_t next_tick;
    uint16_t wait_us;

    if ((TIM7->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM7->SR = 0U;

    now_tick = (uint16_t)(wake_tick + (uint16_t)TIM7->CNT);
    if (now_tick >= SPWM_PERIOD_US) {
        now_tick = 0U;
        spwm_start_cycle();
    }

    while (evt_idx < evt_cnt && evt_list[evt_idx].tick <= (uint16_t)(now_tick + (SPWM_MIN_EDGE_US - 1U))) {
        GPIOB->BSRR = evt_list[evt_idx].bsrr;
        evt_idx++;
    }

    if (evt_idx < evt_cnt) {
        next_tick = evt_list[evt_idx].tick;
    } else {
        next_tick = SPWM_PERIOD_US;
    }
    if (next_tick <= (uint16_t)(now_tick + (SPWM_MIN_EDGE_US - 1U))) {
        now_tick = 0U;
        spwm_start_cycle();
        while (evt_idx < evt_cnt && evt_list[evt_idx].tick <= (uint16_t)(SPWM_MIN_EDGE_US - 1U)) {
            GPIOB->BSRR = evt_list[evt_idx].bsrr;
            evt_idx++;
        }
        if (evt_idx < evt_cnt) {
            next_tick = evt_list[evt_idx].tick;
        } else {
            next_tick = SPWM_PERIOD_US;
        }
    }

    wait_us = (uint16_t)(next_tick - now_tick);
    wake_tick = next_tick;
    TIM7->ARR = (uint16_t)(wait_us - 1U);
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
}

float Bsp_Motor_Read_Speed(Motor_ID_e id)
{
    int16_t cnt;

    if (id >= Motor_NUM) {
        return 0.0f;
    }
    cnt = (int16_t)__HAL_TIM_GET_COUNTER(motor_hw[id].enc_htim);
    __HAL_TIM_SET_COUNTER(motor_hw[id].enc_htim, 0);
    return (float)(cnt * motor_hw[id].enc_dir);
}
