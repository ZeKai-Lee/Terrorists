#include "bsp_motor.h"
#include "tim.h"

#define PWM_DRIVE_DEADZONE  10.0f
#define SPWM_PERIOD_US      500U    /* TIM7 软 PWM 周期 500us (2kHz) */
#define SPWM_MIN_EDGE_US    6U      /* 最小边沿间隔，避开中断切换盲区 */

typedef struct {
    float fwdMin;
    float revMin;
} MotorDeadzone_t;

typedef struct {
    TIM_HandleTypeDef *pwmHtim;
    uint32_t pwmCh;
    TIM_HandleTypeDef *encHtim;
    GPIO_TypeDef *dirPort;
    uint16_t dirPin;
    int8_t pwmDir;
    int8_t encDir;
} MotorHw_t;

typedef enum {
    SOFT_PWM_STATIC_0 = 0U,
    SOFT_PWM_STATIC_1,
    SOFT_PWM_ACTIVE_LOW,    /* 先低后高，用于慢衰减正转 */
    SOFT_PWM_ACTIVE_HIGH    /* 先高后低，用于快衰减反转 */
} SpwmMode_e;

typedef struct {
    SpwmMode_e mode;
    uint16_t onTicks;
} SpwmCh_t;

typedef struct {
    uint16_t tick;
    uint32_t bsrr;
} SpwmEvt_t;

#if (BSP_MOTOR_DECAY_MODE == BSP_MOTOR_DECAY_MODE_SLOW)
/* 慢衰减四轮正反转起转死区补偿: LF, LB, RB, RF */
static const MotorDeadzone_t minPwmTbl[Motor_NUM] = {
    [Motor_LF] = {1220.0f, 1000.0f},
    [Motor_LB] = {900.0f,  1050.0f},
    [Motor_RB] = {850.0f,   980.0f},
    [Motor_RF] = {900.0f,  1120.0f}
};
#else
static const MotorDeadzone_t minPwmTbl[Motor_NUM] = {
    [Motor_LF] = {2800.0f, 2800.0f},
    [Motor_LB] = {2800.0f, 2800.0f},
    [Motor_RB] = {2800.0f, 2800.0f},
    [Motor_RF] = {2800.0f, 2800.0f}
};
#endif

/* IN2 统一接 GPIOB，便于 TIM7 用单次 BSRR 同步翻转 */
static const MotorHw_t motorHw[Motor_NUM] = {
    [Motor_LF] = {&htim8, TIM_CHANNEL_2, &htim5, GPIOB, GPIO_PIN_5,  1, -1},
    [Motor_LB] = {&htim8, TIM_CHANNEL_1, &htim3, GPIOB, GPIO_PIN_0,  1, -1},
    [Motor_RB] = {&htim8, TIM_CHANNEL_3, &htim2, GPIOB, GPIO_PIN_1,  1, -1},
    [Motor_RF] = {&htim8, TIM_CHANNEL_4, &htim4, GPIOB, GPIO_PIN_4,  1,  1}
};

static volatile SpwmCh_t pwmShadow[Motor_NUM];
static volatile uint8_t shadowDirty = 0U;

static SpwmEvt_t evtList[Motor_NUM];
static uint8_t evtCnt = 0U;
static uint8_t evtIdx = 0U;
static uint32_t startBsrr = 0U;
static uint16_t wakeTick = SPWM_PERIOD_US;

static float map_pwm(float mag, float minPwm)
{
    float mapped;

    if (minPwm < 0.0f) {
        minPwm = 0.0f;
    } else if (minPwm > BSP_MAX_PWM) {
        minPwm = BSP_MAX_PWM;
    }
    mapped = minPwm + (mag - PWM_DRIVE_DEADZONE) * (BSP_MAX_PWM - minPwm) / (BSP_MAX_PWM - PWM_DRIVE_DEADZONE);
    if (mapped > BSP_MAX_PWM) {
        return BSP_MAX_PWM;
    }
    return mapped;
}

static void spwm_set(Motor_ID_e id, SpwmMode_e mode, float mappedPwm)
{
    SpwmCh_t cfg;

    cfg.mode = mode;
    cfg.onTicks = 0U;
    if (mode == SOFT_PWM_ACTIVE_LOW || mode == SOFT_PWM_ACTIVE_HIGH) {
        float rawTicks = (mappedPwm / BSP_MAX_PWM) * (float)SPWM_PERIOD_US + 0.5f;
        uint16_t ticks = 0U;

        if (rawTicks > 0.0f) {
            ticks = (uint16_t)rawTicks;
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
            cfg.onTicks = ticks;
        }
    }

    __disable_irq();
    pwmShadow[id] = cfg;
    shadowDirty = 1U;
    __enable_irq();
}

/* 按影子配置重建本周期起点电平与时间排序的 BSRR 事件表 */
static void spwm_rebuild(void)
{
    SpwmEvt_t raw[Motor_NUM];
    uint8_t rawCnt = 0U;
    uint32_t bsrr = 0U;

    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++) {
        SpwmCh_t ch = pwmShadow[i];
        uint32_t pin = (uint32_t)motorHw[i].dirPin;

        if (ch.mode == SOFT_PWM_STATIC_0) {
            bsrr |= (pin << 16U);
        } else if (ch.mode == SOFT_PWM_STATIC_1) {
            bsrr |= pin;
        } else if (ch.mode == SOFT_PWM_ACTIVE_LOW) {
            bsrr |= (pin << 16U);
            raw[rawCnt].tick = ch.onTicks;
            raw[rawCnt].bsrr = pin;
            rawCnt++;
        } else {
            bsrr |= pin;
            raw[rawCnt].tick = ch.onTicks;
            raw[rawCnt].bsrr = (pin << 16U);
            rawCnt++;
        }
    }

    for (uint8_t i = 1U; i < rawCnt; i++) {
        SpwmEvt_t key = raw[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && raw[j].tick > key.tick) {
            raw[j + 1] = raw[j];
            j--;
        }
        raw[j + 1] = key;
    }

    /* 相邻边沿小于 6us 合并为一次 BSRR 写 */
    evtCnt = 0U;
    for (uint8_t i = 0U; i < rawCnt; i++) {
        if (evtCnt > 0U && (uint16_t)(raw[i].tick - evtList[evtCnt - 1U].tick) < SPWM_MIN_EDGE_US) {
            evtList[evtCnt - 1U].bsrr |= raw[i].bsrr;
        } else {
            evtList[evtCnt++] = raw[i];
        }
    }

    startBsrr = bsrr;
    shadowDirty = 0U;
}

static void spwm_start_cycle(void)
{
    evtIdx = 0U;
    if (shadowDirty != 0U) {
        spwm_rebuild();
    }
    GPIOB->BSRR = startBsrr;
}

/** @brief 启动四路硬件 PWM、编码器（带最大输入滤波）和 TIM7 软 PWM 中断 */
void Bsp_Motor_Init(void)
{
    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++) {
        TIM_TypeDef *encInst = motorHw[i].encHtim->Instance;

        HAL_TIM_PWM_Start(motorHw[i].pwmHtim, motorHw[i].pwmCh);
        MODIFY_REG(encInst->CR1, TIM_CR1_CKD, TIM_CLOCKDIVISION_DIV4);
        MODIFY_REG(encInst->CCMR1,
                   TIM_CCMR1_IC1F | TIM_CCMR1_IC2F,
                   (15U << TIM_CCMR1_IC1F_Pos) | (15U << TIM_CCMR1_IC2F_Pos));
        HAL_TIM_Encoder_Start(motorHw[i].encHtim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(motorHw[i].encHtim, 0);
        Bsp_Motor_Brake((Motor_ID_e)i);
    }

    spwm_rebuild();
    evtIdx = 0U;
    wakeTick = SPWM_PERIOD_US;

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

/** @brief 电磁短接刹车（IN1/IN2 同时拉高） */
void Bsp_Motor_Brake(Motor_ID_e id)
{
    if (id >= Motor_NUM) {
        return;
    }
    spwm_set(id, SOFT_PWM_STATIC_1, 0.0f);
    HAL_GPIO_WritePin(motorHw[id].dirPort, motorHw[id].dirPin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, (uint32_t)BSP_MAX_PWM);
}

/**
 * @brief 按衰减模式与死区补偿表向指定电机输出 PWM
 * @param id       电机编号
 * @param pwmValue 目标占空比，范围 [-BSP_MAX_PWM, +BSP_MAX_PWM]
 */
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwmValue)
{
    float minPwm;

    if (id >= Motor_NUM) {
        return;
    }
    if (pwmValue >= 0.0f) {
        minPwm = minPwmTbl[id].fwdMin;
    } else {
        minPwm = minPwmTbl[id].revMin;
    }
    pwmValue *= (float)motorHw[id].pwmDir;
    if (pwmValue > BSP_MAX_PWM) {
        pwmValue = BSP_MAX_PWM;
    } else if (pwmValue < -BSP_MAX_PWM) {
        pwmValue = -BSP_MAX_PWM;
    }

#if (BSP_MOTOR_DECAY_MODE == BSP_MOTOR_DECAY_MODE_SLOW)
    if (pwmValue > PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(pwmValue, minPwm);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, (uint32_t)BSP_MAX_PWM);
        spwm_set(id, SOFT_PWM_ACTIVE_LOW, mapped);
    } else if (pwmValue < -PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(-pwmValue, minPwm);
        spwm_set(id, SOFT_PWM_STATIC_1, 0.0f);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, (uint32_t)(BSP_MAX_PWM - mapped));
    } else {
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, 0U);
    }
#else
    if (pwmValue > PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(pwmValue, minPwm);
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, (uint32_t)mapped);
    } else if (pwmValue < -PWM_DRIVE_DEADZONE) {
        float mapped = map_pwm(-pwmValue, minPwm);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, 0U);
        spwm_set(id, SOFT_PWM_ACTIVE_HIGH, mapped);
    } else {
        spwm_set(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(motorHw[id].pwmHtim, motorHw[id].pwmCh, 0U);
    }
#endif
}

/** @brief TIM7 事件驱动软 PWM 中断：按排好序的边沿时刻一次翻转 GPIOB IN2 引脚 */
void Bsp_Motor_TIM7_IRQHandler(void)
{
    uint16_t nowTick;
    uint16_t nextTick;
    uint16_t waitUs;

    if ((TIM7->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM7->SR = 0U;

    nowTick = (uint16_t)(wakeTick + (uint16_t)TIM7->CNT);
    if (nowTick >= SPWM_PERIOD_US) {
        nowTick = 0U;
        spwm_start_cycle();
    }

    while (evtIdx < evtCnt && evtList[evtIdx].tick <= (uint16_t)(nowTick + (SPWM_MIN_EDGE_US - 1U))) {
        GPIOB->BSRR = evtList[evtIdx].bsrr;
        evtIdx++;
    }

    if (evtIdx < evtCnt) {
        nextTick = evtList[evtIdx].tick;
    } else {
        nextTick = SPWM_PERIOD_US;
    }
    if (nextTick <= (uint16_t)(nowTick + (SPWM_MIN_EDGE_US - 1U))) {
        nowTick = 0U;
        spwm_start_cycle();
        while (evtIdx < evtCnt && evtList[evtIdx].tick <= (uint16_t)(SPWM_MIN_EDGE_US - 1U)) {
            GPIOB->BSRR = evtList[evtIdx].bsrr;
            evtIdx++;
        }
        if (evtIdx < evtCnt) {
            nextTick = evtList[evtIdx].tick;
        } else {
            nextTick = SPWM_PERIOD_US;
        }
    }

    waitUs = (uint16_t)(nextTick - nowTick);
    wakeTick = nextTick;
    TIM7->ARR = (uint16_t)(waitUs - 1U);
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
}

/** @brief 读取并清零指定轮编码器脉冲增量（已按安装方向归一化，向前为正） */
float Bsp_Motor_Read_Speed(Motor_ID_e id)
{
    int16_t cnt;

    if (id >= Motor_NUM) {
        return 0.0f;
    }
    cnt = (int16_t)__HAL_TIM_GET_COUNTER(motorHw[id].encHtim);
    __HAL_TIM_SET_COUNTER(motorHw[id].encHtim, 0);
    return (float)(cnt * motorHw[id].encDir);
}
