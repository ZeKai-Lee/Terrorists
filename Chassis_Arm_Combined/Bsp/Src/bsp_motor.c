#include "bsp_motor.h"
#include "tim.h"

#define PWM_DRIVE_DEADZONE          10.0f   // 低于死区不输出，避免低速硬刹车顿挫
#define BSP_SOFT_PWM_PERIOD_US      500U    // TIM7 软 PWM 周期 500us, 2kHz
#define BSP_SOFT_PWM_MIN_EDGE_US    6U      // 最小边沿间隔 6us，避开中断切换盲区

/* 四轮全快衰减起转补偿表，下标依次为 LF, LB, RB, RF */
volatile Bsp_Motor_Deadzone_t g_fast_decay_min_pwm[Motor_NUM] = {
    [Motor_LF] = {2800.0f, 2800.0f},
    [Motor_LB] = {2800.0f, 2800.0f},
    [Motor_RB] = {2800.0f, 2800.0f},
    [Motor_RF] = {2800.0f, 2800.0f}
};

/* 四轮全慢衰减起转补偿表，已经按低速与80RPM实测校准过 */
volatile Bsp_Motor_Deadzone_t g_slow_decay_min_pwm[Motor_NUM] = {
    [Motor_LF] = {1220.0f, 1000.0f},
    [Motor_LB] = {900.0f,  1050.0f},
    [Motor_RB] = {850.0f,   980.0f},
    [Motor_RF] = {900.0f,  1120.0f}
};

typedef struct {
    TIM_HandleTypeDef *pwm_htim;
    uint32_t pwm_channel;
    TIM_HandleTypeDef *enc_htim;
    GPIO_TypeDef *dir_port;      // 方向脚，接 AT8236 IN2
    uint16_t dir_pin;
    int8_t pwm_dir;
    int8_t enc_dir;
} Bsp_Motor_Hw_t;

/* 四路电机硬件映射: M1 左前, M2 左后, M3 右后, M4 右前; IN2 全在 GPIOB 以支持单次 BSRR 写 */
static const Bsp_Motor_Hw_t s_motor_hw[Motor_NUM] = {
    [Motor_LF] = {&htim8, TIM_CHANNEL_2, &htim5, GPIOB, GPIO_PIN_5,  1, -1},
    [Motor_LB] = {&htim8, TIM_CHANNEL_1, &htim3, GPIOB, GPIO_PIN_0,  1, -1},
    [Motor_RB] = {&htim8, TIM_CHANNEL_3, &htim2, GPIOB, GPIO_PIN_1,  1, -1},
    [Motor_RF] = {&htim8, TIM_CHANNEL_4, &htim4, GPIOB, GPIO_PIN_4,  1,  1}
};

typedef enum {
    SOFT_PWM_STATIC_0 = 0U,     // IN2 恒低电平
    SOFT_PWM_STATIC_1,          // IN2 恒高电平
    SOFT_PWM_ACTIVE_LOW,        // 周期内先低后高，用于慢衰减正转
    SOFT_PWM_ACTIVE_HIGH        // 周期内先高后低，用于快衰减反转
} SoftPwm_Mode_e;

typedef struct {
    SoftPwm_Mode_e mode;
    uint16_t on_ticks;          /* 周期内翻转时刻，单位 us */
} SoftPwm_ChCfg_t;

typedef struct {
    uint16_t tick;              /* 周期内触发时刻，单位 us */
    uint32_t bsrr;              /* GPIOB->BSRR 写入掩码 */
} SoftPwm_Event_t;

static volatile SoftPwm_ChCfg_t s_pwm_shadow[Motor_NUM];
static volatile uint8_t s_shadow_dirty = 0U;

static SoftPwm_Event_t s_events[Motor_NUM];
static uint8_t s_evt_cnt = 0U;
static uint8_t s_evt_idx = 0U;
static uint32_t s_start_bsrr = 0U;                          /* 每个周期起点的 GPIOB 初始掩码 */
static uint16_t s_last_wake_tick = BSP_SOFT_PWM_PERIOD_US;  /* 上次中断对应的周期内时刻，单位 us */

/**
 * @brief  死区补偿映射：把PWM_DRIVE_DEADZONE~BSP_MAX_PWM的目标值线性映射到 min_pwm~BSP_MAX_PWM
 * @param  mag      目标占空比幅值（需保证已大于 PWM_DRIVE_DEADZONE才会起转）
 * @param  min_pwm  该轮该方向的起转最小补偿值，内部夹紧到 0~BSP_MAX_PWM
 * @return 映射后的占空比，不超过 BSP_MAX_PWM
 * @note   关键变量：PWM_DRIVE_DEADZONE、BSP_MAX_PWM、g_slow_decay_min_pwm / g_fast_decay_min_pwm
 */
static float Bsp_Motor_Map_Pwm(float mag, float min_pwm)
{
    if (min_pwm < 0.0f)
    {
        min_pwm = 0.0f;
    }
    else if (min_pwm > BSP_MAX_PWM)
    {
        min_pwm = BSP_MAX_PWM;
    }

    float mapped = min_pwm +
                   (mag - PWM_DRIVE_DEADZONE) *
                   (BSP_MAX_PWM - min_pwm) /
                   (BSP_MAX_PWM - PWM_DRIVE_DEADZONE);

    if (mapped > BSP_MAX_PWM)
    {
        mapped = BSP_MAX_PWM;
    }
    return mapped;
}

/**
 * @brief  写入单路 IN2软 PWM 的影子配置，只登记不生效，等本周期起点重建后生效
 * @param  id          电机编号
 * @param  mode        静态 0 / 静态 1 / 反相软 PWM / 同相软 PWM
 * @param  mapped_pwm  已做死区补偿的占空比，仅活动模式用到
 * @note   关键变量：s_pwm_shadow、s_shadow_dirty
 * @note   占空比换算成 500us 周期内的微秒数；小于 6us 或大于 494us 时退化为静态电平，避免过短边沿
 */
static void Bsp_Motor_SoftPwm_SetChannel(Motor_ID_e id, SoftPwm_Mode_e mode, float mapped_pwm)
{
    SoftPwm_ChCfg_t cfg;
    cfg.mode = mode;
    cfg.on_ticks = 0U;

    if (mode == SOFT_PWM_ACTIVE_LOW || mode == SOFT_PWM_ACTIVE_HIGH)
    {
        float raw_ticks = (mapped_pwm / BSP_MAX_PWM) * (float)BSP_SOFT_PWM_PERIOD_US + 0.5f;
        uint16_t ticks = (raw_ticks < 0.0f) ? 0U : (uint16_t)raw_ticks;

        if (ticks < BSP_SOFT_PWM_MIN_EDGE_US)
        {
            cfg.mode = (mode == SOFT_PWM_ACTIVE_LOW) ? SOFT_PWM_STATIC_1 : SOFT_PWM_STATIC_0;
        }
        else if (ticks > (uint16_t)(BSP_SOFT_PWM_PERIOD_US - BSP_SOFT_PWM_MIN_EDGE_US))
        {
            cfg.mode = (mode == SOFT_PWM_ACTIVE_LOW) ? SOFT_PWM_STATIC_0 : SOFT_PWM_STATIC_1;
        }
        else
        {
            cfg.on_ticks = ticks;
        }
    }

    __disable_irq();
    s_pwm_shadow[id] = cfg;
    s_shadow_dirty = 1U;
    __enable_irq();
}

/**
 * @brief  把四路影子配置编译成一帧事件表：周期起点掩码 + 按时间升序的 BSRR 翻转事件
 * @note   关键变量：s_pwm_shadow → s_start_bsrr、s_events、s_evt_cnt、s_shadow_dirty
 * @note   间隔小于 6us 的相邻翻转合并成一次 BSRR 写，减少短中断压力；最多 4 项，用插入排序
 */
static void Bsp_Motor_SoftPwm_Rebuild(void)
{
    SoftPwm_Event_t raw_ev[Motor_NUM];
    uint8_t raw_cnt = 0U;
    uint32_t start_bsrr = 0U;

    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++)
    {
        SoftPwm_ChCfg_t ch = s_pwm_shadow[i];
        uint32_t pin = (uint32_t)s_motor_hw[i].dir_pin;

        if (ch.mode == SOFT_PWM_STATIC_0)
        {
            start_bsrr |= (pin << 16U);
        }
        else if (ch.mode == SOFT_PWM_STATIC_1)
        {
            start_bsrr |= pin;
        }
        else if (ch.mode == SOFT_PWM_ACTIVE_LOW)
        {
            start_bsrr |= (pin << 16U);
            raw_ev[raw_cnt].tick = ch.on_ticks;
            raw_ev[raw_cnt].bsrr = pin;
            raw_cnt++;
        }
        else
        {
            start_bsrr |= pin;
            raw_ev[raw_cnt].tick = ch.on_ticks;
            raw_ev[raw_cnt].bsrr = (pin << 16U);
            raw_cnt++;
        }
    }

    /* 插入排序，最多 4 项 */
    for (uint8_t i = 1U; i < raw_cnt; i++)
    {
        SoftPwm_Event_t key = raw_ev[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && raw_ev[j].tick > key.tick)
        {
            raw_ev[j + 1] = raw_ev[j];
            j--;
        }
        raw_ev[j + 1] = key;
    }

    /* 合并间隔 <= 5us 的相邻翻转，减少短中断压力 */
    s_evt_cnt = 0U;
    for (uint8_t i = 0U; i < raw_cnt; i++)
    {
        if (s_evt_cnt > 0U &&
            (uint16_t)(raw_ev[i].tick - s_events[s_evt_cnt - 1U].tick) < BSP_SOFT_PWM_MIN_EDGE_US)
        {
            s_events[s_evt_cnt - 1U].bsrr |= raw_ev[i].bsrr;
        }
        else
        {
            s_events[s_evt_cnt++] = raw_ev[i];
        }
    }

    s_start_bsrr = start_bsrr;
    s_shadow_dirty = 0U;
}

/**
 * @brief  开启一个软PWM周期
 * @note   关键变量：s_evt_idx、s_shadow_dirty、s_start_bsrr
 * @note   只在TIM7中断里调用，是每500us的周期点
 */
static void Bsp_Motor_SoftPwm_StartCycle(void)
{
    s_evt_idx = 0U;
    if (s_shadow_dirty != 0U)
    {
        Bsp_Motor_SoftPwm_Rebuild();
    }
    GPIOB->BSRR = s_start_bsrr;
}

/**
 * @brief  电机外设初始化：启动四路硬 PWM、配置编码器滤波、逐轮制动、配好 TIM7 软 PWM 时基
 * @note   关键变量：s_motor_hw、s_pwm_shadow、s_events、s_evt_cnt、s_last_wake_tick
 * @note   编码器先DIV4分频并开 IC1F/IC2F=15 输入滤波，用来压PWM开关毛刺
 */
void Bsp_Motor_Init(void)
{
    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++)
    {
        HAL_TIM_PWM_Start(s_motor_hw[i].pwm_htim, s_motor_hw[i].pwm_channel);

        /* 拉满编码器输入滤波 DIV4 + IC1F/IC2F=15，抑制 PWM 开关毛刺 */
        TIM_TypeDef *enc_inst = s_motor_hw[i].enc_htim->Instance;
        MODIFY_REG(enc_inst->CR1, TIM_CR1_CKD, TIM_CLOCKDIVISION_DIV4);
        MODIFY_REG(enc_inst->CCMR1,
                   TIM_CCMR1_IC1F | TIM_CCMR1_IC2F,
                   (15U << TIM_CCMR1_IC1F_Pos) | (15U << TIM_CCMR1_IC2F_Pos));

        HAL_TIM_Encoder_Start(s_motor_hw[i].enc_htim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(s_motor_hw[i].enc_htim, 0);
        Bsp_Motor_Brake((Motor_ID_e)i);
    }

    Bsp_Motor_SoftPwm_Rebuild();
    s_evt_idx = 0U;
    s_last_wake_tick = BSP_SOFT_PWM_PERIOD_US;

    /* 启动 TIM7，72MHz / 72 = 1MHz */
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = TIM_CR1_URS;
    TIM7->PSC = 71U;
    TIM7->ARR = BSP_SOFT_PWM_PERIOD_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UIE;

    HAL_NVIC_SetPriority(TIM7_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief 紧急驻车制动
 * @param id 电机的id
 */
void Bsp_Motor_Brake(Motor_ID_e id)
{
    if (id >= Motor_NUM)
    {
        return;
    }

    Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_STATIC_1, 0.0f);
    HAL_GPIO_WritePin(s_motor_hw[id].dir_port, s_motor_hw[id].dir_pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, (uint32_t)BSP_MAX_PWM);
}

/**
 * @brief 为四个电机独立输出PWM值
 * @param id 电机id（没什么好说的）
 * @param pwm_value 占空比
 */
void Bsp_Motor_Set_PWM(Motor_ID_e id, float pwm_value)
{
    if (id >= Motor_NUM)
    {
        return;
    }

    uint8_t is_logical_fwd = (pwm_value >= 0.0f) ? 1U : 0U;
    pwm_value *= (float)s_motor_hw[id].pwm_dir;

    if (pwm_value > BSP_MAX_PWM)
    {
        pwm_value = BSP_MAX_PWM;
    }
    else if (pwm_value < -BSP_MAX_PWM)
    {
        pwm_value = -BSP_MAX_PWM;
    }

#if (BSP_MOTOR_DECAY_MODE == BSP_MOTOR_DECAY_MODE_SLOW)
    float min_pwm = (is_logical_fwd != 0U)
                        ? g_slow_decay_min_pwm[id].fwd_min_pwm
                        : g_slow_decay_min_pwm[id].rev_min_pwm;

    /* 全慢衰减: 关断期均保持 IN1=1, IN2=1 */
    if (pwm_value > PWM_DRIVE_DEADZONE)
    {
        /* 正转: IN1 恒高，IN2 反相软 PWM */
        float mapped = Bsp_Motor_Map_Pwm(pwm_value, min_pwm);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, (uint32_t)BSP_MAX_PWM);
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_ACTIVE_LOW, mapped);
    }
    else if (pwm_value < -PWM_DRIVE_DEADZONE)
    {
        /* 反转: IN2 恒高，IN1 反相硬件 PWM */
        float mapped = Bsp_Motor_Map_Pwm(-pwm_value, min_pwm);
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_STATIC_1, 0.0f);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel,
                              (uint32_t)(BSP_MAX_PWM - mapped));
    }
    else
    {
        /* 微小指令滑行过渡: IN1=0, IN2=0 */
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, 0U);
    }
#else
    float min_pwm = (is_logical_fwd != 0U)
                        ? g_fast_decay_min_pwm[id].fwd_min_pwm
                        : g_fast_decay_min_pwm[id].rev_min_pwm;

    /* 全快衰减: 关断期均保持 IN1=0, IN2=0 */
    if (pwm_value > PWM_DRIVE_DEADZONE)
    {
        float mapped = Bsp_Motor_Map_Pwm(pwm_value, min_pwm);
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, (uint32_t)mapped);
    }
    else if (pwm_value < -PWM_DRIVE_DEADZONE)
    {
        float mapped = Bsp_Motor_Map_Pwm(-pwm_value, min_pwm);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, 0U);
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_ACTIVE_HIGH, mapped);
    }
    else
    {
        Bsp_Motor_SoftPwm_SetChannel(id, SOFT_PWM_STATIC_0, 0.0f);
        __HAL_TIM_SET_COMPARE(s_motor_hw[id].pwm_htim, s_motor_hw[id].pwm_channel, 0U);
    }
#endif
}

/**
 * @brief  软PWM事件调度，翻转已到点的事件后按下一个事件重装ARR
 * @note   关键变量：s_events、s_evt_idx、s_last_wake_tick、s_start_bsrr
 * @note   在TIM7中断里跑；下一个翻转距当前不足6us时直接并入下一周期起点
 */
void Bsp_Motor_TIM7_IRQHandler(void)
{
    uint16_t t_curr;
    uint16_t next_tick;
    uint16_t wait_us;

    if ((TIM7->SR & TIM_SR_UIF) == 0U)
    {
        return;
    }
    TIM7->SR = 0U;

    t_curr = (uint16_t)(s_last_wake_tick + (uint16_t)TIM7->CNT);
    if (t_curr >= BSP_SOFT_PWM_PERIOD_US)
    {
        t_curr = 0U;
        Bsp_Motor_SoftPwm_StartCycle();
    }

    while (s_evt_idx < s_evt_cnt &&
           s_events[s_evt_idx].tick <= (uint16_t)(t_curr + (BSP_SOFT_PWM_MIN_EDGE_US - 1U)))
    {
        GPIOB->BSRR = s_events[s_evt_idx].bsrr;
        s_evt_idx++;
    }

    next_tick = (s_evt_idx < s_evt_cnt) ? s_events[s_evt_idx].tick : BSP_SOFT_PWM_PERIOD_US;
    if (next_tick <= (uint16_t)(t_curr + (BSP_SOFT_PWM_MIN_EDGE_US - 1U)))
    {
        /* 临近周期结尾直接并入下一周期起点，防止短定时溢出 */
        t_curr = 0U;
        Bsp_Motor_SoftPwm_StartCycle();
        while (s_evt_idx < s_evt_cnt &&
               s_events[s_evt_idx].tick <= (uint16_t)(BSP_SOFT_PWM_MIN_EDGE_US - 1U))
        {
            GPIOB->BSRR = s_events[s_evt_idx].bsrr;
            s_evt_idx++;
        }
        next_tick = (s_evt_idx < s_evt_cnt) ? s_events[s_evt_idx].tick : BSP_SOFT_PWM_PERIOD_US;
    }

    wait_us = (uint16_t)(next_tick - t_curr);
    s_last_wake_tick = next_tick;
    TIM7->ARR = (uint16_t)(wait_us - 1U);
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
}

/**
 * @brief 读取不同电机的编码器值
 */
float Bsp_Motor_Read_Speed(Motor_ID_e id)
{
    if (id >= Motor_NUM)
    {
        return 0.0f;
    }

    int16_t current_cnt = (int16_t)__HAL_TIM_GET_COUNTER(s_motor_hw[id].enc_htim);
    __HAL_TIM_SET_COUNTER(s_motor_hw[id].enc_htim, 0);

    return (float)(current_cnt * s_motor_hw[id].enc_dir);
}
