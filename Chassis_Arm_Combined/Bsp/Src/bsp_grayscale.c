#include "bsp_grayscale.h"
#include "gpio.h"

/* 单个灰度探头的硬件引脚映射结构体 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} Bsp_Grayscale_Hw_t;

/* 探头映射: PA4 L2, PC3 L1, PC2 M, PC1 R1, PC0 R2 */
static const Bsp_Grayscale_Hw_t s_grayscale_hw[GRAYSCALE_CH_NUM] = {
    [GRAYSCALE_CH_L2] = {GPIOA, GPIO_PIN_4},
    [GRAYSCALE_CH_L1] = {GPIOC, GPIO_PIN_3},
    [GRAYSCALE_CH_M]  = {GPIOC, GPIO_PIN_2},
    [GRAYSCALE_CH_R1] = {GPIOC, GPIO_PIN_1},
    [GRAYSCALE_CH_R2] = {GPIOC, GPIO_PIN_0}
};

/**
 * @brief  读取单路灰度探头的原始电平，不做极性归一化
 * @param  ch  探头通道号，取值 GRAYSCALE_CH_L2 ~ GRAYSCALE_CH_R2
 * @return 1=高电平；0=低电平或通道号越界
 * @note   关键变量：s_grayscale_hw（通道到引脚的只读映射表）
 */
uint8_t Bsp_Grayscale_Read_Raw_Pin(Grayscale_Ch_e ch)
{
    if (ch < GRAYSCALE_CH_NUM)
    {
        GPIO_PinState state = HAL_GPIO_ReadPin(s_grayscale_hw[ch].port, s_grayscale_hw[ch].pin);
        if (state == GPIO_PIN_SET)
        {
            return 1U;
        }
        else
        {
            return 0U;
        }
    }
    else
    {
        return 0U;
    }
}

/**
 * @brief  读取五路原始电平并打包成一字节，bit4..bit0 依次对应 L2..R2
 * @return 打包后的原始电平掩码，异常通道按低电平处理
 * @note   关键变量：s_grayscale_hw、GRAYSCALE_CH_NUM（移位量 = CH_NUM-1-i，故最左通道占最高位）
 */
uint8_t Bsp_Grayscale_Read_Raw_Mask(void)
{
    uint8_t raw_mask = 0U;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t level = Bsp_Grayscale_Read_Raw_Pin((Grayscale_Ch_e)i);
        if (level == 1U) {
            uint8_t bit_shift = (uint8_t)(((uint8_t)GRAYSCALE_CH_NUM - 1U) - i);
            raw_mask |= (uint8_t)(1U << bit_shift);
        }
    }

    return raw_mask;
}
