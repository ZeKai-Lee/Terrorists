#include "bsp_grayscale.h"
#include "gpio.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} GrayPin_t;

/* 探头引脚: PA4 L2, PC3 L1, PC2 M, PC1 R1, PC0 R2 */
static const GrayPin_t grayPin[GRAYSCALE_CH_NUM] = {
    [GRAYSCALE_CH_L2] = {GPIOA, GPIO_PIN_4},
    [GRAYSCALE_CH_L1] = {GPIOC, GPIO_PIN_3},
    [GRAYSCALE_CH_M]  = {GPIOC, GPIO_PIN_2},
    [GRAYSCALE_CH_R1] = {GPIOC, GPIO_PIN_1},
    [GRAYSCALE_CH_R2] = {GPIOC, GPIO_PIN_0}
};

uint8_t Bsp_Grayscale_Read_Raw_Pin(Grayscale_Ch_e ch)
{
    if (ch >= GRAYSCALE_CH_NUM) {
        return 0U;
    }
    if (HAL_GPIO_ReadPin(grayPin[ch].port, grayPin[ch].pin) == GPIO_PIN_SET) {
        return 1U;
    }
    return 0U;
}

uint8_t Bsp_Grayscale_Read_Raw_Mask(void)
{
    uint8_t mask = 0U;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        if (Bsp_Grayscale_Read_Raw_Pin((Grayscale_Ch_e)i) != 0U) {
            mask |= (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        }
    }
    return mask;
}
