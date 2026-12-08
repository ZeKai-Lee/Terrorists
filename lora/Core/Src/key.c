#include "key.h"
#include "main.h"

uint8_t key_read(void)
{
    uint8_t bits = 0;

    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)  == GPIO_PIN_RESET) bits |= 0x01;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1)  == GPIO_PIN_RESET) bits |= 0x02;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9)  == GPIO_PIN_RESET) bits |= 0x04;
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_14) == GPIO_PIN_RESET) bits |= 0x08;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) bits |= 0x10;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) bits |= 0x20;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8)  == GPIO_PIN_RESET) bits |= 0x40;
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) bits |= 0x80;

    return bits;
}