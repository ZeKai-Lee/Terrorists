#include "lora.h"
#include "main.h"

void lora_send(const uint8_t *buf, uint16_t len)
{
    uint32_t t;

    //等 AUX 变高，说明模块有空能收数据
    t = HAL_GetTick();
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET)
    {
        if (HAL_GetTick() - t > 5)
        {
            break;
        }
    }

    //把字节塞到usart1
    for (uint16_t i = 0; i < len; i++)
    {
        while ((USART1->SR & USART_SR_TXE) == 0);
        USART1->DR = buf[i];
    }


    while ((USART1->SR & USART_SR_TC) == 0);
}