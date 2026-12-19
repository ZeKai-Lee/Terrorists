#include "usart.h"
#include "drv_Lora.h"
#include "bsp_vision.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == NULL) return;

    if (huart->Instance == USART1)
        Drv_Lora_RxEventHandler(Size);
    else if (huart->Instance == USART2)
        bsp_vision_on_idle(Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return;

    if (huart->Instance == USART1)
        Drv_Lora_ErrorHandler();
    else if (huart->Instance == USART2)
        bsp_vision_on_err();
}
