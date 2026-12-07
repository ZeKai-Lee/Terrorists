#include "bsp_uart_dispatch.h"
#include "usart.h"
#include "drv_Lora.h"
#include "bsp_uart3.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == NULL)
    {
        return;
    }

    if (huart->Instance == USART1)
    {
        Drv_Lora_RxEventHandler(Size);
    }
    else if (huart->Instance == USART3)
    {
        BSP_UART3_RxEventHandler(Size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return;
    }

    if (huart->Instance == USART1)
    {
        Drv_Lora_ErrorHandler();
    }
    else if (huart->Instance == USART3)
    {
        BSP_UART3_ErrorHandler();
    }
}
