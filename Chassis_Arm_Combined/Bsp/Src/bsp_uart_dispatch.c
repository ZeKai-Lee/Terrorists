#include "bsp_uart_dispatch.h"
#include "usart.h"
#include "drv_Lora.h"
#include "bsp_vision.h"
#include "bsp_uart3.h"

/**
 * @brief  USART1/2/3的IDLE收帧，按Instance转给对应驱动
 * @param  huart  触发回调的串口句柄
 * @param  Size   本次收到的字节数
 */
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
    else if (huart->Instance == USART2)
    {
        Bsp_Vision_RxEventHandler(Size);
    }
    else if (huart->Instance == USART3)
    {
        BSP_UART3_RxEventHandler(Size);
    }
}

/**
 * @brief  串口错误统一入口，按串口分发到对应驱动的恢复函数
 * @param  huart 触发回调的串口句柄
 */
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
    else if (huart->Instance == USART2)
    {
        Bsp_Vision_ErrorHandler();
    }
    else if (huart->Instance == USART3)
    {
        BSP_UART3_ErrorHandler();
    }
}
