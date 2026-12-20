#include "usart.h"
#include "drv_Lora.h"
#include "bsp_vision.h"

/* 统一分发 USART1（LoRa 遥控）与 USART2（视觉）的空闲接收回调 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1) {
        Drv_Lora_RxEventHandler(Size);
    } else if (huart->Instance == USART2) {
        bsp_vision_on_idle(Size);
    }
}

/* 统一分发 USART1 与 USART2 的串口错误恢复回调 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        Drv_Lora_ErrorHandler();
    } else if (huart->Instance == USART2) {
        bsp_vision_on_err();
    }
}
