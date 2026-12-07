#ifndef BSP_UART3_H
#define BSP_UART3_H

#include <stdint.h>

#define BSP_UART3_RX_BUF_SIZE 128U
#define BSP_UART3_TX_BUF_SIZE 128U

void BSP_UART3_Init(void);
uint8_t BSP_UART3_IsTxReady(void);
uint8_t BSP_UART3_SendDMA(const uint8_t *data, uint16_t len);
uint8_t BSP_UART3_SendBlocking(const uint8_t *data, uint16_t len);
uint16_t BSP_UART3_ReadFrame(uint8_t *out_buf, uint16_t max_len);
uint32_t BSP_UART3_GetTick(void);

/* 在工程统一的 HAL_UARTEx_RxEventCallback 和 HAL_UART_ErrorCallback 中调用 */
void BSP_UART3_RxEventHandler(uint16_t size);
void BSP_UART3_ErrorHandler(void);

#endif