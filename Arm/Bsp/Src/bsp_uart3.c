#include "bsp_uart3.h"
#include "usart.h"
#include <string.h>

static uint8_t s_rx_dma_buf[BSP_UART3_RX_BUF_SIZE];    // DMA 直接写入的接收缓冲
static uint8_t s_rx_copy_buf[BSP_UART3_RX_BUF_SIZE];   // 中断里拷出的帧副本，供主循环安全读取
static uint8_t s_tx_dma_buf[BSP_UART3_TX_BUF_SIZE];    // DMA 发送缓冲，必须活到发送结束

static volatile uint16_t s_rx_len = 0U;                // 当前待取帧的有效字节数
static volatile uint8_t s_rx_ready = 0U;               // 1=有新帧待取，0=无

static void bsp_uart3_start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma_buf, BSP_UART3_RX_BUF_SIZE);
    if (huart3.hdmarx != NULL)
    {
        /* 屏蔽半传输中断，仅在 IDLE 或满缓冲时触发 */
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }
}

void BSP_UART3_Init(void)
{
    s_rx_len = 0U;
    s_rx_ready = 0U;
    bsp_uart3_start_rx();
}

uint8_t BSP_UART3_IsTxReady(void)
{
    return (huart3.gState == HAL_UART_STATE_READY) ? 1U : 0U;
}

static uint8_t bsp_uart3_prepare_tx(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || len > BSP_UART3_TX_BUF_SIZE)
    {
        return 0U;
    }
    if (huart3.gState != HAL_UART_STATE_READY)
    {
        return 0U;
    }

    memcpy(s_tx_dma_buf, data, len);
    return 1U;
}

uint8_t BSP_UART3_SendDMA(const uint8_t *data, uint16_t len)
{
    if (bsp_uart3_prepare_tx(data, len) == 0U)
    {
        return 0U;
    }
    if (HAL_UART_Transmit_DMA(&huart3, s_tx_dma_buf, len) == HAL_OK)
    {
        return 1U;
    }
    return 0U;
}

uint8_t BSP_UART3_SendBlocking(const uint8_t *data, uint16_t len)
{
    if (bsp_uart3_prepare_tx(data, len) == 0U)
    {
        return 0U;
    }
    if (HAL_UART_Transmit(&huart3, s_tx_dma_buf, len, 10U) == HAL_OK)
    {
        return 1U;
    }
    return 0U;
}

uint16_t BSP_UART3_ReadFrame(uint8_t *out_buf, uint16_t max_len)
{
    uint16_t copy_len = 0U;

    if (out_buf == NULL || max_len == 0U || s_rx_ready == 0U)
    {
        return 0U;
    }

    __disable_irq();
    copy_len = s_rx_len;
    if (copy_len > max_len)
    {
        copy_len = max_len;
    }
    memcpy(out_buf, s_rx_copy_buf, copy_len);
    s_rx_ready = 0U;
    s_rx_len = 0U;
    __enable_irq();

    return copy_len;
}

uint32_t BSP_UART3_GetTick(void)
{
    return HAL_GetTick();
}

void BSP_UART3_RxEventHandler(uint16_t size)
{
    uint16_t valid_size = size;

    if (valid_size > BSP_UART3_RX_BUF_SIZE)
    {
        valid_size = BSP_UART3_RX_BUF_SIZE;
    }
    if (valid_size > 0U)
    {
        memcpy(s_rx_copy_buf, s_rx_dma_buf, valid_size);
        s_rx_len = valid_size;
        s_rx_ready = 1U;
    }

    bsp_uart3_start_rx();
}

void BSP_UART3_ErrorHandler(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    HAL_UART_AbortReceive(&huart3);
    bsp_uart3_start_rx();
}
