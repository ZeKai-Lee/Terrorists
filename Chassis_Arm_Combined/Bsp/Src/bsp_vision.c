#include "bsp_vision.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart2_rx;

#define VISION_RX_BUF_SIZE  256U

static uint8_t dma_buf[VISION_RX_BUF_SIZE];
static VisionFrame_t raw_frame;
static volatile uint32_t rx_ok_cnt = 0U;
static volatile uint32_t err_cnt = 0U;

uint8_t g_vision_stage = 1U;    /* 1=车牌, 2=红绿灯 */

static void start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dma_buf, sizeof(dma_buf));
    if (huart2.hdmarx != NULL)
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

void bsp_vision_init(uint8_t send_banner)
{
    memset(&raw_frame, 0, sizeof(raw_frame));
    rx_ok_cnt = 0U;
    err_cnt = 0U;
    g_vision_stage = 1U;

    if (send_banner != 0U)
    {
        static const char banner[] = "STM32 ready\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)banner, (uint16_t)(sizeof(banner) - 1U), 100U);
    }

    start_rx();
}

void bsp_vision_on_idle(uint16_t size)
{
    if (size >= VISION_FRAME_LEN && size <= VISION_RX_BUF_SIZE)
    {
        if (alg_vision_parse(dma_buf, size, &raw_frame) != 0U)
            rx_ok_cnt++;
    }

    start_rx();
}

void bsp_vision_on_err(void)
{
    err_cnt++;
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    HAL_UART_AbortReceive(&huart2);
    start_rx();
}

void bsp_vision_get(VisionFrame_t *out)
{
    if (out == NULL) return;

    __disable_irq();
    *out = raw_frame;
    __enable_irq();
}

void bsp_vision_get_filtered(uint8_t stage, VisionFrame_t *out)
{
    VisionFrame_t raw;

    if (out == NULL) return;

    bsp_vision_get(&raw);
    alg_vision_filter(&raw, stage, out);
}

void bsp_vision_set_stage(uint8_t stage)
{
    g_vision_stage = stage;
}

uint8_t bsp_vision_get_stage(void)
{
    return g_vision_stage;
}

void bsp_vision_send_cmd(uint8_t cmd)
{
    static uint8_t tx_buf[2];
    tx_buf[0] = 0xAAU;
    tx_buf[1] = cmd;
    HAL_UART_Transmit(&huart2, tx_buf, 2U, 2U);
}

void bsp_vision_get_stats(uint32_t *rx, uint32_t *err)
{
    __disable_irq();
    if (rx != NULL) *rx = rx_ok_cnt;
    if (err != NULL) *err = err_cnt;
    __enable_irq();
}
