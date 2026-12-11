#include "bsp_vision.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart2_rx;

#define VISION_RX_BUF_SIZE  256U

static uint8_t dmaBuf[VISION_RX_BUF_SIZE];
static VisionFrame_t rawFrame;
static uint8_t visStage = 1U;       /* 1=车牌识别, 2=红绿灯识别 */

static void start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dmaBuf, sizeof(dmaBuf));
    if (huart2.hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

void bsp_vision_init(uint8_t sendBanner)
{
    memset(&rawFrame, 0, sizeof(rawFrame));
    visStage = 1U;
    if (sendBanner != 0U) {
        static const char banner[] = "STM32 ready\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)banner, (uint16_t)(sizeof(banner) - 1U), 100U);
    }
    start_rx();
}

void bsp_vision_on_idle(uint16_t size)
{
    if (size >= VISION_FRAME_LEN && size <= VISION_RX_BUF_SIZE) {
        alg_vision_parse(dmaBuf, size, &rawFrame);
    }
    start_rx();
}

void bsp_vision_on_err(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    HAL_UART_AbortReceive(&huart2);
    start_rx();
}

void bsp_vision_get(VisionFrame_t *out)
{
    if (out == NULL) {
        return;
    }
    __disable_irq();
    *out = rawFrame;
    __enable_irq();
}

void bsp_vision_get_filtered(uint8_t stage, VisionFrame_t *out)
{
    VisionFrame_t raw;

    if (out == NULL) {
        return;
    }
    bsp_vision_get(&raw);
    alg_vision_filter(&raw, stage, out);
}

void bsp_vision_set_stage(uint8_t stage)
{
    visStage = stage;
}

uint8_t bsp_vision_get_stage(void)
{
    return visStage;
}

void bsp_vision_send_cmd(uint8_t cmd)
{
    static uint8_t txBuf[2];

    txBuf[0] = 0xAAU;
    txBuf[1] = cmd;
    HAL_UART_Transmit(&huart2, txBuf, 2U, 2U);
}
