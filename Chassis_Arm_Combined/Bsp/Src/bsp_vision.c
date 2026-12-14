#include "bsp_vision.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart2_rx;

#define VISION_RX_BUF_SIZE  256U

static uint8_t dma_buf[VISION_RX_BUF_SIZE];
static VisionFrame_t raw_frame;
static uint8_t vis_stage = 1U;      /* 1=车牌识别, 2=红绿灯识别 */
static uint8_t rx_en = 1U;

//启动串口2的函数
static void start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dma_buf, sizeof(dma_buf));
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

void bsp_vision_init(uint8_t send_banner)
{
    memset(&raw_frame, 0, sizeof(raw_frame));
    vis_stage = 1U;
    rx_en = 1U;
    if (send_banner != 0U) {
        static const char banner[] = "STM32 ready\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)banner, (uint16_t)(sizeof(banner) - 1U), 100U);
    }
    start_rx();
}

void bsp_vision_reset(void)
{
    vis_stage = 1U;
    bsp_vision_rx_enable(1U);
}

void bsp_vision_on_idle(uint16_t size)
{
    if (!rx_en) {
        return;
    }
    if (size >= VISION_FRAME_LEN) {
        alg_vision_parse(dma_buf, size, &raw_frame);
    }
    start_rx();
}

void bsp_vision_on_err(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    HAL_UART_AbortReceive(&huart2);
    if (rx_en) {
        start_rx();
    }
}

void bsp_vision_get(VisionFrame_t *out)
{
    __disable_irq();
    *out = raw_frame;
    __enable_irq();
}

void bsp_vision_get_filtered(uint8_t stage, VisionFrame_t *out)
{
    VisionFrame_t raw;

    bsp_vision_get(&raw);
    alg_vision_filter(&raw, stage, out);
}

void bsp_vision_set_stage(uint8_t stage)
{
    vis_stage = stage;
}

uint8_t bsp_vision_get_stage(void)
{
    return vis_stage;
}

void bsp_vision_send_cmd(uint8_t cmd)
{
    uint8_t tx[2] = {0xAAU, cmd};

    HAL_UART_Transmit(&huart2, tx, 2U, 2U);
}

void bsp_vision_rx_enable(uint8_t en)
{
    if (en != 0U) {
        HAL_UART_AbortReceive(&huart2);
        __disable_irq();
        memset(&raw_frame, 0, sizeof(raw_frame));
        __enable_irq();
        rx_en = 1U;
        start_rx();
    } else {
        rx_en = 0U;
        HAL_UART_AbortReceive(&huart2);
    }
}