#include "bsp_vision.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart2_rx;

#define BSP_VISION_RX_BUF_SIZE  256U

static uint8_t s_dma_buf[BSP_VISION_RX_BUF_SIZE];   /* USART2 DMA 原始接收缓冲 */
static VisionFrame_t s_raw_frame;                   /* 最近一次解析成功的完整视觉帧 */
static volatile uint32_t s_rx_ok_cnt = 0U;          /* 视觉协议帧累计解析成功次数 */
static volatile uint32_t s_err_cnt = 0U;            /* USART2 串口错误恢复计数 */
static volatile uint32_t s_last_rx_tick = 0U;       /* 最近收到合法视觉帧的系统毫秒时间戳 */

uint8_t g_vision_stage = 1U;                        /* 1=车牌, 2=红绿灯 */

/**
 * @brief  启动 USART2的 IDLE+DMA接收
 * @note   关键变量：s_dma_buf、huart2.hdmarx、hdma_usart2_rx
 */
static void vision_start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_buf, sizeof(s_dma_buf));
    if (huart2.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/**
 * @brief  视觉通道初始化：清帧与统计、阶段复位到 1，可选发开机横幅，最后启动接收
 * @param  send_boot_banner  0=不发；非 0=发 "STM32 ready\r\n" 告知视觉端主控已就绪
 * @note   关键变量：s_raw_frame、s_rx_ok_cnt、s_err_cnt、s_last_rx_tick、g_vision_stage
 */
void Bsp_Vision_Init(uint8_t send_boot_banner)
{
    memset(&s_raw_frame, 0, sizeof(s_raw_frame));
    s_rx_ok_cnt = 0U;
    s_err_cnt = 0U;
    s_last_rx_tick = 0U;
    g_vision_stage = 1U;

    if (send_boot_banner != 0U)
    {
        static const char banner[] = "STM32 ready\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)banner, (uint16_t)(sizeof(banner) - 1U), 100U);
    }

    vision_start_rx();
}

/**
 * @brief  收帧回调，长度够就原地解析
 * @param  size 本次收到的字节数
 * @note   关键变量：s_dma_buf、s_raw_frame、s_rx_ok_cnt、s_last_rx_tick
 * @note   一次窗口只取第一帧，不跨事件拼帧
 */
void Bsp_Vision_RxEventHandler(uint16_t size)
{
    if (size >= VISION_FRAME_LEN && size <= BSP_VISION_RX_BUF_SIZE)
    {
        if (alg_vision_parse(s_dma_buf, size, &s_raw_frame) != 0U)
        {
            s_rx_ok_cnt++;
            s_last_rx_tick = HAL_GetTick();
        }
    }

    vision_start_rx();
}

/**
 * @brief  串口异常恢复，清ORE/FE/NE后重开接收
 * @note   关键变量：s_err_cnt
 */
void Bsp_Vision_ErrorHandler(void)
{
    s_err_cnt++;
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    HAL_UART_AbortReceive(&huart2);
    vision_start_rx();
}

/**
 * @brief  拷出最近一次解析成功的原始帧
 * @param  out 输出结构体，传NULL直接返回
 * @note   关键变量：s_raw_frame保证各字段同帧
 */
void Bsp_Vision_Get(VisionFrame_t *out)
{
    if (out == NULL)
    {
        return;
    }

    __disable_irq();
    *out = s_raw_frame;
    __enable_irq();
}

/**
 * @brief  取原始帧并按阶段过闸门
 * @param  stage 1=车牌（清light），2=红绿灯（清plate）
 * @param  out   输出结构体，传NULL直接返回
 * @note   关键变量：s_raw_frame
 */
void Bsp_Vision_GetFiltered(uint8_t stage, VisionFrame_t *out)
{
    VisionFrame_t raw;

    if (out == NULL)
    {
        return;
    }

    Bsp_Vision_Get(&raw);
    alg_vision_filter(&raw, stage, out);
}

/**
 * @brief  切本地阶段标记，不发命令
 * @param  stage 1=车牌，2=红绿灯
 * @note   关键变量：g_vision_stage；切完还需 SendCmd 通知视觉端
 */
void Bsp_Vision_SetStage(uint8_t stage)
{
    g_vision_stage = stage;
}

/**
 * @brief  读当前视觉阶段
 * @return 1=车牌，2=红绿灯
 */
uint8_t Bsp_Vision_GetStage(void)
{
    return g_vision_stage;
}

/**
 * @brief  发2字节阶段切换命令 0xAA <cmd>
 * @param  cmd 阶段号，2=红绿灯
 * @note   关键变量：静态 tx_buf；阻塞发送，超时2ms
 */
void Bsp_Vision_SendCmd(uint8_t cmd)
{
    static uint8_t tx_buf[2];
    tx_buf[0] = 0xAAU;
    tx_buf[1] = cmd;
    HAL_UART_Transmit(&huart2, tx_buf, 2U, 2U);
}

/**
 * @brief  一次导出三个统计量，指针可传NULL忽略
 * @param  rx_ok_cnt    解析成功累计次数
 * @param  err_cnt      串口错误恢复累计次数
 * @param  last_rx_tick 最近成功解析的毫秒时间戳
 * @note   关键变量：s_rx_ok_cnt、s_err_cnt、s_last_rx_tick（关中断读取）
 */
void Bsp_Vision_GetStats(uint32_t *rx_ok_cnt, uint32_t *err_cnt, uint32_t *last_rx_tick)
{
    __disable_irq();
    if (rx_ok_cnt != NULL)
    {
        *rx_ok_cnt = s_rx_ok_cnt;
    }
    if (err_cnt != NULL)
    {
        *err_cnt = s_err_cnt;
    }
    if (last_rx_tick != NULL)
    {
        *last_rx_tick = s_last_rx_tick;
    }
    __enable_irq();
}
