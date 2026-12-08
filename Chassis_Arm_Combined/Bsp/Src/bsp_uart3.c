#include "bsp_uart3.h"
#include "usart.h"
#include <string.h>

static uint8_t s_rx_dma_buf[BSP_UART3_RX_BUF_SIZE];    // DMA 直接写入的接收缓冲
static uint8_t s_rx_copy_buf[BSP_UART3_RX_BUF_SIZE];   // 中断里拷出的帧副本，供主循环安全读取
static uint8_t s_tx_dma_buf[BSP_UART3_TX_BUF_SIZE];    // DMA 发送缓冲，必须活到发送结束

static volatile uint16_t s_rx_len = 0U;                // 当前待取帧的有效字节数
static volatile uint8_t s_rx_ready = 0U;               // 1=有新帧待取，0=无

/**
 * @brief  启动 USART3 的 IDLE+DMA 接收，并屏蔽半传输中断
 * @note   关键变量：s_rx_dma_buf、huart3.hdmarx
 */
static void bsp_uart3_start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma_buf, BSP_UART3_RX_BUF_SIZE);
    if (huart3.hdmarx != NULL)
    {
        /* 屏蔽半传输中断，仅在 IDLE 或满缓冲时触发 */
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }
}

/**
 * @brief  清收发状态并首次启动接收
 * @note   关键变量：s_rx_len、s_rx_ready、s_rx_dma_buf
 */
void BSP_UART3_Init(void)
{
    s_rx_len = 0U;
    s_rx_ready = 0U;
    bsp_uart3_start_rx();
}

/**
 * @brief  查询发送通道是否空闲
 * @return 1=空闲（gState==READY）可直接发；0=忙
 */
uint8_t BSP_UART3_IsTxReady(void)
{
    return (huart3.gState == HAL_UART_STATE_READY) ? 1U : 0U;
}

/**
 * @brief  发送前校验，通过则把数据拷进 DMA 发送缓冲
 * @param  data  待发送数据首地址
 * @param  len   字节数，须不大于 BSP_UART3_TX_BUF_SIZE
 * @return 1=可发送；0=指针/长度非法或通道忙
 * @note   关键变量：s_tx_dma_buf、huart3.gState
 */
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

/**
 * @brief  DMA 非阻塞发送，调用后立即返回
 * @param  data  待发送数据首地址，本函数会先拷贝，可用栈缓冲
 * @param  len   字节数
 * @return 1=已启动；0=参数非法或通道忙
 * @note   关键变量：s_tx_dma_buf、huart3.gState
 */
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

/**
 * @brief  阻塞发送，等待上限 10ms
 * @param  data  待发送数据首地址
 * @param  len   字节数
 * @return 1=发送完成；0=参数非法、通道忙或超时
 * @note   关键变量：s_tx_dma_buf；APP_SERVO_USE_DMA_TX=0 时走这条路径
 */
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

/**
 * @brief  取走中断拷出的最新一帧，取后清空（关中断临界区）
 * @param  out_buf  输出缓冲
 * @param  max_len  缓冲可容纳的字节数
 * @return 实际拷贝的字节数；0=当前无新帧
 * @note   关键变量：s_rx_copy_buf、s_rx_len、s_rx_ready
 */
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

/**
 * @brief  毫秒时间戳，供驱动给回传帧打点
 * @return HAL_GetTick() 的当前计数，单位 ms
 */
uint32_t BSP_UART3_GetTick(void)
{
    return HAL_GetTick();
}

/**
 * @brief  IDLE 或收满回调：把 DMA 缓冲拷进副本，并重开接收
 * @param  size  本次收到的字节数
 * @note   关键变量：s_rx_dma_buf、s_rx_copy_buf、s_rx_len、s_rx_ready
 * @note   单槽覆盖：一次只留最新一帧，10ms 内来多帧时后帧盖前帧
 */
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

/**
 * @brief  串口异常恢复：清 ORE/FE/NE 标志并重启接收
 * @note   关键变量：s_rx_dma_buf
 */
void BSP_UART3_ErrorHandler(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    HAL_UART_AbortReceive(&huart3);
    bsp_uart3_start_rx();
}
