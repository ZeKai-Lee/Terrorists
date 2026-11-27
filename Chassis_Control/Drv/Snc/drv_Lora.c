#include "drv_lora.h"
#include "main.h"
#include "usart.h"
#include <string.h>

#define LORA_RX_BUF_SIZE    16U
#define LORA_FRAME_HEADER   0xAAU

/* 按主控原理图定义 LoRa 模式引脚：PC13=M1, PC14=M0（均拉低进入透明传输） */
#define LORA_MODE_PORT      GPIOC
#define LORA_M1_PIN         GPIO_PIN_13
#define LORA_M0_PIN         GPIO_PIN_14

Lora_State_t g_lora;

static uint8_t s_dma_buf[LORA_RX_BUF_SIZE];
static uint8_t s_proc_buf[LORA_FRAME_LEN];
static volatile uint8_t s_rx_ready = 0;
static uint8_t s_has_received = 0;

/**
 * @brief 启动 USART1 DMA ReceiveToIdle 并关闭半传输中断
 * @note  必须关闭 DMA_IT_HT：缓冲区为 16 字节，收到 8 字节时恰好触发半传输中断
 */
static void Lora_Start_Rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_buf, LORA_RX_BUF_SIZE);
    if (huart1.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

/**
 * @brief 初始化 LoRa 透明传输模式并开启 DMA 接收
 */
void Drv_Lora_Init(void)
{
    memset(&g_lora, 0, sizeof(g_lora));
    s_rx_ready = 0;
    s_has_received = 0;

    /* 拉低 M0/M1 进入透明传输模式 */
    HAL_GPIO_WritePin(LORA_MODE_PORT, LORA_M0_PIN | LORA_M1_PIN, GPIO_PIN_RESET);

    Lora_Start_Rx();
}

/**
 * @brief 在 10ms 主循环中调用：解析新帧并刷新 300ms 掉线看门狗
 */
void Drv_Lora_Process(void)
{
    if (s_rx_ready == 1U)
    {
        uint8_t frame[LORA_FRAME_LEN];

        /* 拷贝出本地帧后再清标志，避免处理期间被新中断覆盖 */
        memcpy(frame, s_proc_buf, LORA_FRAME_LEN);
        s_rx_ready = 0;

        /* 1. 校验帧头与异或和 */
        if (frame[0] == LORA_FRAME_HEADER)
        {
            uint8_t xor_sum = 0;
            for (uint8_t i = 0; i < (LORA_FRAME_LEN - 1U); i++)
            {
                xor_sum ^= frame[i];
            }

            if (xor_sum == frame[7])
            {
                /* 2. 极性转换：frame[3] 上推变小 -> 向前为正；frame[4] 左推变大 -> 向左为正 */
                float vx = (float)(128 - (int16_t)frame[3]) / 127.0f;
                float vy = (float)((int16_t)frame[4] - 128) / 127.0f;

                if (vx > 1.0f)
                {
                    vx = 1.0f;
                }
                else if (vx < -1.0f)
                {
                    vx = -1.0f;
                }

                if (vy > 1.0f)
                {
                    vy = 1.0f;
                }
                else if (vy < -1.0f)
                {
                    vy = -1.0f;
                }

                g_lora.vx_norm = vx;
                g_lora.vy_norm = vy;
                g_lora.seq = frame[2];
                g_lora.last_rx_tick = HAL_GetTick();
                g_lora.rx_ok_cnt++;
                s_has_received = 1;
            }
        }
    }

    /* 3. 300ms 掉线看门狗：未收过包或超时一律清零输出 */
    if (s_has_received == 1U && (HAL_GetTick() - g_lora.last_rx_tick) <= LORA_TIMEOUT_MS)
    {
        g_lora.online = 1;
    }
    else
    {
        g_lora.online = 0;
        g_lora.vx_norm = 0.0f;
        g_lora.vy_norm = 0.0f;
    }
}

uint8_t Drv_Lora_Is_Online(void)
{
    return g_lora.online;
}

void Drv_Lora_Get_Chassis_Speed(float max_speed, float *vx, float *vy)
{
    if (g_lora.online == 1U)
    {
        *vx = g_lora.vx_norm * max_speed;
        *vy = g_lora.vy_norm * max_speed;
    }
    else
    {
        *vx = 0.0f;
        *vy = 0.0f;
    }
}

/**
 * @brief UART 空闲中断回调：仅拷贝 8 字节有效长度帧并立刻重装 DMA
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        if (Size == LORA_FRAME_LEN)
        {
            memcpy(s_proc_buf, s_dma_buf, LORA_FRAME_LEN);
            s_rx_ready = 1;
        }
        Lora_Start_Rx();
    }
}

/**
 * @brief UART 错误恢复回调：防止溢出/帧错误导致 DMA 永久停摆
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_lora.err_cnt++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_AbortReceive(huart);
        Lora_Start_Rx();
    }
}