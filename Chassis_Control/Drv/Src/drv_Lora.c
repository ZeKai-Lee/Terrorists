#include "drv_Lora.h"
#include "main.h"
#include "usart.h"
#include <string.h>

#define LORA_RX_BUF_SIZE    32U
#define LORA_FRAME_HEADER   0xAAU

/* 摇杆中位死区，滤除回中后 1~4 LSB 抖动 */
#define LORA_JOY_DEADBAND   0.08f

/* LoRa 模式脚: PC13=M1, PC14=M0, 均拉低进入透明传输 */
#define LORA_MODE_PORT      GPIOC
#define LORA_M1_PIN         GPIO_PIN_13
#define LORA_M0_PIN         GPIO_PIN_14

Lora_State_t g_lora;

static uint8_t s_dma_buf[LORA_RX_BUF_SIZE];
static uint8_t s_proc_buf[LORA_RX_BUF_SIZE];
static volatile uint16_t s_proc_len = 0U;
static volatile uint8_t s_rx_ready = 0U;
static uint8_t s_has_received = 0U;

static float Lora_Joy_Deadzone(float v)
{
    float mag = (v >= 0.0f) ? v : -v;

    if (mag <= LORA_JOY_DEADBAND)
    {
        return 0.0f;
    }

    mag = (mag - LORA_JOY_DEADBAND) / (1.0f - LORA_JOY_DEADBAND);
    return (v >= 0.0f) ? mag : -mag;
}

static void Lora_Start_Rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_buf, LORA_RX_BUF_SIZE);
    if (huart1.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

/* 搜索缓冲中最后一帧帧头 0xAA 且异或校验通过的 8 字节帧 */
static uint8_t Lora_Find_Latest_Valid_Frame(const uint8_t *buf, uint16_t len, uint8_t out[LORA_FRAME_LEN])
{
    uint8_t found = 0U;

    if (buf == NULL || len < LORA_FRAME_LEN)
    {
        return 0U;
    }

    for (uint16_t i = 0U; i <= (uint16_t)(len - LORA_FRAME_LEN); i++)
    {
        if (buf[i] != LORA_FRAME_HEADER)
        {
            continue;
        }

        uint8_t xor_sum = 0U;
        for (uint8_t k = 0U; k < (LORA_FRAME_LEN - 1U); k++)
        {
            xor_sum ^= buf[i + k];
        }

        if (xor_sum == buf[i + (LORA_FRAME_LEN - 1U)])
        {
            memcpy(out, &buf[i], LORA_FRAME_LEN);
            found = 1U;
            i = (uint16_t)(i + (LORA_FRAME_LEN - 1U));
        }
    }

    return found;
}

void Drv_Lora_Init(void)
{
    memset(&g_lora, 0, sizeof(g_lora));

    s_proc_len = 0U;
    s_rx_ready = 0U;
    s_has_received = 0U;

    HAL_GPIO_WritePin(LORA_MODE_PORT, LORA_M0_PIN | LORA_M1_PIN, GPIO_PIN_RESET);
    Lora_Start_Rx();
}

void Drv_Lora_Process(void)
{
    g_lora.key_pressed_edge = 0U;

    if (s_rx_ready == 1U)
    {
        uint8_t local_buf[LORA_RX_BUF_SIZE];
        uint16_t local_len;
        uint8_t frame[LORA_FRAME_LEN];

        __disable_irq();
        local_len = s_proc_len;
        if (local_len > LORA_RX_BUF_SIZE)
        {
            local_len = LORA_RX_BUF_SIZE;
        }
        memcpy(local_buf, s_proc_buf, local_len);
        s_rx_ready = 0U;
        s_proc_len = 0U;
        __enable_irq();

        if (Lora_Find_Latest_Valid_Frame(local_buf, local_len, frame) != 0U)
        {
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

            g_lora.vx_norm = Lora_Joy_Deadzone(vx);
            g_lora.vy_norm = Lora_Joy_Deadzone(vy);

            g_lora.key_pressed_edge = (uint8_t)(frame[1] & (uint8_t)(~g_lora.prev_key_bits));
            g_lora.prev_key_bits = frame[1];
            g_lora.key_bits = frame[1];
            g_lora.key_seen_mask |= frame[1];

            g_lora.seq = frame[2];
            g_lora.last_rx_tick = HAL_GetTick();
            g_lora.rx_ok_cnt++;
            s_has_received = 1U;
        }
    }

    /* 300ms 掉线看门狗 */
    if (s_has_received == 1U && (HAL_GetTick() - g_lora.last_rx_tick) <= LORA_TIMEOUT_MS)
    {
        g_lora.online = 1U;
    }
    else
    {
        g_lora.online = 0U;
        g_lora.vx_norm = 0.0f;
        g_lora.vy_norm = 0.0f;
        g_lora.key_bits = 0U;
        g_lora.prev_key_bits = 0U;
        g_lora.key_pressed_edge = 0U;
    }
}

uint8_t Drv_Lora_Is_Online(void)
{
    return g_lora.online;
}

void Drv_Lora_Get_Chassis_Speed(float max_speed, float *vx, float *vy)
{
    if (vx == NULL || vy == NULL)
    {
        return;
    }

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

uint8_t Drv_Lora_Get_KeyPressedEdge(uint8_t mask)
{
    return ((g_lora.online == 1U) && ((g_lora.key_pressed_edge & mask) != 0U)) ? 1U : 0U;
}

void Drv_Lora_RxEventHandler(uint16_t size)
{
    if (size >= LORA_FRAME_LEN && size <= LORA_RX_BUF_SIZE)
    {
        memcpy(s_proc_buf, s_dma_buf, size);
        s_proc_len = size;
        s_rx_ready = 1U;
    }

    Lora_Start_Rx();
}

void Drv_Lora_ErrorHandler(void)
{
    g_lora.err_cnt++;
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    HAL_UART_AbortReceive(&huart1);
    Lora_Start_Rx();
}
