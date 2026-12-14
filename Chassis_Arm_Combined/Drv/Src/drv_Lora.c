#include "drv_Lora.h"
#include "main.h"
#include "usart.h"
#include <string.h>

#define LORA_RX_BUF_SIZE    32U
#define LORA_FRAME_HEADER   0xAAU
#define LORA_JOY_DEADBAND   0.08f   /* 摇杆中位死区 */

/* PC13=M1, PC14=M0，均拉低进透传 */
#define LORA_MODE_PORT      GPIOC
#define LORA_M1_PIN         GPIO_PIN_13
#define LORA_M0_PIN         GPIO_PIN_14

Lora_State_t g_lora;

static uint8_t dma_buf[LORA_RX_BUF_SIZE];
static uint8_t proc_buf[LORA_RX_BUF_SIZE];
static volatile uint16_t proc_len = 0U;
static volatile uint8_t rx_ready = 0U;
static uint8_t has_rx = 0U;

static float joy_deadzone(float v)
{
    float mag = v;

    if (mag < 0.0f) {
        mag = -mag;
    }
    if (mag <= LORA_JOY_DEADBAND) {
        return 0.0f;
    }
    mag = (mag - LORA_JOY_DEADBAND) / (1.0f - LORA_JOY_DEADBAND);
    if (v < 0.0f) {
        return -mag;
    }
    return mag;
}

static void start_rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, LORA_RX_BUF_SIZE);
    if (huart1.hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

static uint8_t frame_ok(const uint8_t *f)
{
    uint8_t xor_sum = 0U;

    if (f[0] != LORA_FRAME_HEADER) {
        return 0U;
    }
    for (uint8_t k = 0U; k < (LORA_FRAME_LEN - 1U); k++) {
        xor_sum ^= f[k];
    }
    if (xor_sum == f[LORA_FRAME_LEN - 1U]) {
        return 1U;
    }
    return 0U;
}

/* 优先按 8 字节整帧槽位查找最新有效帧，防止载荷里的 0xAA 误同步 */
static uint8_t find_frame(const uint8_t *buf, uint16_t len, uint8_t out[LORA_FRAME_LEN])
{
    uint8_t found = 0U;

    if (buf == NULL || len < LORA_FRAME_LEN) {
        return 0U;
    }

    if ((len % LORA_FRAME_LEN) == 0U && buf[0] == LORA_FRAME_HEADER) {
        for (uint16_t i = 0U; i < len; i = (uint16_t)(i + LORA_FRAME_LEN)) {
            if (frame_ok(&buf[i]) != 0U) {
                memcpy(out, &buf[i], LORA_FRAME_LEN);
                found = 1U;
            }
        }
        if (found != 0U) {
            return 1U;
        }
    }

    for (uint16_t i = 0U; i <= (uint16_t)(len - LORA_FRAME_LEN); i++) {
        if (frame_ok(&buf[i]) != 0U) {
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
    g_lora.joy_rx = 128U;
    g_lora.joy_ry = 128U;
    proc_len = 0U;
    rx_ready = 0U;
    has_rx = 0U;

    HAL_GPIO_WritePin(LORA_MODE_PORT, LORA_M0_PIN | LORA_M1_PIN, GPIO_PIN_RESET);
    start_rx();
}

void Drv_Lora_Process(void)
{
    if (rx_ready == 1U) {
        uint8_t local_buf[LORA_RX_BUF_SIZE];
        uint16_t local_len;
        uint8_t frame[LORA_FRAME_LEN];

        __disable_irq();
        local_len = proc_len;
        if (local_len > LORA_RX_BUF_SIZE) {
            local_len = LORA_RX_BUF_SIZE;
        }
        memcpy(local_buf, proc_buf, local_len);
        rx_ready = 0U;
        proc_len = 0U;
        __enable_irq();

        if (find_frame(local_buf, local_len, frame) != 0U) {
            float vx = (float)(128 - (int16_t)frame[3]) / 127.0f;
            float vy = (float)((int16_t)frame[4] - 128) / 127.0f;

            if (vx > 1.0f) {
                vx = 1.0f;
            } else if (vx < -1.0f) {
                vx = -1.0f;
            }
            if (vy > 1.0f) {
                vy = 1.0f;
            } else if (vy < -1.0f) {
                vy = -1.0f;
            }

            g_lora.vx_norm = joy_deadzone(vx);
            g_lora.vy_norm = joy_deadzone(vy);
            g_lora.key_bits = frame[1];
            g_lora.joy_rx = frame[5];
            g_lora.joy_ry = frame[6];
            g_lora.last_rx_tick = HAL_GetTick();
            has_rx = 1U;
        }
    }

    if (has_rx == 1U && (HAL_GetTick() - g_lora.last_rx_tick) <= LORA_TIMEOUT_MS) {
        g_lora.online = 1U;
    } else {
        g_lora.online = 0U;
        g_lora.vx_norm = 0.0f;
        g_lora.vy_norm = 0.0f;
        g_lora.key_bits = 0U;
        g_lora.joy_rx = 128U;
        g_lora.joy_ry = 128U;
    }
}

uint8_t Drv_Lora_Is_Online(void)
{
    return g_lora.online;
}

uint8_t Drv_Lora_Get_KeyBits(void)
{
    if (g_lora.online == 1U) {
        return g_lora.key_bits;
    }
    return 0U;
}

void Drv_Lora_Get_Chassis_Speed(float max_speed, float *vx, float *vy)
{
    if (vx == NULL || vy == NULL) {
        return;
    }
    if (g_lora.online == 1U) {
        *vx = g_lora.vx_norm * max_speed;
        *vy = g_lora.vy_norm * max_speed;
    } else {
        *vx = 0.0f;
        *vy = 0.0f;
    }
}

void Drv_Lora_Get_Arm_Input(uint8_t *key_bits, uint8_t *joy_rx, uint8_t *joy_ry)
{
    if (g_lora.online == 1U) {
        if (key_bits != NULL) {
            *key_bits = g_lora.key_bits;
        }
        if (joy_rx != NULL) {
            *joy_rx = g_lora.joy_rx;
        }
        if (joy_ry != NULL) {
            *joy_ry = g_lora.joy_ry;
        }
    } else {
        if (key_bits != NULL) {
            *key_bits = 0U;
        }
        if (joy_rx != NULL) {
            *joy_rx = 128U;
        }
        if (joy_ry != NULL) {
            *joy_ry = 128U;
        }
    }
}

void Drv_Lora_RxEventHandler(uint16_t size)
{
    if (size >= LORA_FRAME_LEN && size <= LORA_RX_BUF_SIZE) {
        memcpy(proc_buf, dma_buf, size);
        proc_len = size;
        rx_ready = 1U;
    }
    start_rx();
}

void Drv_Lora_ErrorHandler(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    HAL_UART_AbortReceive(&huart1);
    start_rx();
}
