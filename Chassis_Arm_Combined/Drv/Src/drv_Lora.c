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

/**
 * @brief  摇杆归一化值过死区，再线性拉伸回 0~1
 * @param  v  -1~1 的原始归一化值
 * @return 过死区后的值，死区内为 0
 * @note   关键变量：LORA_JOY_DEADBAND(0.08)
 */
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

/**
 * @brief  启动 USART1 的 IDLE+DMA 接收，并屏蔽半传输中断
 * @note   关键变量：s_dma_buf、huart1.hdmarx
 */
static void Lora_Start_Rx(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_buf, LORA_RX_BUF_SIZE);
    if (huart1.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

/* 搜索缓冲中最后一帧帧头 0xAA 且异或校验通过的 8 字节帧 */
/**
 * @brief  滑窗搜索缓冲中最后一帧帧头 0xAA 且异或校验通过的 8 字节帧
 * @param  buf  待搜索缓冲
 * @param  len  缓冲有效长度
 * @param  out  输出帧，长度 LORA_FRAME_LEN
 * @return 1=找到，0=无有效帧
 * @note   关键变量：LORA_FRAME_HEADER、LORA_FRAME_LEN；取"最后一帧"以丢弃积压旧帧
 */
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

/**
 * @brief  清状态、拉低 M0/M1 进入透明传输、启动接收
 * @note   关键变量：g_lora、s_proc_len、s_rx_ready、s_has_received
 * @note   M0/M1 均拉低为透明传输模式（PC13/PC14）
 */
void Drv_Lora_Init(void)
{
    memset(&g_lora, 0, sizeof(g_lora));
    g_lora.joy_rx_raw = 128U;
    g_lora.joy_ry_raw = 128U;

    s_proc_len = 0U;
    s_rx_ready = 0U;
    s_has_received = 0U;

    HAL_GPIO_WritePin(LORA_MODE_PORT, LORA_M0_PIN | LORA_M1_PIN, GPIO_PIN_RESET);
    Lora_Start_Rx();
}

/**
 * @brief  10ms 调用：取走积压帧解析出摇杆/按键，并跑 300ms 掉线看门狗
 * @note   关键变量：g_lora、s_proc_buf、s_proc_len、s_rx_ready、s_has_received
 * @note   掉线时把速度、按键、摇杆全部复位到中位，保证不会带病输出
 */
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
            g_lora.joy_rx_raw = frame[5];
            g_lora.joy_ry_raw = frame[6];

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
        g_lora.joy_rx_raw = 128U;
        g_lora.joy_ry_raw = 128U;
    }
}

/**
 * @brief  查询链路是否在线
 * @return 1=在线（300ms 内收到过有效帧），0=掉线
 * @note   关键变量：g_lora.online
 */
uint8_t Drv_Lora_Is_Online(void)
{
    return g_lora.online;
}

/**
 * @brief  输出底盘速度指令，归一化值乘以 max_speed
 * @param  max_speed  速度上限
 * @param  vx         输出：纵向速度
 * @param  vy         输出：横向速度
 * @note   关键变量：g_lora.vx_norm、g_lora.vy_norm；掉线时输出 0
 */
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

/**
 * @brief  输出机械臂按键位与两路摇杆原始值
 * @param  key_bits  输出：按键位图，可传 NULL
 * @param  joy_rx    输出：右摇杆 X 原始值，可传 NULL
 * @param  joy_ry    输出：右摇杆 Y 原始值，可传 NULL
 * @note   关键变量：g_lora.key_bits / joy_rx_raw / joy_ry_raw；掉线时给 0 和 128
 */
void Drv_Lora_Get_Arm_Input(uint8_t *key_bits, uint8_t *joy_rx, uint8_t *joy_ry)
{
    if (g_lora.online == 1U)
    {
        if (key_bits != NULL)
        {
            *key_bits = g_lora.key_bits;
        }
        if (joy_rx != NULL)
        {
            *joy_rx = g_lora.joy_rx_raw;
        }
        if (joy_ry != NULL)
        {
            *joy_ry = g_lora.joy_ry_raw;
        }
    }
    else
    {
        if (key_bits != NULL)
        {
            *key_bits = 0U;
        }
        if (joy_rx != NULL)
        {
            *joy_rx = 128U;
        }
        if (joy_ry != NULL)
        {
            *joy_ry = 128U;
        }
    }
}

/**
 * @brief  查询指定按键位本拍是否有上升沿
 * @param  mask  按键掩码，可多位相或
 * @return 1=有上升沿，0=无
 * @note   关键变量：g_lora.key_pressed_edge（每次 Process 开头清零，故只在单拍有效）
 */
uint8_t Drv_Lora_Get_KeyPressedEdge(uint8_t mask)
{
    return ((g_lora.online == 1U) && ((g_lora.key_pressed_edge & mask) != 0U)) ? 1U : 0U;
}

/**
 * @brief  收帧回调：长度够则拷进处理缓冲并置就绪，随后无条件重开接收
 * @param  size  本次收到的字节数
 * @note   关键变量：s_dma_buf、s_proc_buf、s_proc_len、s_rx_ready
 * @note   单槽覆盖，一次只保留最新一段数据
 */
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

/**
 * @brief  串口异常恢复：错误计数加一，清 ORE/FE/NE 后重开接收
 * @note   关键变量：g_lora.err_cnt
 */
void Drv_Lora_ErrorHandler(void)
{
    g_lora.err_cnt++;
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    HAL_UART_AbortReceive(&huart1);
    Lora_Start_Rx();
}
