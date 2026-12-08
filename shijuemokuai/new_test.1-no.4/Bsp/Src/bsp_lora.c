#include "bsp_lora.h"
#include "usart.h"
#include "main.h"

static uint8_t rx_byte;
static uint8_t frame_cnt;
static uint8_t frame_buf[LORA_FRAME_LEN];
static uint8_t key_bits;
static uint8_t joy_x;
static uint8_t joy_y;
//初始化,开启串口中断接收
void bsp_lora_init(void)
{
    frame_cnt = 0;
    key_bits  = 0;
    joy_x     = 128;
    joy_y     = 128;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}
//收到一字节就进入中断回调
void bsp_lora_on_rx(void)
{
    uint8_t b = rx_byte;
    uint8_t i;
    uint8_t x = 0;

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

    if (frame_cnt == 0 && b != 0xAA) {
        return;
    }

    frame_buf[frame_cnt++] = b;

    if (frame_cnt < LORA_FRAME_LEN) {
        return;
    }

    frame_cnt = 0;

    for (i = 0; i < 7; i++) {
        x ^= frame_buf[i];
    }

    if (x != frame_buf[7]) {
        return;
    }

    key_bits = frame_buf[1];
    joy_x = frame_buf[5];
    joy_y = frame_buf[6];
}
//返回八个按键的0/1,从而计算P值驱动舵机
uint8_t bsp_lora_get_key(void)
{
    return key_bits;
}
uint8_t bsp_lora_get_joyx(void)
{
    return joy_x;
}
uint8_t bsp_lora_get_joyy(void)
{
    return joy_y;
}