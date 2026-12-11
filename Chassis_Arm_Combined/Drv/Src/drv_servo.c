#include "drv_servo.h"
#include "usart.h"
#include "app_config.h"

#define SERVO_TIME_MAX  9999U

static char txBuf[128];
static uint16_t txLen;

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static void put_dec(uint16_t v, uint8_t digits)
{
    for (int8_t i = (int8_t)digits - 1; i >= 0; i--) {
        txBuf[txLen + (uint16_t)i] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    txLen += digits;
}

/**
 * @brief 经 USART3 阻塞下发四舵机同步指令帧 {G0000#001PxxxxTxxxx!...}
 * @param p   四轴目标脉宽（自动限幅在 500~2500）
 * @param tMs 运动时间（ms，0 表示立即跟随）
 * @return 1 表示发送成功，0 表示串口发送失败
 */
uint8_t drv_servo_send_sync(const uint16_t p[4], uint16_t tMs)
{
    static const char hdr[] = "{G0000";

    tMs = clamp_u16(tMs, 0U, SERVO_TIME_MAX);
    txLen = 0U;
    for (uint8_t i = 0U; hdr[i] != '\0'; i++) {
        txBuf[txLen++] = hdr[i];
    }

    for (uint8_t k = 0U; k < ARM_NUM; k++) {
        uint16_t pwm = clamp_u16(p[k], POS_MIN, POS_MAX);
        txBuf[txLen++] = '#';
        put_dec((uint16_t)(k + 1U), 3U);
        txBuf[txLen++] = 'P';
        put_dec(pwm, 4U);
        txBuf[txLen++] = 'T';
        put_dec(tMs, 4U);
        txBuf[txLen++] = '!';
    }

    txBuf[txLen++] = '}';
    if (HAL_UART_Transmit(&huart3, (uint8_t *)txBuf, txLen, 10U) == HAL_OK) {
        return 1U;
    }
    return 0U;
}
