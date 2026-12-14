#include "drv_servo.h"
#include "usart.h"
#include "app_config.h"

#define SERVO_TIME_MAX  9999U

static char tx_buf[128];
static uint16_t tx_len;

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
        tx_buf[tx_len + (uint16_t)i] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    tx_len += digits;
}

uint8_t drv_servo_send_sync(const uint16_t p[4], uint16_t t_ms)
{
    static const char hdr[] = "{G0000";

    t_ms = clamp_u16(t_ms, 0U, SERVO_TIME_MAX);
    tx_len = 0U;
    for (uint8_t i = 0U; hdr[i] != '\0'; i++) {
        tx_buf[tx_len++] = hdr[i];
    }

    for (uint8_t k = 0U; k < ARM_NUM; k++) {
        uint16_t pwm = clamp_u16(p[k], POS_MIN, POS_MAX);
        tx_buf[tx_len++] = '#';
        put_dec((uint16_t)(k + 1U), 3U);
        tx_buf[tx_len++] = 'P';
        put_dec(pwm, 4U);
        tx_buf[tx_len++] = 'T';
        put_dec(t_ms, 4U);
        tx_buf[tx_len++] = '!';
    }

    tx_buf[tx_len++] = '}';
    if (HAL_UART_Transmit(&huart3, (uint8_t *)tx_buf, tx_len, 10U) == HAL_OK) {
        return 1U;
    }
    return 0U;
}
