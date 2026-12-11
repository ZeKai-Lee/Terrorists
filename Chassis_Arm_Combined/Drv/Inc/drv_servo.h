#ifndef DRV_SERVO_H
#define DRV_SERVO_H

#include <stdint.h>

/* 四舵机同步下发 */
uint8_t drv_servo_send_sync(const uint16_t p[4], uint16_t t_ms);

#endif
