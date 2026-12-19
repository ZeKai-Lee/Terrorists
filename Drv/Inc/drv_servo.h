#ifndef DRV_SERVO_H
#define DRV_SERVO_H

#include <stdint.h>

/** @brief 经 USART3 阻塞下发四舵机同步指令帧，成功返回 1 */
uint8_t drv_servo_send_sync(const uint16_t p[4], uint16_t t_ms);

#endif
