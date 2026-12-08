#ifndef DRV_SERVO_H
#define DRV_SERVO_H

#include <stdint.h>

void drv_servo_send_one(uint8_t id, uint16_t p, uint16_t t_ms);
void drv_servo_send_sync(const uint16_t p[4], uint16_t t_ms);
uint16_t drv_servo_angle_to_p(uint16_t angle_deg);

#endif