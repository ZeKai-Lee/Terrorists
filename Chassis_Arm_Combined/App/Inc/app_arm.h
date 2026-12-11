#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>
#include "app_config.h"

void app_arm_init(void);
void app_arm_task(uint8_t keyBits, uint8_t rx, uint8_t ry);
void app_arm_tick(void);

void app_arm_preset(uint16_t tMs);
void app_arm_preset_hold_claw(uint16_t tMs);
void app_arm_open_claw(uint16_t pwm, uint16_t tMs);

#endif
