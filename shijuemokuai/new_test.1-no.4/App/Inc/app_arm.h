#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>

/* 上电：四个关节回中位 */
void app_arm_init(void);

/* 每 10ms 调一次，key_bits 的 8 位对应 8 个按键 */
void app_arm_task(uint8_t key_bits,uint8_t rx,uint8_t ry);

#endif