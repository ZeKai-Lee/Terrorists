#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>
#include "app_config.h"

/** @brief 机械臂上电复位 */
void app_arm_init(void);

/** @brief 手动机械臂 10ms 控制：解析遥控按键与右摇杆增量，静止时定时刷新保位 */
void app_arm_task(uint8_t key_bits, uint8_t rx, uint8_t ry);

/** @brief 10ms 定时锁定倒计时，需在主循环每拍调用 */
void app_arm_tick(void);

/** @brief 一键回到 #7 预设姿态（四轴全部动作） */
void app_arm_preset(uint16_t t_ms);

/** @brief 自动阶段三岔口收臂：1~3 号回预设姿态，4 号同步收紧至指定脉宽 */
void app_arm_preset_with_claw(uint16_t claw_pwm, uint16_t t_ms);

/** @brief 自动阶段终点张爪放块，只更新 4 号舵机脉宽 */
void app_arm_open_claw(uint16_t pwm, uint16_t t_ms);

#endif
