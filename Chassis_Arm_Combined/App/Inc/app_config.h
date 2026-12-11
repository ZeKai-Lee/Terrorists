#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* 系统运行模式 */
typedef enum {
    ROBOT_MODE_MANUAL = 0U,      /* 手动模式：LoRa 同时控制底盘与机械臂 */
    ROBOT_MODE_AUTO_MISSION,     /* 自动模式：全流程循迹 + 终点自动张爪 */
    ROBOT_MODE_TRACK_DEBUG       /* 调试模式：分阶段循迹测试 */
} Robot_Mode_e;

#define ROBOT_DEFAULT_MODE              ROBOT_MODE_MANUAL
#define AUTO_START_DELAY_TICKS          150U                /* 自动发车前延时 1.5s，10ms/拍 */

/* 手动底盘速度与极性 */
#define MANUAL_SPIN_RPM                 80.0f
#define MANUAL_VX_SIGN                  (1.0f)
#define MANUAL_VY_SIGN                  (-1.0f)

/* 机械臂舵机与限位 */
#define ARM_NUM                         4U
#define POS_MIN                         500U
#define POS_MAX                         2500U
#define ARM_POS_1_MIN                   POS_MIN
#define ARM_POS_1_MAX                   POS_MAX
#define ARM_POS_2_MIN                   POS_MIN
#define ARM_POS_2_MAX                   POS_MAX
#define ARM_POS_3_MIN                   500U
#define ARM_POS_3_MAX                   1820U
#define ARM_POS_4_MIN                   1444U
#define ARM_POS_4_MAX                   2500U

#define ARM_INIT_MS                     1000U
#define STEP_P                          7U                  /* 夹爪按键步进 */
#define ARM_STEP_FAST                   4U                  /* 底座与右摇杆快档 */
#define ARM_STEP_SLOW                   2U                  /* 右摇杆微调慢档 */
#define ARM_JOY_SLOW_DEV                65U
#define ARM_JOY_LOW                     88U
#define ARM_JOY_HIGH                    168U

/* 归中姿态与 #7 预设姿态 */
#define ARM_HOME_1                      1500U
#define ARM_HOME_2                      1500U
#define ARM_HOME_3                      1500U
#define ARM_HOME_4                      1500U

#define ARM_PRESET_1                    1500U
#define ARM_PRESET_2                    1948U
#define ARM_PRESET_3                    500U
#define ARM_PRESET_4                    1668U
#define ARM_PRESET_MS                   1500U

/* 自动模式终点张爪 */
#define ARM_CLAW_OPEN_PWM               2000U
#define ARM_CLAW_OPEN_MS                500U
#define AUTO_FINISH_MANUAL_ARM          0U

/* LoRa 按键位映射，对应 frame[1] */
#define LORA_KEY_SPIN_CCW_MASK          0x04U               /* #1 bit2: 底盘左转 */
#define LORA_KEY_SPIN_CW_MASK           0x80U               /* #2 bit7: 底盘右转 */
#define LORA_KEY_CLAW_OPEN              0x20U               /* #3 bit5: 夹爪张开 */
#define LORA_KEY_CLAW_CLOSE             0x01U               /* #4 bit0: 夹爪闭合 */
#define LORA_KEY_BASE_LEFT              0x02U               /* #6 bit1: 底座左转 */
#define LORA_KEY_BASE_RIGHT             0x10U               /* #5 bit4: 底座右转 */
#define LORA_KEY_PRESET                 0x40U               /* #7 bit6: 预设姿态 */
#define LORA_KEY_MODE                   0x08U               /* #8 bit3: 手自动切换 */
#define MODE_COOLDOWN_TICKS             25U                 /* 模式切换防抖冷却 250ms */

/* 视觉开关，USART2 115200bps */
#define VISION_BOOT_BANNER              1U
#define VISION_AUTO_HOOKS               0U

#endif
