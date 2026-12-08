#ifndef CHASSIS_ARM_COMBINED_APP_CONFIG_H
#define CHASSIS_ARM_COMBINED_APP_CONFIG_H

#include <stdint.h>

/* 整车总控配置：启动模式、速度上限、机械臂参数、LoRa 按键映射及视觉开关 */

/* 系统运行模式 */
typedef enum {
    ROBOT_MODE_MANUAL = 0U,      /* 手动模式：LoRa 同时控制底盘与机械臂 */
    ROBOT_MODE_AUTO_MISSION,     /* 自动模式：全流程循迹 + 终点自动张爪 */
    ROBOT_MODE_TRACK_DEBUG       /* 调试模式：分阶段循迹测试app_track_debug.h */
} Robot_Mode_e;

#define APP_ROBOT_DEFAULT_MODE              ROBOT_MODE_MANUAL   /* 上电默认模式 */
#define APP_AUTO_START_DELAY_TICKS          150U                /* 自动发车前延时 1.5s，10ms/拍 */

/* 底盘速度与极性配置 */
#define APP_CHASSIS_MANUAL_SPIN_RPM         80.0f               /* 手动原地旋转速度，单位 RPM，正值左转 */
#define APP_CHASSIS_MANUAL_VX_SIGN          (1.0f)              /* 手动前后摇杆极性 */
#define APP_CHASSIS_MANUAL_VY_SIGN          (-1.0f)             /* 手动左右摇杆极性 */

/* 机械臂参数，USART3 115200bps 总线舵机 */
#define APP_SERVO_USE_DMA_TX                1U                  /* 1U=DMA 非阻塞发送，0U=阻塞轮询 */
#define APP_ARM_SERVO_COUNT                 4U                  /* 自由度数，ID 1~4 */
#define APP_ARM_POS_MIN                     500U                /* 脉宽下限，单位 us */
#define APP_ARM_POS_MAX                     2500U               /* 脉宽上限，单位 us */
#define APP_ARM_INIT_TIME_MS                1000U               /* 上电回中时间，单位 ms */
#define APP_ARM_MANUAL_STEP_P               4U                  /* 底座按键与摇杆快档，每 10ms 脉宽步进 */
#define APP_ARM_MANUAL_STEP_SLOW            2U                  /* 摇杆慢档（小幅推杆），每 10ms 脉宽步进 */
#define APP_ARM_CLAW_STEP_P                 7U                  /* 夹爪按键步进，保持原手感 */
#define APP_ARM_JOY_SLOW_DEV                65U                 /* 摇杆偏离中位超过该值进快档 */
#define APP_ARM_JOY_LOW_THRESH              88U                 /* 右摇杆负向阈值，中位 128 */
#define APP_ARM_JOY_HIGH_THRESH             168U                /* 右摇杆正向阈值 */

/* 上电回中脉宽: ID1 底座, ID2 肩部, ID3 肘部, ID4 夹爪 */
#define APP_ARM_HOME_POS_1                  1500U
#define APP_ARM_HOME_POS_2                  1500U
#define APP_ARM_HOME_POS_3                  1500U
#define APP_ARM_HOME_POS_4                  1500U

/* #7 按键预设目标姿态，1500ms 到达 */
#define APP_ARM_PRESET_POS_1                1500U
#define APP_ARM_PRESET_POS_2                1948U
#define APP_ARM_PRESET_POS_3                500U
#define APP_ARM_PRESET_POS_4                1668U
#define APP_ARM_PRESET_TIME_MS              1500U

/* 自动模式终点与抓放夹爪脉宽 */
#define APP_ARM_CLAW_OPEN_PWM               2000U
#define APP_ARM_CLAW_OPEN_TIME_MS           500U
#define APP_ARM_CLAW_CLOSE_PWM              1000U
#define APP_ARM_CLAW_CLOSE_TIME_MS          500U

#define APP_AUTO_FINISH_ALLOW_MANUAL_ARM    0U                  /* 1U=自动终点后允许手动接管机械臂 */

/* LoRa 按键位映射，对应 frame[1]:
 *   #1 bit2 0x04 PB9  -> 底盘左转    #5 bit4 0x10 PB12 -> 1号舵机右转
 *   #2 bit7 0x80 PC13 -> 底盘右转    #6 bit1 0x02 PB1  -> 1号舵机左转
 *   #3 bit5 0x20 PB13 -> 夹爪张开    #7 bit6 0x40 PB8  -> 机械臂预设姿态
 *   #4 bit0 0x01 PB0  -> 夹爪闭合    #8 bit3 0x08 PC14 -> 手自动切换
 *   左摇杆控制底盘 vx/vy，右摇杆控制 2号肩部与 3号肘部
 */
#define APP_LORA_MODE_TOGGLE_KEY_MASK       0x08U   /* #8 bit3: 手自动切换 */
#define APP_MODE_TOGGLE_COOLDOWN_TICKS      25U     /* 切换防抖冷却 250ms */
#define APP_LORA_SPIN_CCW_KEY_MASK          0x04U   /* #1 bit2: 底盘逆时针左转 */
#define APP_LORA_SPIN_CW_KEY_MASK           0x80U   /* #2 bit7: 底盘顺时针右转 */
#define APP_LORA_ARM_CLAW_OPEN_KEY_MASK     0x20U   /* #3 bit5: 夹爪张开 */
#define APP_LORA_ARM_CLAW_CLOSE_KEY_MASK    0x01U   /* #4 bit0: 夹爪闭合 */
#define APP_LORA_ARM_BASE_LEFT_KEY_MASK     0x02U   /* #6 bit1: 1号舵机左转 */
#define APP_LORA_ARM_BASE_RIGHT_KEY_MASK    0x10U   /* #5 bit4: 1号舵机右转 */
#define APP_LORA_HOME_ARM_KEY_MASK          0x40U   /* #7 bit6: 预设姿态 */

/* 视觉模块开关，USART2 115200bps */
#define APP_VISION_SEND_BOOT_BANNER         1U      /* 1U=上电发送启动就绪字符串 */
#define APP_VISION_ENABLE_AUTO_HOOKS        0U      /* 0U=仅解析观测，1U=启用视觉联动 */

#endif /* CHASSIS_ARM_COMBINED_APP_CONFIG_H */
