#ifndef ARM_APP_CONFIG_H
#define ARM_APP_CONFIG_H

#include <stdint.h>

/* 机械臂总控配置：舵机总线参数、关节限位、预设姿态及 LoRa 按键映射 */

/* 机械臂参数，USART3 115200bps 总线舵机 */
#define APP_SERVO_USE_DMA_TX                1U                  /* 1U=DMA 非阻塞发送，0U=阻塞轮询 */
#define APP_ARM_SERVO_COUNT                 4U                  /* 自由度数，ID 1~4 */
#define APP_ARM_POS_MIN                     500U                /* 脉宽下限，单位 us */
#define APP_ARM_POS_MAX                     2500U               /* 脉宽上限，单位 us */
#define APP_ARM_INIT_TIME_MS                1000U               /* 上电回中时间，单位 ms */
#define APP_ARM_MANUAL_STEP_P               7U                  /* 手动每 10ms 脉宽步进 */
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

/* 抓放夹爪快捷脉宽参数 */
#define APP_ARM_CLAW_OPEN_PWM               2000U
#define APP_ARM_CLAW_OPEN_TIME_MS           500U
#define APP_ARM_CLAW_CLOSE_PWM              1000U
#define APP_ARM_CLAW_CLOSE_TIME_MS          500U

/* 机械臂 LoRa 按键位映射，对应 frame[1]:
 *   #3 bit5 0x20 PB13 -> 夹爪张开    #5 bit4 0x10 PB12 -> 1号舵机右转
 *   #4 bit0 0x01 PB0  -> 夹爪闭合    #6 bit1 0x02 PB1  -> 1号舵机左转
 *   #7 bit6 0x40 PB8  -> 机械臂预设姿态
 *   右摇杆控制 2号肩部与 3号肘部
 */
#define APP_LORA_ARM_CLAW_OPEN_KEY_MASK     0x20U   /* #3 bit5: 夹爪张开 */
#define APP_LORA_ARM_CLAW_CLOSE_KEY_MASK    0x01U   /* #4 bit0: 夹爪闭合 */
#define APP_LORA_ARM_BASE_LEFT_KEY_MASK     0x02U   /* #6 bit1: 1号舵机左转 */
#define APP_LORA_ARM_BASE_RIGHT_KEY_MASK    0x10U   /* #5 bit4: 1号舵机右转 */
#define APP_LORA_HOME_ARM_KEY_MASK          0x40U   /* #7 bit6: 预设姿态 */

#endif /* ARM_APP_CONFIG_H */
