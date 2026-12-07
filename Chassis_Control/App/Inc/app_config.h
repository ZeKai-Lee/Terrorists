#ifndef CHASSIS_APP_CONFIG_H
#define CHASSIS_APP_CONFIG_H

#include <stdint.h>

/* 底盘总控配置：启动模式、速度上限、LoRa 按键映射及视觉开关 */

/* 底盘运行模式 */
typedef enum {
    CHASSIS_MODE_MANUAL = 0U,       /* 手动模式：LoRa 遥控底盘 */
    CHASSIS_MODE_AUTO_MISSION,      /* 自动模式：全流程自主循迹 */
    CHASSIS_MODE_TRACK_DEBUG        /* 调试模式：分阶段循迹测试，见 app_track_debug.h */
} Chassis_Mode_e;

#define APP_CHASSIS_DEFAULT_MODE            CHASSIS_MODE_MANUAL /* 上电默认模式 */
#define APP_AUTO_START_DELAY_TICKS          150U                /* 自动发车前延时 1.5s，10ms/拍 */

/* 底盘手动速度与摇杆极性配置 */
#define APP_CHASSIS_MANUAL_SPIN_RPM         80.0f               /* 手动原地旋转速度，单位 RPM，正值左转 */
#define APP_CHASSIS_MANUAL_VX_SIGN          (1.0f)              /* 手动前后摇杆极性 */
#define APP_CHASSIS_MANUAL_VY_SIGN          (-1.0f)             /* 手动左右摇杆极性 */

/* 底盘 LoRa 按键位映射，对应 frame[1]:
 *   #1 bit2 0x04 PB9  -> 底盘逆时针左转
 *   #2 bit7 0x80 PC13 -> 底盘顺时针右转
 *   #8 bit3 0x08 PC14 -> 手自动切换
 *   左摇杆控制底盘 vx/vy
 */
#define APP_LORA_MODE_TOGGLE_KEY_MASK       0x08U   /* #8 bit3: 手自动切换 */
#define APP_MODE_TOGGLE_COOLDOWN_TICKS      25U     /* 切换防抖冷却 250ms */
#define APP_LORA_SPIN_CCW_KEY_MASK          0x04U   /* #1 bit2: 底盘逆时针左转 */
#define APP_LORA_SPIN_CW_KEY_MASK           0x80U   /* #2 bit7: 底盘顺时针右转 */

/* 视觉模块开关，USART2 115200bps */
#define APP_VISION_SEND_BOOT_BANNER         1U      /* 1U=上电发送启动就绪字符串 */
#define APP_VISION_ENABLE_AUTO_HOOKS        0U      /* 0U=仅解析观测，1U=启用视觉联动 */

#endif /* CHASSIS_APP_CONFIG_H */
