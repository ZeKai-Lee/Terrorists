#ifndef CHASSIS_ARM_COMBINED_APP_ARM_H
#define CHASSIS_ARM_COMBINED_APP_ARM_H

#include <stdint.h>
#include "app_config.h"

/* 机械臂 4 个关节索引，对应舵机 ID 1~4 */
typedef enum {
    ARM_JOINT_BASE = 0U,        /* ID 1 底座 */
    ARM_JOINT_SHOULDER,         /* ID 2 肩部 */
    ARM_JOINT_ELBOW,            /* ID 3 肘部 */
    ARM_JOINT_GRIPPER,          /* ID 4 夹爪 */
    ARM_JOINT_NUM
} Arm_Joint_e;

/* 动作序列节点 */
typedef struct {
    uint16_t pos[APP_ARM_SERVO_COUNT];  /* 4 路目标脉宽 500~2500 */
    uint16_t duration_ms;               /* 插补时间 ms */
    uint16_t hold_ticks;                /* 到位等待拍数，10ms/拍 */
} App_Arm_PoseStep_t;

/* 机械臂观测结构体 */
typedef struct {
    uint16_t pos[APP_ARM_SERVO_COUNT];  /* 当前目标脉宽 500~2500 */
    uint8_t  tx_pending;                /* 1=有指令等待 DMA 发送 */
    uint8_t  seq_active;                /* 1=正在执行多步动作序列 */
    uint8_t  seq_step_idx;              /* 当前步骤下标 */
    uint8_t  claw_opened;               /* 1=自动张爪已触发 */
    uint32_t tx_ok_cnt;                 /* 成功下发同步帧计数 */
    uint32_t tx_busy_retry_cnt;         /* DMA 忙重试次数 */
    uint32_t servo_ack_ok_cnt;          /* 舵机回传 #OK! 计数 */
} App_Arm_Watch_t;

extern volatile App_Arm_Watch_t g_arm_watch;

void App_Arm_Init(void);
void App_Arm_ManualStep_10ms(uint8_t key_bits, uint8_t joy_rx, uint8_t joy_ry);
void App_Arm_Step_10ms(void);

void App_Arm_SetPose(const uint16_t target[APP_ARM_SERVO_COUNT], uint16_t time_ms);
void App_Arm_Home(uint16_t time_ms);
void App_Arm_MoveToPreset(uint16_t time_ms);
void App_Arm_OpenClaw(uint16_t open_pwm, uint16_t time_ms);
void App_Arm_CloseClaw(uint16_t close_pwm, uint16_t time_ms);
uint8_t App_Arm_StartSequence(const App_Arm_PoseStep_t *steps, uint8_t step_count);
void App_Arm_CancelSequence(void);
uint8_t App_Arm_IsBusy(void);
void App_Arm_GetCurrentPos(uint16_t out_pos[APP_ARM_SERVO_COUNT]);

#endif /* CHASSIS_ARM_COMBINED_APP_ARM_H */
