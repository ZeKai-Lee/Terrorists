#ifndef CHASSIS_ARM_COMBINED_DRV_LORA_H
#define CHASSIS_ARM_COMBINED_DRV_LORA_H

#include <stdint.h>

#define LORA_FRAME_LEN      8U
#define LORA_TIMEOUT_MS     300U    /* 超过 300ms 未收到有效帧判定掉线 */

typedef struct {
    float vx_norm;                  /* 左摇杆前后归一化 [-1.0, +1.0], 向前为正 */
    float vy_norm;                  /* 左摇杆左右归一化 [-1.0, +1.0], 向左为正 */
    uint8_t key_bits;               /* 8 位按键状态, frame[1] */
    uint8_t prev_key_bits;          /* 上一有效帧按键 */
    uint8_t key_pressed_edge;       /* 本拍按下上升沿, 10ms 脉冲 */
    uint8_t key_seen_mask;          /* 上电累计收到过的按键掩码 */
    uint8_t joy_rx_raw;             /* 右摇杆 X 原始值, frame[5] */
    uint8_t joy_ry_raw;             /* 右摇杆 Y 原始值, frame[6] */
    uint8_t seq;                    /* 帧序号 */
    uint8_t online;                 /* 1=在线, 0=离线 */
    uint32_t last_rx_tick;          /* 最近收包时间戳 ms */
    uint32_t rx_ok_cnt;             /* 有效帧计数 */
    uint32_t err_cnt;               /* 串口错误计数 */
} Lora_State_t;

extern Lora_State_t g_lora;

void Drv_Lora_Init(void);
void Drv_Lora_Process(void);
uint8_t Drv_Lora_Is_Online(void);

void Drv_Lora_Get_Chassis_Speed(float max_speed, float *vx, float *vy);
void Drv_Lora_Get_Arm_Input(uint8_t *key_bits, uint8_t *joy_rx, uint8_t *joy_ry);
uint8_t Drv_Lora_Get_KeyPressedEdge(uint8_t mask);

void Drv_Lora_RxEventHandler(uint16_t size);
void Drv_Lora_ErrorHandler(void);

#endif /* CHASSIS_ARM_COMBINED_DRV_LORA_H */
