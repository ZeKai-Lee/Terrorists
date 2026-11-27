#ifndef CHASSIS_CONTROL_DRV_LORA_H
#define CHASSIS_CONTROL_DRV_LORA_H

#include <stdint.h>

#define LORA_FRAME_LEN      8U
#define LORA_TIMEOUT_MS     300U    /* 超过 300ms 未收到有效帧判定掉线 */

typedef struct {
    float vx_norm;                  /* 归一化前后速度 [-1.0, +1.0]，向前为正 */
    float vy_norm;                  /* 归一化左右速度 [-1.0, +1.0]，向左为正 */
    uint8_t seq;                    /* 最新帧序号（CubeMonitor 可用来看丢包） */
    uint8_t online;                 /* 1=在线，0=离线 */
    uint32_t last_rx_tick;          /* 最近一次收到有效帧的毫秒时间戳 */
    uint32_t rx_ok_cnt;             /* 校验通过帧计数 */
    uint32_t err_cnt;               /* 串口硬件错误恢复次数 */
} Lora_State_t;

/* 暴露全局对象，方便 STM32CubeMonitor 直接导入观测 */
extern Lora_State_t g_lora;

void Drv_Lora_Init(void);
void Drv_Lora_Process(void);
uint8_t Drv_Lora_Is_Online(void);
void Drv_Lora_Get_Chassis_Speed(float max_speed, float *vx, float *vy);

#endif /* CHASSIS_CONTROL_DRV_LORA_H */