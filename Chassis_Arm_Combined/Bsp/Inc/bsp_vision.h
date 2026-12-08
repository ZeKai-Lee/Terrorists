#ifndef CHASSIS_ARM_COMBINED_BSP_VISION_H
#define CHASSIS_ARM_COMBINED_BSP_VISION_H

#include <stdint.h>
#include "alg_vision.h"

/* 视觉阶段: 1=车牌识别，2=红绿灯识别 */
extern uint8_t g_vision_stage;

void Bsp_Vision_Init(uint8_t send_boot_banner);

void Bsp_Vision_RxEventHandler(uint16_t size);
void Bsp_Vision_ErrorHandler(void);

void Bsp_Vision_Get(VisionFrame_t *out);
void Bsp_Vision_GetFiltered(uint8_t stage, VisionFrame_t *out);

void Bsp_Vision_SetStage(uint8_t stage);
uint8_t Bsp_Vision_GetStage(void);
void Bsp_Vision_SendCmd(uint8_t cmd);

void Bsp_Vision_GetStats(uint32_t *rx_ok_cnt, uint32_t *err_cnt, uint32_t *last_rx_tick);

#endif /* CHASSIS_ARM_COMBINED_BSP_VISION_H */
