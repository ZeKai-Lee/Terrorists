#ifndef BSP_VISION_H
#define BSP_VISION_H

#include <stdint.h>
#include "alg_vision.h"

/* 视觉阶段: 1=车牌识别，2=红绿灯识别 */
extern uint8_t g_vision_stage;

void bsp_vision_init(uint8_t send_banner);
void bsp_vision_on_idle(uint16_t size);
void bsp_vision_on_err(void);

void bsp_vision_get(VisionFrame_t *out);
void bsp_vision_get_filtered(uint8_t stage, VisionFrame_t *out);

void bsp_vision_set_stage(uint8_t stage);
uint8_t bsp_vision_get_stage(void);
void bsp_vision_send_cmd(uint8_t cmd);

void bsp_vision_get_stats(uint32_t *rx_cnt, uint32_t *err_cnt);

#endif
