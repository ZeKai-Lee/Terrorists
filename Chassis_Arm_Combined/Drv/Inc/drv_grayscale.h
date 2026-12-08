#ifndef CHASSIS_CONTROL_DRV_GRAYSCALE_H
#define CHASSIS_CONTROL_DRV_GRAYSCALE_H

#include <stdint.h>
#include "bsp_grayscale.h"

/* 灰度硬件与消抖配置 */

/* 1U=压黑线输出高电平, 0U=压黑线输出低电平 */
#define DRV_GRAYSCALE_BLACK_LEVEL       1U

/* 连续采样消抖拍数，10ms/拍 */
#define DRV_GRAYSCALE_DEBOUNCE_TICKS    2U

/* 1=检测到黑线, 0=浅色地面 */
#define GRAYSCALE_BIT_L2                (1U << 4)   /* 0x10 */
#define GRAYSCALE_BIT_L1                (1U << 3)   /* 0x08 */
#define GRAYSCALE_BIT_M                 (1U << 2)   /* 0x04 */
#define GRAYSCALE_BIT_R1                (1U << 1)   /* 0x02 */
#define GRAYSCALE_BIT_R2                (1U << 0)   /* 0x01 */
#define GRAYSCALE_MASK_ALL              0x1FU

typedef struct {
    uint8_t raw_level_mask;                 /* 未极性归一的原始 GPIO 掩码 */
    uint8_t raw_black_mask;                 /* 消抖前的即时黑线掩码 */
    uint8_t mask;                           /* 消抖后的黑线掩码, bit4..bit0=L2..R2 */
    uint8_t active_cnt;                     /* 压线探头数量 0~5 */
    uint8_t ch[GRAYSCALE_CH_NUM];           /* 各通道状态, 1=黑线 */
} Grayscale_Data_t;

void Drv_Grayscale_Init(void);
void Drv_Grayscale_Deinit(void);
uint8_t Drv_Grayscale_Is_Enabled(void);
void Drv_Grayscale_Update(void);
uint8_t Drv_Grayscale_Get_Mask(void);
uint8_t Drv_Grayscale_Get_Active_Count(void);
void Drv_Grayscale_Get_Data(Grayscale_Data_t *out_data);

#endif /* CHASSIS_CONTROL_DRV_GRAYSCALE_H */