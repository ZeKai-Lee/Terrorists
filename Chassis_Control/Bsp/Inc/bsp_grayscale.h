#ifndef CHASSIS_CONTROL_BSP_GRAYSCALE_H
#define CHASSIS_CONTROL_BSP_GRAYSCALE_H

#include <stdint.h>

/* 5 路数字灰度通道索引，俯视车头从左到右，间距 28-15-15-28mm */
typedef enum {
    GRAYSCALE_CH_L2 = 0,    /* PA4 最左侧 */
    GRAYSCALE_CH_L1,        /* PC3 内左侧 */
    GRAYSCALE_CH_M,         /* PC2 中心 */
    GRAYSCALE_CH_R1,        /* PC1 内右侧 */
    GRAYSCALE_CH_R2,        /* PC0 最右侧 */
    GRAYSCALE_CH_NUM
} Grayscale_Ch_e;

void Bsp_Grayscale_Init(void);
uint8_t Bsp_Grayscale_Read_Raw_Pin(Grayscale_Ch_e ch);
uint8_t Bsp_Grayscale_Read_Raw_Mask(void);

#endif /* CHASSIS_CONTROL_BSP_GRAYSCALE_H */