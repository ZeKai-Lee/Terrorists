#ifndef BSP_LORA_H
#define BSP_LORA_H

#include <stdint.h>

#define LORA_FRAME_LEN   8

void    bsp_lora_init(void);
void    bsp_lora_on_rx(void);
uint8_t bsp_lora_get_key(void);
uint8_t bsp_lora_get_joyx(void);
uint8_t bsp_lora_get_joyy(void);

#endif