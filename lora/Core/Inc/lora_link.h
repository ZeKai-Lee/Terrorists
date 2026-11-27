#ifndef __LORA_LINK_H
#define __LORA_LINK_H

#include <stdint.h>

/* 遥控器 LoRa 链路：USART1（PA9=TX, PA10=RX, 9600 8N1）
 * M0=PA11, M1=PA8 上电拉低（透明传输），AUX=PA12 输入
 * 只发不收：把 8 字节控制帧发给车上的 LoRa 模块。 */
void LoraLink_Init(void);
void LoraLink_Send(const uint8_t *data, uint16_t len);
uint8_t LoraLink_IsReady(void);

#endif
