#ifndef BSP_VISION_H
#define BSP_VISION_H

#include <stdint.h>
#include "alg_vision.h"

/** @brief 初始化视觉串口接收，send_banner=1 时向上位机发送就绪提示 */
void bsp_vision_init(uint8_t send_banner);

/** @brief 重置视觉状态为阶段 1（车牌识别），清空旧帧并开启串口接收 */
void bsp_vision_reset(void);

/** @brief USART2 空闲接收回调，解析最新视觉帧并重装 DMA */
void bsp_vision_on_idle(uint16_t size);

/** @brief USART2 错误恢复回调，清除错误标志并重启接收 */
void bsp_vision_on_err(void);

/** @brief 开关视觉串口接收（1=清空旧帧并开启 DMA 接收，0=停止接收） */
void bsp_vision_rx_enable(uint8_t en);

/** @brief 关中断读取最新原始视觉帧 */
void bsp_vision_get(VisionFrame_t *out);

/** @brief 按当前阶段过滤后读取视觉结果 */
void bsp_vision_get_filtered(uint8_t stage, VisionFrame_t *out);

/** @brief 设置当前视觉识别阶段（1=车牌，2=红绿灯） */
void bsp_vision_set_stage(uint8_t stage);

/** @brief 获取当前视觉识别阶段 */
uint8_t bsp_vision_get_stage(void);

/** @brief 向视觉模块发送 1 字节阶段切换命令（0xAA + cmd） */
void bsp_vision_send_cmd(uint8_t cmd);

#endif
