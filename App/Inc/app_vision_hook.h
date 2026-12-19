#ifndef CHASSIS_ARM_COMBINED_APP_VISION_HOOK_H
#define CHASSIS_ARM_COMBINED_APP_VISION_HOOK_H

#include <stdint.h>

/** @brief 上电初始化视觉串口（USART2） */
void App_VisionHook_Init(void);

/** @brief 进入自动模式时切换视觉至阶段 1（车牌识别）并开启串口接收 */
void App_VisionHook_StartAuto(void);

/** @brief 退出自动模式时关闭视觉串口接收 */
void App_VisionHook_StopAuto(void);

/**
 * @brief 发车前查询视觉车牌选路结果
 * @param route_out 输出有效支路编号（1/2/3）
 * @return 1U=已收到有效路线，0U=尚未收到或未启用视觉
 */
uint8_t App_VisionHook_TrySelectRoute(uint8_t *route_out);

/** @brief 起跑选路完成准备发车时关闭串口接收，避免支路行驶期间误收旧帧 */
void App_VisionHook_FinishStartGate(void);

/** @brief 入圆时切换视觉至阶段 2（红绿灯识别）并重新开启串口接收 */
void App_VisionHook_OnEnterCircle(void);

/**
 * @brief 隧道口红绿灯检测点查询是否需要停等
 * @return 1U=继续原地停等红灯，0U=绿灯放行（或未启用视觉）
 */
uint8_t App_VisionHook_ShouldWaitTunnelLight(void);

#endif /* CHASSIS_ARM_COMBINED_APP_VISION_HOOK_H */
