#include "app_vision_hook.h"
#include "app_config.h"
#include "bsp_vision.h"

#define VISION_STAGE_PLATE          1U  /* 视觉阶段 1：起跑区车牌识别 */
#define VISION_STAGE_LIGHT          2U  /* 视觉阶段 2：隧道口红绿灯识别 */
#define VISION_LIGHT_GREEN          2U  /* 绿灯放行码 */
#define VISION_CMD_REPEAT_COUNT     3U  /* 切换模型命令连发次数，防串口丢包 */

void App_VisionHook_Init(void)
{
    bsp_vision_init(VISION_BOOT_BANNER);
}

void App_VisionHook_StartAuto(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    for (uint8_t index = 0U; index < VISION_CMD_REPEAT_COUNT; index++) {
        bsp_vision_send_cmd(VISION_STAGE_PLATE);
    }
    bsp_vision_reset();
#endif
}

void App_VisionHook_StopAuto(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    bsp_vision_rx_enable(0U);
#endif
}

uint8_t App_VisionHook_TrySelectRoute(uint8_t *route_out)
{
#if (VISION_AUTO_HOOKS != 0U)
    VisionFrame_t vision_frame;

    bsp_vision_get_filtered(VISION_STAGE_PLATE, &vision_frame);
    if (vision_frame.plate >= ROUTE_1_ZIGZAG && vision_frame.plate <= ROUTE_3_S_CURVE) {
        *route_out = vision_frame.plate;
        return 1U;
    }
#else
    (void)route_out;
#endif
    return 0U;
}

void App_VisionHook_FinishStartGate(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    bsp_vision_rx_enable(0U);
#endif
}

void App_VisionHook_OnEnterCircle(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    if (bsp_vision_get_stage() == VISION_STAGE_PLATE) {
        bsp_vision_set_stage(VISION_STAGE_LIGHT);
        bsp_vision_rx_enable(1U);
        for (uint8_t index = 0U; index < VISION_CMD_REPEAT_COUNT; index++) {
            bsp_vision_send_cmd(VISION_STAGE_LIGHT);
        }
    }
#endif
}

uint8_t App_VisionHook_ShouldWaitTunnelLight(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    VisionFrame_t vision_frame;

    bsp_vision_get_filtered(VISION_STAGE_LIGHT, &vision_frame);
    if (vision_frame.light == VISION_LIGHT_GREEN) {
        bsp_vision_rx_enable(0U);
        return 0U;
    }
    return 1U;
#else
    return 0U;
#endif
}
