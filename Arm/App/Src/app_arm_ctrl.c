#include "app_arm_ctrl.h"
#include "app_arm.h"
#include "drv_Lora.h"
#include "drv_servo.h"
#include <string.h>

volatile Arm_Ctrl_Watch_t g_arm_ctrl_watch;

void App_ArmCtrl_Init(void)
{
    memset((void *)&g_arm_ctrl_watch, 0, sizeof(g_arm_ctrl_watch));

    Drv_Lora_Init();
    Drv_Servo_Init();
    App_Arm_Init();

    g_arm_ctrl_watch.lora_joy_rx = 128U;
    g_arm_ctrl_watch.lora_joy_ry = 128U;
}

void App_ArmCtrl_Step_10ms(void)
{
    uint8_t key_bits = 0U;
    uint8_t joy_rx = 128U;
    uint8_t joy_ry = 128U;

    g_arm_ctrl_watch.tick_cnt++;
    Drv_Lora_Process();

#if (APP_LORA_HOME_ARM_KEY_MASK != 0U)
    if (Drv_Lora_Get_KeyPressedEdge(APP_LORA_HOME_ARM_KEY_MASK) != 0U)
    {
        App_Arm_MoveToPreset(APP_ARM_PRESET_TIME_MS);
    }
#endif

    Drv_Lora_Get_Arm_Input(&key_bits, &joy_rx, &joy_ry);
    App_Arm_ManualStep_10ms(key_bits, joy_rx, joy_ry);
    App_Arm_Step_10ms();

    g_arm_ctrl_watch.lora_online = Drv_Lora_Is_Online();
    g_arm_ctrl_watch.lora_keys = g_lora.key_bits;
    g_arm_ctrl_watch.lora_keys_seen = g_lora.key_seen_mask;
    g_arm_ctrl_watch.lora_joy_rx = g_lora.joy_rx_raw;
    g_arm_ctrl_watch.lora_joy_ry = g_lora.joy_ry_raw;
}
