# Chassis_Arm_Combined

STM32F103RCT6 底盘与机械臂联合控制工程，HAL 库，CMake + arm-none-eabi-gcc 构建。

## 目录

- Alg：麦轮解算、PID、循迹、视觉
- App：机械臂、自动循迹、整车状态与视觉回调
- Bsp：电机、灰度、视觉通信、串口分发
- Drv：电机、舵机、灰度传感器、LoRa 驱动
- Core、Drivers：CubeMX 生成代码与 HAL 驱动

## 编译

用 CLion 或 CMake 配置编译，工具链 arm-none-eabi-gcc，生成 .elf / .hex / .bin。

- CubeMX 配置：Chassis_Control.ioc
- 链接脚本：STM32F103RCTX_FLASH.ld
- 调试配置：stm32f103.cfg

分工：
  底盘驱动、循迹、麦轮、pid、灰度 ---- 泽锴
  机械臂、舵机驱动、通信、lora驱动、视觉协议标定 ---- 鸿弟
