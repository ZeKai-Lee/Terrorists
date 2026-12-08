# Terrorists

悍匪队萝卜杯比赛的代码仓库，包含底盘、机械臂、视觉通信和 LoRa 无线通信几个模块。

本仓库为队内协作使用。`main` 存放调试好的比赛代码，`original` 是初版代码存档。

## 分支

- `main`：调试好的比赛代码，只在实车跑通、参数标定完成、能上场比赛时才合入。比赛前一天从 `main` 拉取，尽量不改。
- `original`：各模块第一次能跑起来的原始版本，作为基线存档，用于回退和对比，不直接在这个分支上开发。

中间的开发走临时分支（`feat/xxx`、`fix/xxx`），通过 PR 合入，不要直接往 `main` 或 `original` 上推。

## 目录

- `Chassis_Arm_Combined/`：整车整合工程，底盘和机械臂跑在同一块 STM32F103RCTx 上，是实际参赛烧录的版本。`app_robot.c` 统一调度 10ms 任务，支持手动、自动任务、循迹调试三种模式。
- `Chassis_Control/`：底盘单模块工程，麦轮运动控制加灰度循迹、视觉跟踪。
- `Arm/`：机械臂单模块代码，4 自由度总线舵机，走 USART3。目前只有代码层，需要并入舵机总线工程编译。
- `shijuemokuai/`：视觉通信模块（`new_test.1-no.4/`），和视觉处理板串口通信、按阶段切换识别模型，同时接收 LoRa 遥控帧并驱动机械臂舵机。
- `lora/`：LoRa 通信模块，遥控端采集按键和双摇杆，组 8 字节帧每 40ms 发给车。

## 编译与烧录

各工程都是 STM32F103 + CMake：

- STM32CubeMX / STM32CubeIDE 打开目录下的 `.ioc`
- CLion 直接打开带 `CMakeLists.txt` 的目录
- 命令行：

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Debug
make -j
```

烧录用 `stm32f103.cfg`（OpenOCD / ST-Link）。编译产物（`build/`、`cmake-build-debug/`、`Debug/`）已在 `.gitignore` 里排除，不要提交。

## 协作

1. 先拉再改，动手前 `git pull --rebase`，避免冲突堆积
2. 一人一分支，`git checkout -b feat/你的功能`，不要多人直接改同一文件
3. 提交信息写清楚改了什么
4. 提交前至少保证能编译通过，硬件相关的改动在 PR 里写清测试条件

## 联系方式

队长 / 仓库维护：[@ZeKai-Lee](https://github.com/ZeKai-Lee)
