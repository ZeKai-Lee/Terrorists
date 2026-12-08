# Terrorists · 悍匪队专用代码仓库

这是**悍匪队**的专用代码仓库，用于存放萝卜杯比赛（目前代码模块有：麦轮底盘 + 机械臂 + 视觉识别 + LoRa 无线通信）的代码。

> 本仓库为队内协作使用。`main` 存放调试好的比赛代码，`original` 代表初版代码。

---

## 分支说明

| 分支 | 定位 | 使用约定 |
| --- | --- | --- |
| `main` | **调试好的比赛代码** | 只在实车跑通、参数标定完成、可上场比赛的版本才合入。比赛前一天从 `main` 拉取，尽量不做更改 |
| `original` | **初版代码** | 各模块第一次能跑起来的原始版本，作为基线存档，用于回退和对比。**不直接在此分支上开发** |

开发中间态一律走临时分支（`feat/xxx`、`fix/xxx`），通过 Pull Request 合入，不要直接往 `main` 或 `original` 上推。

```
feat/xxx ──PR──> original（初版基线）──验证稳定──> main（比赛版）
```

---

## 目录结构

```
Terrorists/
├── Chassis_Arm_Combined/   整车整合工程（底盘 + 机械臂，比赛主工程）
├── shijuemokuai/           视觉通信模块
├── Chassis_Control/        底盘控制模块（单模块）
├── Arm/                    机械臂控制模块（单模块）
└── lora/                   LoRa 通信模块
```

### `Chassis_Arm_Combined/` — 整车整合工程（比赛主工程）

底盘 + 机械臂合并在**同一块 STM32F103RCTx** 上运行的完整工程，是实际参赛烧录的版本。底盘与机械臂共用一路 LoRa 遥控链路，`app_robot.c` 统一调度两者的 10ms 任务。

- 运行模式：`ROBOT_MODE_MANUAL`（LoRa 同时控制底盘与机械臂）、`ROBOT_MODE_AUTO_MISSION`（全流程循迹 + 终点自动张爪）、`ROBOT_MODE_TRACK_DEBUG`（分阶段循迹调试）
- `Alg/` — `alg_mecanum` 麦轮逆解、`alg_pid` PID、`alg_track` 灰度循迹、`alg_vision` 视觉帧解析
- `App/` — `app_robot.c/h` 整车总控、`app_auto_track` 自动循迹、`app_arm` 机械臂动作、`app_track_debug` 调试、`app_config.h` 整车参数
- `Bsp/` — `bsp_motor`、`bsp_grayscale`、`bsp_uart3`（舵机总线）、`bsp_uart_dispatch`（USART1 LoRa / USART3 舵机分发）、`bsp_vision`
- `Drv/` — `drv_motor`、`drv_grayscale`、`drv_servo`（总线舵机协议）、`drv_Lora`
- 工程文件：`Chassis_Control.ioc` / `CMakeLists.txt` / `STM32F103RCTX_FLASH.ld`

### `shijuemokuai/` — 视觉通信模块

负责与视觉处理板之间的串口通信：接收视觉识别的目标坐标/角度结果，解析后交给底盘使用；同时回传当前状态。

- 工程目录：`shijuemokuai/new_test.1-no.2/`（CubeMX 工程 `new_test.1.ioc`）
- 关键代码：`Core/Src`、`Bsp/`、`App/`、`Drv/`

### `Chassis_Control/` — 底盘控制模块

麦轮底盘的运动控制与执行（三轴速度闭环 + 循迹 + 视觉跟踪）。

- `Alg/` — 纯算法层
  - `alg_mecanum.c/h` 麦轮逆解（三轴速度 → 四轮转速）
  - `alg_pid.c/h` PID 控制器
  - `alg_track.c/h` 灰度循迹算法
  - `alg_vision.c/h` 视觉目标解算
- `App/` — 总控与业务层：`app_chassis.c/h` 底盘总控、`app_auto_track.c/h` 自主循迹流程、`app_track_debug.c/h` 分阶段循迹调试、`app_config.h` 参数配置
- `Bsp/` — 板级支持：`bsp_motor`（PWM 输出）、`bsp_grayscale`（灰度传感器）、`bsp_uart_dispatch`（串口分发）、`bsp_vision`（视觉通信）
- `Drv/` — 驱动层：`drv_motor`、`drv_grayscale`、`drv_Lora`（无线指令收发）
- 工程文件：`Chassis_Control.ioc` / `CMakeLists.txt`

### `Arm/` — 机械臂控制模块

4 自由度总线舵机机械臂（USART3 115200bps），支持摇杆手动微调与预设姿态。

- `App/` — `app_arm.c/h` 机械臂总控、`app_arm_ctrl.c/h` 关节控制、`app_config.h` 舵机参数/关节限位/预设姿态
- `Bsp/` — `bsp_uart3`（舵机总线）、`bsp_uart_dispatch`（串口分发）
- `Drv/` — `drv_servo`（总线舵机协议）、`drv_Lora`（无线指令收发）

### `lora/` — LoRa 通信模块

负责车与遥控端/裁判端的无线链路，附带 OLED 状态显示。

- 关键代码：`Core/Src/lora_link.c`（链路收发与组帧）、`Core/Src/oled.c`（状态显示）
- 工程文件：`car.ioc` / `CMakeLists.txt`

---

## 编译与烧录

各工程均为 **STM32F103 + CMake** 工程。`Chassis_Arm_Combined/` 与 `Chassis_Control/` 是可直接打开编译的完整工程；`Arm/` 只含代码层，需并入舵机总线工程编译：

- **STM32CubeMX / STM32CubeIDE**：打开各目录下的 `.ioc` 文件
- **CLion**：直接打开含 `CMakeLists.txt` 的目录
- **命令行**：

  ```bash
  mkdir build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Debug
  make -j
  ```

烧录使用 `stm32f103.cfg`（OpenOCD / ST-Link）。编译产物（`build/`、`cmake-build-debug/`、`Debug/`）已在 `.gitignore` 中排除，**不要提交**。

---

## 协作约定

1. **先拉再改**：开始干活前 `git pull --rebase`，避免冲突堆积
2. **一人一分支**：`git checkout -b feat/你的功能`，不要多人直接改同一文件
3. **提交信息**写清楚动了什么：`feat: 底盘加入麦轮逆解`、`fix: LoRa 丢包重发`
4. **提交前自测**：至少保证能编译通过，硬件相关改动在 PR 里注明测试条件

---

## 队内联系方式

- 队长 / 仓库维护：[@ZeKai-Lee](https://github.com/ZeKai-Lee)
