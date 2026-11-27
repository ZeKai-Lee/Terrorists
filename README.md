# Terrorists · 悍匪队专用代码仓库

这是**悍匪队**的专用代码仓库，用于存放萝卜杯比赛（目前代码模块有：麦轮底盘 + 视觉识别 + LoRa 无线通信）的嵌入式代码。

> 本仓库为队内协作使用。`main` 存放调试好的比赛代码，`original` 代表初版代码。

---

## 分支说明

| 分支 | 定位 | 使用约定 |
| --- | --- | --- |
| `main` | **调试好的比赛代码** | 只在实车跑通、参数标定完成、可上场比赛的版本才合入。比赛前一天从 `main` 拉取，不要在现场改 |
| `original` | **初版代码** | 各模块第一次能跑起来的原始版本，作为基线存档，用于回退和对比。**不直接在此分支上开发** |

开发中间态一律走临时分支（`feat/xxx`、`fix/xxx`），通过 Pull Request 合入，不要直接往 `main` 或 `original` 上推。

```
feat/xxx ──PR──> original（初版基线）──验证稳定──> main（比赛版）
```

---

## 目录结构

```
Terrorists/
├── shijuemokuai/        视觉通信模块
├── Chassis_Control/     底盘控制模块
└── lora/                LoRa 通信模块
```

### `shijuemokuai/` — 视觉通信模块

负责与视觉处理板之间的串口通信：接收视觉识别的目标坐标/角度结果，解析后交给底盘使用；同时回传当前状态。

- 工程目录：`shijuemokuai/new_test.1-no.2/`（CubeMX 工程 `new_test.1.ioc`）
- 关键代码：`Core/Src`、`Bsp/`、`App/`、`Drv/`

### `Chassis_Control/` — 底盘控制模块

麦轮底盘的运动控制与执行。

- `App/` — 应用算法层
  - `alg_mecanum.c/h` 麦轮逆解（三轴速度 → 四轮转速）
  - `alg_pid.c/h` PID 控制器
- `Bsp/` — 板级支持，`bsp_motor.c/h` 电机 PWM 输出封装
- `Drv/` — 驱动层，`drv_motor.c/h` 电机驱动、`drv_Lora.c/h` 无线指令收发
- 工程文件：`Chassis_Control.ioc` / `CMakeLists.txt`

### `lora/` — LoRa 通信模块

负责车与遥控端/裁判端的无线链路，附带 OLED 状态显示。

- 关键代码：`Core/Src/lora_link.c`（链路收发与组帧）、`Core/Src/oled.c`（状态显示）
- 工程文件：`car.ioc` / `CMakeLists.txt`

---

## 编译与烧录

三个模块都是 **STM32F103 + CMake** 工程：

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
5. **大文件不要进仓库**：固件 `.elf/.bin/.hex`、压缩包、视频请放队内网盘，仓库只存源码
6. **改硬件引脚/时钟**：CubeMX 重新生成代码后，注意 `Core/` 下自己写的代码是否被覆盖

---

## 队内联系方式

- 队长 / 仓库维护：[@ZeKai-Lee](https://github.com/ZeKai-Lee)
- 有问题优先开 Issue，别在群里刷屏
