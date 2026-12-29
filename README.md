<p align="center">
  <img src="logo/Focchi蓝白电机舞动徽章.png"/>
</p>

# Focchi

一个面向学习与实践的无刷电机 **FOC（磁场定向控制）** 驱动固件仓库，包含面向低成本入门的 **`Focchi_mini`**（基本开发完成）与面向高性能三闭环控制的 **`Focchi`**（开发中）两个版本。

---

## 版本总览

| 项目 | 目录 | 当前状态 | 主控 MCU | 驱动方案 | 位置传感器 | 上位机调试 |
|---|---|---|---|---|---|---|
| **Focchi-mini** | [`Focchi_mini/`](Focchi_mini/) | ✅ **基本开发完成** | STM32F103CBT6（72 MHz，M3） | DRV8313 集成三相（3 路 PWM） | AS5600 磁编码器（I2C1） | USB CDC + VOFA+ |
| **Focchi** | [`Focchi/`](Focchi/) | 🚧 **开发中（WIP）** | STM32F407VETx（168 MHz，M4F） | 三相桥 6 路互补 PWM（带死区） | ABZ 正交增量编码器（TIM3） | USART1 + VOFA+（开发中） |

---

## 目录结构

```text
Focchi_FOC/
├── Focchi_mini/                        # 【基本完成】STM32F103CB + DRV8313 + AS5600 入门版
│   ├── myFOC.ioc                       # STM32CubeMX 外设配置工程
│   ├── MDK-ARM/myFOC.uvprojx           # Keil MDK-ARM 工程文件
│   ├── USB_DEVICE/ & Middlewares/      # USB CDC 虚拟串口协议栈
│   └── Core/
│       ├── Inc/                        # 头文件
│       └── Src/
│           ├── main.c                  # 主流程（上电校准、VOFA 上报、I2C 故障恢复）
│           ├── algorithm/              # 核心算法：FOC.c / control.c / PID.c / filter.c
│           └── user/                   # 参数配置(config.h)、bsp_callback.c、AS5600、VOFA、按键
├── Focchi/                             # 【开发中】STM32F407VE 6 路互补 PWM 进阶版
│   ├── Focchi.ioc                      # STM32CubeMX 外设配置工程
│   ├── MDK-ARM/Focchi.uvprojx          # Keil MDK-ARM 工程文件
│   └── Core/
│       ├── Inc/                        # 头文件
│       └── Src/
│           ├── main.c                  # 主流程（6 路互补 PWM 初始化、零点校准）
│           ├── algorithm/              # 核心算法：FOC.c / control.c / PID.c / filter.c
│           └── user/                   # 参数配置(config.h)、bsp_callback.c、encoder.c、VOFA、按键
├── logo/                               # 项目徽标与宣传图
├── VOFA使用说明.md                      # VOFA+ 上位机配置与波形调试说明
├── sin-table.txt                       # Q15 正弦查找表
└── LICENSE                             # MIT License
```

---

## Focchi-mini（✅ 基本开发完成）

面向入门学习的**轻量级、低成本**无刷电机 FOC 固件，代码结构清晰、依赖极简，核心算法采用 **Q15 定点运算**，适合在无 FPU 的 Cortex-M3 芯片上学习和实践 FOC 原理。

### 核心特性

- **低成本硬件方案**：STM32F103CBT6（72 MHz）+ DRV8313 集成三相驱动 + AS5600 磁编码器。
- **Q15 定点 FOC 内环**：1024 点正弦查表 + 线性插值，20 kHz 载波中断内无软件浮点开销。
- **三种调制算法可选**：内置 `SPWM`、经典 `SVPWM` 与简化投影 `SVPWM`，在 `config.h` 中宏切换。
- **完整基础控制链路**：支持开环测试、速度闭环（PI + DWT 周期计数测速与低通滤波）、位置闭环（PID），以及上电自动电角度零点校准。
- **非阻塞编码器与波形调试**：TIM2（4 kHz）触发 I2C1 中断读取 AS5600（带总线死锁自恢复），内置 USB 虚拟串口对接 **VOFA+** 实时观测波形。

### 硬件配置

| 模块 | 选型 / 参数 | 关键引脚 |
|---|---|---|
| **MCU** | STM32F103CBT6（72 MHz，128 KB Flash / 20 KB RAM） | SWD: `PA13` / `PA14` |
| **三相驱动** | DRV8313（TIM1 中心对齐 20 kHz PWM） | PWM: `PA8` / `PA9` / `PA10`，EN: `PA15` |
| **位置传感器** | AS5600（12 位磁编码器，I2C1 400 kHz） | SCL / SDA: `PB6` / `PB7` |
| **上位机通信** | USB FS（CDC 虚拟串口 → VOFA+） | `PA11` / `PA12` |
| **交互与预留** | 状态 LED / 按键 / 调试串口 / ADC 采样通道 | LED: `PA1`，KEY: `PA4` / `PA5`，USART2: `PA2` / `PA3` |

### 快速开始

#### 1. 修改参数配置

打开 [`Focchi_mini/Core/Src/user/config.h`](Focchi_mini/Core/Src/user/config.h)，按实际电机和调试需求调整宏定义：

- **运行模式**：`OPENLOOP`（开环测试）或 `CLOSELOOP`（闭环控制）
- **调制方式**：`SPWM` / `SVPWM_CLASSIC` / `SVPWM_ADVANCED`（三选一）
- **电机与限幅**：`POLE_PAIRS`（默认 `7`）、`CURRENT_MODE`（`POSITION` / `VELOCITY`）、`UQ_MAX`

> 闭环调试前，请在 [`Focchi_mini/Core/Src/algorithm/control.c`](Focchi_mini/Core/Src/algorithm/control.c) 中设置位置环（`pos_pid`）或速度环（`vel_pi`）的 PID 参数（默认初始值为 `0`）。

#### 2. 编译与烧录

- 工具链：**Keil MDK-ARM 5**（需安装 `STM32F1xx_DFP` 器件包与 ARM Compiler 5）
- 打开 [`Focchi_mini/MDK-ARM/myFOC.uvprojx`](Focchi_mini/MDK-ARM/myFOC.uvprojx)，点击 **Build (F7)** → **Download (F8)**。

#### 3. 上电运行与波形观测

1. 上电后程序会执行约 **1.6 s** 的电角度零点校准（`encoder_zeroing()`），期间请确保电机转子可自由转动。
2. 通过 USB 连接电脑，按 [`VOFA使用说明.md`](VOFA使用说明.md) 配置 **JustFloat** 协议，即可实时查看波形。

---

## Focchi（🚧 开发中）

> ⚠️ **注意**：`Focchi/` 目前仍处于**活跃开发阶段**，代码结构、引脚定义与控制参数仍在持续调整中，暂不建议直接用于实际带载运行。

面向更高性能与完整三闭环（电流环 / 速度环 / 位置环）控制的进阶版本，基于 **STM32F407VETx**，采用 6 路互补 PWM 驱动与正交增量编码器，并预留双相电流采样（ADC + DMA）。

### 硬件配置（当前工程）

| 模块 | 选型 / 参数 | 关键引脚 |
|---|---|---|
| **MCU** | STM32F407VETx（168 MHz，Cortex-M4F） | SWD |
| **三相逆变驱动** | TIM1 中心对齐 6 路互补 PWM + 硬件死区（`ARR = 8399`） | 上管: `PE9` / `PE11` / `PE13`，下管: `PE8` / `PE10` / `PE12`，使能: `PE7` |
| **位置传感器** | ABZ 正交增量编码器（TIM3 硬件编码器模式，4096 计数） | A / B: `PA6` / `PA7`，Z: `PB0` |
| **相电流采样** | ADC1 双通道 + DMA2_Stream0（外设已配置，算法待接入） | `PC5`（ADC1_IN15）、`PB1`（ADC1_IN9） |
| **通信与交互** | USART1（115200 bps）/ 按键 | TX / RX: `PB6` / `PB7`，JOG / STOP: `PB12` / `PB13` / `PB14` |

- 工程入口：[`Focchi/MDK-ARM/Focchi.uvprojx`](Focchi/MDK-ARM/Focchi.uvprojx)（需安装 `STM32F4xx_DFP` 器件包）
- 配置文件：[`Focchi/Core/Src/user/config.h`](Focchi/Core/Src/user/config.h)

---

## 开发进度

### Focchi-mini（基本完成）

- [x] Q15 定点 FOC（SPWM / 经典 SVPWM / 简化 SVPWM）
- [x] AS5600 中断式采样与 I2C 总线异常自恢复
- [x] 开环、速度环、位置环基础控制链路
- [x] USB CDC + VOFA+ 实时波形调试

### Focchi（开发中）

- [x] STM32F407VE 工程框架与 TIM1 6 路互补 PWM（带死区与 50% 零矢量预置）
- [x] TIM3 ABZ 正交编码器读取与电角度零点校准
- [x] Q15 定点 FOC 与开环 / 速度环 / 位置环基础代码移植
- [ ] 相电流采样（ADC1 + DMA）标定与电流环（力矩控制）
- [ ] 速度环 F4 平台时基适配与闭环联调
- [ ] USART1 + VOFA+ 波形调试接入与按键/保护逻辑完善

---

## 许可证

本项目采用 [MIT License](LICENSE) 开源。`Focchi_mini/Drivers/`、`Focchi_mini/Middlewares/` 与 `Focchi/Drivers/` 下的 ST / ARM 官方驱动库遵循其各自原始许可协议。
