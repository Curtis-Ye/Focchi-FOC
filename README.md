<p align="center">
  <img src="logo/Focchi蓝白电机舞动徽章.png"/>
</p>

# Focchi

一个面向入门学习的**轻量级、低成本**无刷电机 FOC（磁场定向控制）驱动固件，基于 **STM32F103CB + DRV8313 + AS5600**。

代码结构清晰、依赖极简，核心算法全部采用 **Q15 定点运算**，适合在无 FPU 的 Cortex-M3 芯片上学习和实践 FOC 原理。

---

## 核心特性

- **低成本硬件方案**：STM32F103CBT6（72 MHz）+ DRV8313 集成三相驱动 + AS5600 磁编码器。
- **Q15 定点 FOC 内环**：1024 点正弦查表 + 线性插值，20 kHz 载波中断内无软件浮点开销。
- **三种调制算法可选**：内置 `SPWM`、经典 `SVPWM` 与简化投影 `SVPWM`，在 `config.h` 中宏切换。
- **完整入门控制链路**：支持开环测试、速度闭环、位置闭环，以及上电自动电角度零点校准。
- **非阻塞编码器与波形调试**：TIM2（4 kHz）触发 I2C1 中断读取 AS5600（带总线死锁自恢复），内置 USB 虚拟串口对接 **VOFA+** 实时观测波形。

---

## 硬件配置

| 模块 | 选型 / 参数 | 关键引脚 |
|---|---|---|
| **MCU** | STM32F103CBT6（72 MHz，128 KB Flash / 20 KB RAM） | SWD: `PA13` / `PA14` |
| **三相驱动** | DRV8313（TIM1 中心对齐 20 kHz PWM） | PWM: `PA8` / `PA9` / `PA10`，EN: `PA15` |
| **位置传感器** | AS5600（12 位磁编码器，I2C1 400 kHz） | SCL / SDA: `PB6` / `PB7` |
| **上位机通信** | USB FS（CDC 虚拟串口 → VOFA+） | `PA11` / `PA12` |
| **交互与预留** | 状态 LED / 按键 / 调试串口 | LED: `PA1`，KEY: `PA4` / `PA5`，USART2: `PA2` / `PA3` |

---

## 目录结构

```text
myFOC/
├── code/
│   ├── myFOC.ioc                 # STM32CubeMX 外设配置工程
│   ├── MDK-ARM/myFOC.uvprojx     # Keil MDK 工程文件
│   └── Core/
│       ├── Inc/                  # 头文件
│       └── Src/
│           ├── main.c            # 主流程（上电校准、VOFA 上报、I2C 故障恢复）
│           ├── stm32f1xx_it.c    # 控制节拍：TIM1(20 kHz FOC) / TIM2(4 kHz 编码器)
│           ├── algorithm/        # 核心算法：FOC.c / control.c / PID.c / filter.c
│           └── user/             # 参数配置(config.h)、AS5600、VOFA、按键驱动
├── VOFA使用说明.md                # VOFA+ 上位机配置与波形调试说明
├── sin-table.txt                 # Q15 正弦查找表
└── LICENSE                       # MIT License
```

---

## 快速开始

### 1. 修改参数配置

打开 [`code/Core/Src/user/config.h`](code/Core/Src/user/config.h)，按实际电机和调试需求调整宏定义：

- **运行模式**：`OPENLOOP`（开环测试）或 `CLOSELOOP`（闭环控制）
- **调制方式**：`SPWM` / `SVPWM_CLASSIC` / `SVPWM_ADVANCED`（三选一）
- **电机与限幅**：`POLE_PAIRS`（默认 `7`）、`CURRENT_MODE`（`POSITION` / `VELOCITY`）、`UQ_MAX`

> 闭环调试前，请在 [`code/Core/Src/algorithm/control.c`](code/Core/Src/algorithm/control.c) 中设置位置环（`pos_pid`）或速度环（`vel_pi`）的 PID 参数（默认初始值为 `0`）。

### 2. 编译与烧录

- 工具链：**Keil MDK-ARM 5**（需安装 `STM32F1xx_DFP` 器件包与 ARM Compiler 5）
- 打开 `code/MDK-ARM/myFOC.uvprojx`，点击 **Build (F7)** → **Download (F8)**。

### 3. 上电运行与波形观测

1. 上电后程序会执行约 **1.6 s** 的电角度零点校准（`encoder_zeroing()`），期间请确保电机转子可自由转动。
2. 通过 USB 连接电脑，按 [`VOFA使用说明.md`](VOFA使用说明.md) 配置 **JustFloat** 协议，即可实时查看波形。

---

## 开发进度

- [x] Q15 定点 FOC（SPWM / 经典 SVPWM / 简化 SVPWM）
- [x] AS5600 中断式采样与 I2C 总线异常自恢复
- [x] 开环、速度环、位置环基础控制框架
- [x] USB CDC + VOFA+ 实时波形调试
- [ ] 相电流采样（ADC + DMA）与电流环（力矩控制）

---

## 许可证

本项目采用 [MIT License](LICENSE) 开源。`code/Drivers/` 与 `code/Middlewares/` 下的 ST / ARM 官方驱动库遵循其各自原始许可协议。
