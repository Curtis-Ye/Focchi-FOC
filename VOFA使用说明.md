# VOFA+ 波形观测使用说明

用 USB CDC（虚拟串口）+ JustFloat 协议把 `速度`、`位置` 等变量送到 VOFA+ 上位机。

---

## 1. 数据格式

**JustFloat**：N 个 `float`（小端，连续排列）+ 4 字节帧尾 `00 00 80 7F`。

本工程 N = 5，每帧 24 字节，发送频率 200 Hz（`VOFA_PERIOD_MS = 5`）。

```
[C0 float][C1 float][C2 float][C3 float][C4 float][00 00 80 7F]
```

---

## 2. 通道分配

| 通道 | 变量 | 含义 | 单位 |
|---|---|---|---|
| CH0 | `test_velocity` | 速度目标 | °/s |
| CH1 | `g_velocity` | 速度反馈 | °/s |
| CH2 | `g_current_angle` | 位置反馈（机械角） | ° |
| CH3 | `pid_error` | 当前环误差（速度模式=速度误差，位置模式=位置误差） | °/s 或 ° |
| CH4 | `g_uq_out` | Uq 输出（Q15 电压指令） | -30000~30000 |

> 位置目标目前是硬编码在 `stm32f1xx_it.c` 里的 `position_control(10.0)`。
> 看位置阶跃时：**目标 = CH2 + CH3**（CH3 已做过 0/360 环绕归一化，范围 ±180°）。

---

## 3. 接入 main.c（两处）

**① 加头文件**，在 `main.c` 的 `/* USER CODE BEGIN Includes */` 里：

```c
#include "Vofa.h"
```

**② 主循环里调用**，在 `/* USER CODE BEGIN 3 */` 里：

```c
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Vofa_Send_Task();      /* 采样，内部已限速到 5 ms */
    Vofa_Data_Process();   /* 组帧发送，非阻塞，USB 忙就丢帧 */

    if (I2C1_ERR)
    {
      AS5600_I2C_Recover();
    }
  }
  /* USER CODE END 3 */
```

不需要 `delayms()`——节拍在 `Vofa_Send_Task()` 里用 `HAL_GetTick()` 控制。

---

## 4. VOFA+ 上位机设置

1. 打开 VOFA+，左下角 **数据源** → 选 `串口`。
2. 端口选 **STMicroelectronics Virtual COM Port** 对应的 COM 号
   （设备管理器里能看到，VID/PID 是 `0483:5740`）。
3. 波特率随便填（USB CDC 不用波特率，填 115200 即可）。
4. **数据格式** 选 **JustFloat**。
5. 点“打开串口”，然后在上位机里手动添加 5 个通道，或用下面的快捷命令:

   ```
   JustFloat 通道名: 速度目标, 速度反馈, 位置反馈, 误差, Uq
   ```

6. 建议在 CH0/CH1 用一个图（速度环），CH2 单独一个图（位置），CH3/CH4 一个图（误差和输出）。

---

## 5. 常见问题

### 全 0 / 没数据

按顺序查：

1. **USB 有没有枚举**：看 `Vofa_TxCount` 和 `Vofa_DropCount`（Keil Watch 窗口）。
   - `TxCount` 一直在涨 → USB 正常，问题在上位机设置（协议选错、通道数不对）。
   - `DropCount` 一直涨、`TxCount` 不动 → USB 没枚举上，检查线是不是数据线、电脑有没有装虚拟串口驱动。
2. **`g_velocity` 一直是 0**：说明速度环没在跑。确认 `current_mode == SPEED`（值为 1），
   并且 `i2c.c` 的 `HAL_I2C_MemRxCpltCallback()` 里 `s_vel` 是在更新。
3. **`test_velocity` 是 0**：目标没给，曲线是一条 0 线，正常。

### 波形抖成一条毛刺

`g_velocity` 的纹波来源是编码器量化（12 位，1 LSB = 0.088°）。如果抖得厉害：

- 把 `i2c.h` 里的 `ENC_VEL_TAU_S` 从 `0.002f` 加到 `0.004f`（滤波更重、响应更慢）；
- 或者把 `VOFA_PERIOD_MS` 调大（5 → 10），少画一些点。

### 数据跳变/断帧

- `Vofa_DropCount` 在涨说明 USB 发送跟不上，把 `VOFA_PERIOD_MS` 调大（5 → 10）。
- 每帧只有 24 字节，200 Hz 才 4.8 kB/s，USB FS 理论 1 MB/s，正常情况下不会丢。

### 掉电重启后要重新选串口

USB CDC 重新枚举会换 COM 号，VOFA+ 里重新选一次即可。

---

## 6. 想换通道 / 加通道

改两个地方：

1. `Vofa.c` 的 `Vofa_Send_Task()` 里那 5 行 `s_snap[x] = ...`；
2. `Vofa.h` 的 `VOFA_CH_NUM`（帧长 `VOFA_FRAME_LEN` 会自动跟着变）。

VOFA+ 那边通道数同步改。

常用备选变量：

| 变量 | 含义 |
|---|---|
| `g_elec_angle` | 电角度 0~360° |
| `delta_angle` | 单次采样角度增量，看编码器噪声最直观 |
| `pid_output` | PID 原始输出（乘 `uq_sign` 之前） |
| `g_machine_angle_offset` | 上电对齐的零点偏移 |
| `g_angle_updates` | 编码器采样计数，看真实采样率（每秒增量） |

---

## 7. 三个坑

1. **不要从任何中断里调用 `Vofa_Send_Task()` / `Vofa_Data_Process()`**。
   TIM1 是 20 kHz、周期 50 µs，而一帧 USB 传输要几十 µs 到 1 ms，放进去会直接把 FOC 打断。

2. **`CDC_Transmit_FS()` 是非阻塞的**，它只把指针交给 USB 栈，真正发送在中断里完成。
   所以发送缓冲必须是静态的（本代码用 `static VofaFrame_Typedef s_tx`），
   **不能用局部数组**，否则发出去的是栈上的垃圾。

3. **USB 和 CAN1_RX0 共用同一个中断向量** `USB_LP_CAN1_RX0_IRQn`。
   它的 NVIC 使能目前写在 `can.c` 的 `HAL_CAN_MspInit()` 里（CubeMX 生成）。
   如果以后把 CAN 去掉，记得把
   ```c
   HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 0, 0);
   HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
   ```
   挪到 `usb.c` 的 `HAL_PCD_MspInit()` 里，否则 USB 完全收不到数据。

---

## 8. 上电时序说明

`MX_USB_DEVICE_Init()` 在 `Sys_init()` 末尾调用，之后是 `encoder_zeroing()`
（里面 `delayms(1000)` + 300 + 300，共约 1.6 s 用于转子对齐）。
这段时间足够主机完成 USB 枚举，所以进主循环时 `vofa_usb_ready()` 通常已经返回真。
如果这时还没枚举完，`Vofa_DropCount` 会先涨几百个数，属于正常现象。
