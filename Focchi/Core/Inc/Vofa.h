#ifndef __VOFA_H
#define __VOFA_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

/* ============================================================================
 *                         一、用户移植配置区 (USER CONFIG)
 *  移植到不同芯片/工程时，通常只需修改下方配置即可直接使用：
 *    - STM32 HAL 工程：只需改 VOFA_UART_HANDLE（串口号）与 VOFA_TX_MODE（发送方式）
 *    - 其他芯片平台 ：将 VOFA_PORT_MODE 改为 VOFA_PORT_CUSTOM，并在 Vofa.c 顶部
 *                      【平台移植层】填入串口发送函数（或调用 Vofa_RegisterPort 注册）
 *
 * 使用方式示意：
 * 方式 1：单行定周期发送（放在 while(1) 中，每 5ms 发一次，200Hz）
    VOFA_SEND_PERIOD(5U, ccrA, ccrB, ccrC, pid_error, g_uq_out);

    方式 2：立即发送任意数量通道（1 ~ VOFA_MAX_CHANNELS）
    VOFA_SEND(g_elec_angle, pid_error, g_uq_out);

    方式 3：跨模块分通道写入，再统一发送
    Vofa_SetChannel(0, target_vel);
    Vofa_SetChannel(1, actual_vel);
    Vofa_SendChannelsPeriod(2, 5U);
 * ========================================================================== */

/* 1. 平台适配模式 */
#define VOFA_PORT_STM32_HAL 1U /* STM32 HAL 库串口（默认，开箱即用） */
#define VOFA_PORT_CUSTOM 2U    /* 通用自定义平台（GD32/ESP32/TI/LL库/标准库/USB等） */

#define VOFA_PORT_MODE VOFA_PORT_STM32_HAL

/* 2. 协议与缓冲区配置（静态内存，不使用 malloc） */
#define VOFA_MAX_CHANNELS 16U /* JustFloat 最大通道数（1 ~ 64），每通道占 4 字节 */
#define VOFA_BIG_ENDIAN 0U    /* 0: 小端芯片(ARM/RISC-V/ESP32等，默认)；1: 大端芯片 */

/* 3. FireWater 文本协议开关（关闭可避免引入 printf 浮点库，节省 Flash） */
#define VOFA_ENABLE_FIREWATER 0U
#define VOFA_FIREWATER_BUF_SIZE 128U

/* ------------------ STM32 HAL 平台配置（仅模式 1 生效） ------------------ */
#if (VOFA_PORT_MODE == VOFA_PORT_STM32_HAL)

/* 声明串口句柄的头文件：CubeMX 分文件生成时为 "usart.h"，单文件时可改为 "main.h" */
#include "usart.h"

/* ★ 换串口只需改这里（例如 huart1 / huart2 / huart3） */
#define VOFA_UART_HANDLE huart1

/* 发送方式选择：
 *   VOFA_TX_MODE_POLLING : 阻塞发送（默认，CubeMX 无需额外配 DMA/中断，拿来即用）
 *   VOFA_TX_MODE_DMA     : DMA 非阻塞发送（高刷新率 FOC 推荐，需开启 TX DMA 与串口中断）
 *   VOFA_TX_MODE_IT      : 中断非阻塞发送（需开启串口全局中断）
 */
#define VOFA_TX_MODE_POLLING 0U
#define VOFA_TX_MODE_DMA 1U
#define VOFA_TX_MODE_IT 2U

#define VOFA_TX_MODE VOFA_TX_MODE_POLLING

/* 阻塞发送超时时间 (ms)，仅 VOFA_TX_MODE_POLLING 生效 */
#define VOFA_UART_TIMEOUT_MS 10U

#endif /* VOFA_PORT_STM32_HAL */

    /* ============================================================================
     *                           二、状态码与移植接口类型
     * ========================================================================== */

    typedef enum
    {
        VOFA_OK = 0,    /* 发送成功（或已成功启动 DMA/中断传输） */
        VOFA_SKIPPED,   /* 未到周期发送时间，本次跳过（不计入丢帧） */
        VOFA_BUSY,      /* 上一帧仍在发送中，本帧丢弃（保护静态发送缓冲） */
        VOFA_ERR_PARAM, /* 参数非法（空指针、通道数为 0 或超出上限） */
        VOFA_ERR_TX     /* 底层串口发送失败或未配置发送接口 */
    } Vofa_Status_t;

    /* 底层发送回调：成功返回 0，失败返回非 0 */
    typedef int (*Vofa_SendBytesFn)(const uint8_t *data, uint16_t len);
    /* 底层忙状态查询回调：忙返回 1，空闲返回 0（阻塞发送可填 NULL） */
    typedef uint8_t (*Vofa_IsBusyFn)(void);
    /* 毫秒时间戳回调：返回单调递增 ms 计数（不使用周期发送可填 NULL） */
    typedef uint32_t (*Vofa_GetTickMsFn)(void);

    typedef struct
    {
        Vofa_SendBytesFn send_bytes; /* 必填：串口/USB 字节流发送函数 */
        Vofa_IsBusyFn is_busy;       /* 可选：非阻塞发送忙检测，NULL 表示始终空闲 */
        Vofa_GetTickMsFn get_tick;   /* 可选：毫秒时基，用于 *_Period 限速发送 */
    } Vofa_Port_t;

    /* ============================================================================
     *                              三、调试统计计数
     * ========================================================================== */

    extern volatile uint32_t Vofa_TxCount;   /* 成功发送帧数 */
    extern volatile uint32_t Vofa_DropCount; /* 因忙或底层错误丢弃的帧数 */

    void Vofa_ResetStats(void);

    /* ============================================================================
     *                              四、对外 API 接口
     * ========================================================================== */

    /**
     * @brief  运行时绑定/切换底层发送接口（可选）
     * @note   默认已绑定编译期配置的平台接口，无需调用即可直接使用。
     *         若要在代码中动态切换串口/USB，或在不修改 Vofa.c 的前提下移植到新平台，
     *         调用本函数注册回调即可；传入 NULL 可恢复编译期默认接口。
     */
    void Vofa_RegisterPort(const Vofa_Port_t *port);

    /**
     * @brief  按 JustFloat 协议立即发送一组浮点通道数据（VOFA+ 上位机选 JustFloat）
     * @param  data   浮点数组指针
     * @param  ch_num 通道数量（1 ~ VOFA_MAX_CHANNELS）
     */
    Vofa_Status_t Vofa_JustFloat_Send(const float *data, uint8_t ch_num);

    /**
     * @brief  按 JustFloat 协议定周期发送（适合直接放进 while(1) 主循环）
     * @param  data      浮点数组指针
     * @param  ch_num    通道数量（1 ~ VOFA_MAX_CHANNELS）
     * @param  period_ms 最小发送间隔 (ms)，例如 5 表示最高 200Hz；传 0 表示不限速
     */
    Vofa_Status_t Vofa_JustFloat_SendPeriod(const float *data, uint8_t ch_num, uint32_t period_ms);

    /**
     * @brief  通道缓存方式：设置单个通道值（适合在不同模块中分别写入各通道）
     * @param  ch_idx 通道下标（0 ~ VOFA_MAX_CHANNELS - 1）
     * @param  value  浮点数值
     */
    Vofa_Status_t Vofa_SetChannel(uint8_t ch_idx, float value);

    /**
     * @brief  将已写入缓存的前 ch_num 个通道按 JustFloat 协议立即发送
     */
    Vofa_Status_t Vofa_SendChannels(uint8_t ch_num);

    /**
     * @brief  将已写入缓存的前 ch_num 个通道按 JustFloat 协议定周期发送
     */
    Vofa_Status_t Vofa_SendChannelsPeriod(uint8_t ch_num, uint32_t period_ms);

    /**
     * @brief  RawData 协议：直接发送原始字节流
     * @note   若使用 DMA/中断非阻塞模式，调用方需保证 data 缓冲区在发送完成前保持有效。
     */
    Vofa_Status_t Vofa_RawData_Send(const uint8_t *data, uint16_t len);

#if (VOFA_ENABLE_FIREWATER)
    /**
     * @brief  FireWater 文本协议：将浮点数组格式化为 "v0,v1,...\r\n" 发送
     */
    Vofa_Status_t Vofa_FireWater_Send(const float *data, uint8_t ch_num);

    /**
     * @brief  FireWater 文本协议：printf 风格格式化发送（需自带结尾 '\n'）
     */
    Vofa_Status_t Vofa_FireWater_Printf(const char *fmt, ...);
#endif

    /* ============================================================================
     *                        五、单行快捷发送宏（标准 C99）
     *  使用示例：
     *    VOFA_SEND(g_elec_angle, pid_error, g_uq_out);
     *    VOFA_SEND_PERIOD(5U, ccrA, ccrB, ccrC, pid_error, g_uq_out);
     * ========================================================================== */

#define VOFA_SEND(...)                                              \
    do                                                              \
    {                                                               \
        const float _vofa_vals[] = {__VA_ARGS__};                   \
        (void)Vofa_JustFloat_Send(                                  \
            _vofa_vals,                                             \
            (uint8_t)(sizeof(_vofa_vals) / sizeof(_vofa_vals[0]))); \
    } while (0)

#define VOFA_SEND_PERIOD(period_ms, ...)                           \
    do                                                             \
    {                                                              \
        const float _vofa_vals[] = {__VA_ARGS__};                  \
        (void)Vofa_JustFloat_SendPeriod(                           \
            _vofa_vals,                                            \
            (uint8_t)(sizeof(_vofa_vals) / sizeof(_vofa_vals[0])), \
            (period_ms));                                          \
    } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __VOFA_H */
