#include "Vofa.h"
#include <stddef.h>
#include <string.h>

#if (VOFA_ENABLE_FIREWATER)
#include <stdarg.h>
#include <stdio.h>
#endif

#if (VOFA_MAX_CHANNELS == 0U) || (VOFA_MAX_CHANNELS > 64U)
#error "VOFA_MAX_CHANNELS must be in range 1..64"
#endif

/* JustFloat 协议固定帧尾：00 00 80 7F（IEEE-754 小端 +Inf） */
#define VOFA_JUSTFLOAT_TAIL_LEN 4U
#define VOFA_TX_BUF_SIZE        ((VOFA_MAX_CHANNELS * 4U) + VOFA_JUSTFLOAT_TAIL_LEN)

/* ============================================================================
 *                       一、平台移植层 (PORTING LAYER)
 *  若 VOFA_PORT_MODE == VOFA_PORT_STM32_HAL：此处已自动适配，无需修改！
 *  若 VOFA_PORT_MODE == VOFA_PORT_CUSTOM   ：只需填入下方 1~3 个短函数即可。
 * ========================================================================== */

#if (VOFA_PORT_MODE == VOFA_PORT_STM32_HAL)

static int vofa_default_send(const uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status;

#if (VOFA_TX_MODE == VOFA_TX_MODE_DMA)
    status = HAL_UART_Transmit_DMA(&VOFA_UART_HANDLE, (uint8_t *)data, len);
#elif (VOFA_TX_MODE == VOFA_TX_MODE_IT)
    status = HAL_UART_Transmit_IT(&VOFA_UART_HANDLE, (uint8_t *)data, len);
#else /* VOFA_TX_MODE_POLLING */
    status = HAL_UART_Transmit(&VOFA_UART_HANDLE, (uint8_t *)data, len, VOFA_UART_TIMEOUT_MS);
#endif

    return (status == HAL_OK) ? 0 : -1;
}

static uint8_t vofa_default_is_busy(void)
{
#if (VOFA_TX_MODE == VOFA_TX_MODE_DMA) || (VOFA_TX_MODE == VOFA_TX_MODE_IT)
    /* 只检查 gState（发送/全局状态），避免全双工接收时误判为发送忙 */
    return (VOFA_UART_HANDLE.gState != HAL_UART_STATE_READY) ? 1U : 0U;
#else
    return 0U;
#endif
}

static uint32_t vofa_default_get_tick(void)
{
    return HAL_GetTick();
}

#elif (VOFA_PORT_MODE == VOFA_PORT_CUSTOM)

/*
 * 【通用芯片移植区】移植到非 STM32 HAL 平台时，在此处包含串口头文件并实现发送函数：
 *
 * 1) STM32 LL / 标准库轮询示例：
 *    for (uint16_t i = 0; i < len; i++) {
 *        while (!LL_USART_IsActiveFlag_TXE(USART1)) {}
 *        LL_USART_TransmitData8(USART1, data[i]);
 *    }
 *    return 0;
 *
 * 2) GD32 固件库轮询示例：
 *    for (uint16_t i = 0; i < len; i++) {
 *        usart_data_transmit(USART0, data[i]);
 *        while (RESET == usart_flag_get(USART0, USART_FLAG_TBE)) {}
 *    }
 *    return 0;
 *
 * 3) ESP-IDF (ESP32) 示例：
 *    return (uart_write_bytes(UART_NUM_0, (const char *)data, len) == (int)len) ? 0 : -1;
 *
 * 4) STM32 USB CDC 虚拟串口示例：
 *    return (CDC_Transmit_FS((uint8_t *)data, len) == USBD_OK) ? 0 : -1;
 */
static int vofa_default_send(const uint8_t *data, uint16_t len)
{
    (void)data;
    (void)len;
    /* TODO: 替换为目标芯片的串口发送函数，成功返回 0，失败返回非 0 */
    return -1;
}

static uint8_t vofa_default_is_busy(void)
{
    /* 阻塞发送保持返回 0；若采用 DMA/中断非阻塞发送，请返回 1(忙) / 0(空闲) */
    return 0U;
}

static uint32_t vofa_default_get_tick(void)
{
    /* 若使用 *_Period 周期发送函数，请返回系统毫秒计数；否则可保持返回 0 */
    return 0U;
}

#else
#error "Invalid VOFA_PORT_MODE! Choose VOFA_PORT_STM32_HAL or VOFA_PORT_CUSTOM."
#endif

/* ============================================================================
 *                          二、内部状态与辅助函数
 * ========================================================================== */

volatile uint32_t Vofa_TxCount   = 0U;
volatile uint32_t Vofa_DropCount = 0U;

static Vofa_Port_t s_port = {
    vofa_default_send,
    vofa_default_is_busy,
    vofa_default_get_tick
};

static const uint8_t s_jf_tail[VOFA_JUSTFLOAT_TAIL_LEN] = { 0x00U, 0x00U, 0x80U, 0x7FU };

/* 静态发送缓冲：DMA/中断模式下串口外设直接从此地址读取，不依赖调用栈 */
static uint8_t  s_tx_buf[VOFA_TX_BUF_SIZE];
static float    s_ch_buf[VOFA_MAX_CHANNELS];

static uint32_t s_last_tick   = 0U;
static uint8_t  s_tick_inited = 0U;

#if (VOFA_ENABLE_FIREWATER)
static char s_fw_buf[VOFA_FIREWATER_BUF_SIZE];
#endif

static uint8_t vofa_is_tx_busy(void)
{
    if (s_port.is_busy != NULL)
    {
        return (s_port.is_busy() != 0U) ? 1U : 0U;
    }
    return 0U;
}

static uint8_t vofa_period_ready(uint32_t period_ms)
{
    uint32_t now;

    if ((period_ms == 0U) || (s_port.get_tick == NULL))
    {
        return 1U;
    }

    now = s_port.get_tick();
    if (s_tick_inited == 0U)
    {
        s_tick_inited = 1U;
        s_last_tick   = now;
        return 1U;
    }

    if ((uint32_t)(now - s_last_tick) < period_ms)
    {
        return 0U;
    }

    s_last_tick = now;
    return 1U;
}

static void vofa_pack_justfloat(uint8_t *dst, const float *data, uint8_t ch_num)
{
    uint16_t payload_len = (uint16_t)((uint16_t)ch_num * 4U);

#if (VOFA_BIG_ENDIAN)
    uint8_t i;
    uint8_t raw[4];

    for (i = 0U; i < ch_num; i++)
    {
        memcpy(raw, &data[i], 4U);
        dst[(uint16_t)i * 4U + 0U] = raw[3];
        dst[(uint16_t)i * 4U + 1U] = raw[2];
        dst[(uint16_t)i * 4U + 2U] = raw[1];
        dst[(uint16_t)i * 4U + 3U] = raw[0];
    }
#else
    memcpy(dst, data, (size_t)payload_len);
#endif

    memcpy(&dst[payload_len], s_jf_tail, VOFA_JUSTFLOAT_TAIL_LEN);
}

/* ============================================================================
 *                              三、对外 API 实现
 * ========================================================================== */

void Vofa_ResetStats(void)
{
    Vofa_TxCount   = 0U;
    Vofa_DropCount = 0U;
    s_tick_inited  = 0U;
    s_last_tick    = 0U;
}

void Vofa_RegisterPort(const Vofa_Port_t *port)
{
    if (port == NULL)
    {
        s_port.send_bytes = vofa_default_send;
        s_port.is_busy    = vofa_default_is_busy;
        s_port.get_tick   = vofa_default_get_tick;
    }
    else
    {
        s_port = *port;
    }
}

Vofa_Status_t Vofa_JustFloat_Send(const float *data, uint8_t ch_num)
{
    uint16_t frame_len;

    if ((data == NULL) || (ch_num == 0U) || (ch_num > VOFA_MAX_CHANNELS))
    {
        return VOFA_ERR_PARAM;
    }

    if (s_port.send_bytes == NULL)
    {
        Vofa_DropCount++;
        return VOFA_ERR_TX;
    }

    /* 先判忙再写 s_tx_buf，防止覆盖 DMA/中断正在发送的数据 */
    if (vofa_is_tx_busy() != 0U)
    {
        Vofa_DropCount++;
        return VOFA_BUSY;
    }

    vofa_pack_justfloat(s_tx_buf, data, ch_num);
    frame_len = (uint16_t)(((uint16_t)ch_num * 4U) + VOFA_JUSTFLOAT_TAIL_LEN);

    if (s_port.send_bytes(s_tx_buf, frame_len) == 0)
    {
        Vofa_TxCount++;
        return VOFA_OK;
    }

    Vofa_DropCount++;
    return VOFA_ERR_TX;
}

Vofa_Status_t Vofa_JustFloat_SendPeriod(const float *data, uint8_t ch_num, uint32_t period_ms)
{
    if (vofa_period_ready(period_ms) == 0U)
    {
        return VOFA_SKIPPED;
    }

    return Vofa_JustFloat_Send(data, ch_num);
}

Vofa_Status_t Vofa_SetChannel(uint8_t ch_idx, float value)
{
    if (ch_idx >= VOFA_MAX_CHANNELS)
    {
        return VOFA_ERR_PARAM;
    }

    s_ch_buf[ch_idx] = value;
    return VOFA_OK;
}

Vofa_Status_t Vofa_SendChannels(uint8_t ch_num)
{
    return Vofa_JustFloat_Send(s_ch_buf, ch_num);
}

Vofa_Status_t Vofa_SendChannelsPeriod(uint8_t ch_num, uint32_t period_ms)
{
    return Vofa_JustFloat_SendPeriod(s_ch_buf, ch_num, period_ms);
}

Vofa_Status_t Vofa_RawData_Send(const uint8_t *data, uint16_t len)
{
    if ((data == NULL) || (len == 0U))
    {
        return VOFA_ERR_PARAM;
    }

    if (s_port.send_bytes == NULL)
    {
        Vofa_DropCount++;
        return VOFA_ERR_TX;
    }

    if (vofa_is_tx_busy() != 0U)
    {
        Vofa_DropCount++;
        return VOFA_BUSY;
    }

    if (s_port.send_bytes(data, len) == 0)
    {
        Vofa_TxCount++;
        return VOFA_OK;
    }

    Vofa_DropCount++;
    return VOFA_ERR_TX;
}

#if (VOFA_ENABLE_FIREWATER)

Vofa_Status_t Vofa_FireWater_Send(const float *data, uint8_t ch_num)
{
    uint8_t  i;
    uint16_t offset = 0U;
    int      n;

    if ((data == NULL) || (ch_num == 0U) || (ch_num > VOFA_MAX_CHANNELS))
    {
        return VOFA_ERR_PARAM;
    }

    if (s_port.send_bytes == NULL)
    {
        Vofa_DropCount++;
        return VOFA_ERR_TX;
    }

    if (vofa_is_tx_busy() != 0U)
    {
        Vofa_DropCount++;
        return VOFA_BUSY;
    }

    for (i = 0U; i < ch_num; i++)
    {
        size_t remain = (size_t)(VOFA_FIREWATER_BUF_SIZE - offset);

        if (i + 1U < ch_num)
        {
            n = snprintf(&s_fw_buf[offset], remain, "%.3f,", (double)data[i]);
        }
        else
        {
            n = snprintf(&s_fw_buf[offset], remain, "%.3f\r\n", (double)data[i]);
        }

        if ((n < 0) || ((size_t)n >= remain))
        {
            Vofa_DropCount++;
            return VOFA_ERR_PARAM;
        }

        offset = (uint16_t)(offset + (uint16_t)n);
    }

    if (s_port.send_bytes((const uint8_t *)s_fw_buf, offset) == 0)
    {
        Vofa_TxCount++;
        return VOFA_OK;
    }

    Vofa_DropCount++;
    return VOFA_ERR_TX;
}

Vofa_Status_t Vofa_FireWater_Printf(const char *fmt, ...)
{
    va_list  args;
    int      n;
    uint16_t len;

    if (fmt == NULL)
    {
        return VOFA_ERR_PARAM;
    }

    if (s_port.send_bytes == NULL)
    {
        Vofa_DropCount++;
        return VOFA_ERR_TX;
    }

    if (vofa_is_tx_busy() != 0U)
    {
        Vofa_DropCount++;
        return VOFA_BUSY;
    }

    va_start(args, fmt);
    n = vsnprintf(s_fw_buf, sizeof(s_fw_buf), fmt, args);
    va_end(args);

    if (n <= 0)
    {
        Vofa_DropCount++;
        return VOFA_ERR_PARAM;
    }

    len = ((size_t)n >= sizeof(s_fw_buf))
              ? (uint16_t)(sizeof(s_fw_buf) - 1U)
              : (uint16_t)n;

    if (s_port.send_bytes((const uint8_t *)s_fw_buf, len) == 0)
    {
        Vofa_TxCount++;
        return VOFA_OK;
    }

    Vofa_DropCount++;
    return VOFA_ERR_TX;
}

#endif /* VOFA_ENABLE_FIREWATER */
