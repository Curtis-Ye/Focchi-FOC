#include "Vofa.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

/* 发送缓冲和浮点帧共用同一块内存：写 ch[]，tail 固定，再按字节发给 USB */
typedef union
{
    struct
    {
        float    ch[VOFA_CH_NUM];
        uint32_t tail;
    } f;
    uint8_t bytes[VOFA_FRAME_LEN];
} VofaFrame_Typedef;

static VofaFrame_Typedef s_tx;
static float   s_snap[VOFA_CH_NUM];
static uint8_t s_new = 0U;

volatile uint32_t Vofa_TxCount   = 0;
volatile uint32_t Vofa_DropCount = 0;

/* 未枚举或上一包还没发完时不能写 s_tx，否则会改到正在传输的数据 */
static uint8_t vofa_usb_ready(void)
{
    USBD_CDC_HandleTypeDef *hcdc;

    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
        return 0U;

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (!hcdc)
        return 0U;

    return (hcdc->TxState == 0U) ? 1U : 0U;
}

void Vofa_Send_Task(void)
{
    static uint32_t tick = 0;

    if ((HAL_GetTick() - tick) < VOFA_PERIOD_MS)
        return;
    tick = HAL_GetTick();

    /* 关中断取快照，保证 5 个通道是同一时刻的值 */
    __disable_irq();
    s_snap[0] = test_velocity;          /* 0 速度目标  °/s */
    s_snap[1] = g_velocity;             /* 1 速度反馈  °/s */
    s_snap[2] = g_current_angle;        /* 2 位置反馈  °   */
    s_snap[3] = pid_error;              /* 3 当前环误差     */
    s_snap[4] = (float)g_uq_out;        /* 4 Uq 输出        */
    __enable_irq();

    s_new = 1U;
}

void Vofa_Data_Process(void)
{
    uint8_t i;

    if (!s_new)
        return;

    if (!vofa_usb_ready())
    {
        s_new = 0U;
        Vofa_DropCount++;
        return;
    }

    for (i = 0U; i < VOFA_CH_NUM; i++)
        s_tx.f.ch[i] = s_snap[i];
    s_tx.f.tail = 0x7F800000UL;         /* 小端存成 00 00 80 7F */
    s_new = 0U;

    if (CDC_Transmit_FS(s_tx.bytes, VOFA_FRAME_LEN) == USBD_OK)
        Vofa_TxCount++;
    else
        Vofa_DropCount++;
}
