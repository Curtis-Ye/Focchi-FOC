#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"
#include "usbd_cdc_if.h"

/* JustFloat: N 个 float + 4 字节帧尾 00 00 80 7F，每帧 (N+1)*4 字节 */
#define VOFA_CH_NUM    5U
#define VOFA_FRAME_LEN ((VOFA_CH_NUM + 1U) * 4U)

/* 发送节拍，单位 ms（5 = 200 Hz） */
#define VOFA_PERIOD_MS 5U

extern volatile uint32_t Vofa_TxCount;  /* 成功发送帧数 */
extern volatile uint32_t Vofa_DropCount; /* 因 USB 忙/未枚举丢掉的帧数 */

void Vofa_Send_Task(void);   /* 采样，内部限速 */
void Vofa_Data_Process(void); /* 组帧并发送，非阻塞 */

#endif
