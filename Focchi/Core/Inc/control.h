#ifndef __CONTROL_H
#define __CONTROL_H

#include "foc.h"
#include "pid.h"
#include "filter.h"
#include "config.h"
#include "encoder.h"
#include "sensor.h"

#define Q15_TO_AMP (I_BASE_A / 32768.0f)

typedef enum
{
   POSITION,
   VELOCITY,
   CURRENT
} Mode;

typedef struct
{
   int16_t id, iq;
} DQ;

/* 调试用，可直接在调试器里观察
   注意：所有跨文件共享的变量只在这里声明一次，任何 .c 都不要另写 extern，
   否则类型写错时编译器和链接器都不会报错（float / uint16_t 踩过坑）。 */
extern PID_Controller pos_pid;
extern PI_Controller vel_pi;
extern PI_Controller id_pi;
extern PI_Controller iq_pi;
extern Three_phase_current i_abc;

extern volatile uint8_t current_mode;
extern volatile float g_elec_angle; /* 电角度 0~360 */
extern volatile float pid_error;    /* 归一化后的角度误差 */
extern int16_t g_uq_out;            /* 送给 FOC 的 Uq */
extern int16_t g_ud_out;
extern volatile int8_t uq_sign; /* Uq 方向符号：1 / -1，调试器可实时改 */
extern volatile float test_position;
extern volatile float test_velocity;
extern volatile float test_iq;

void position_control_init(void); /* 上电调用一次 */
void m_position_control(float target_angle);
void velocity_control_init(void);
void m_velocity_control(float target_velocity); /* 速度反馈由调用方每周期测一次后传入 */
void current_control_init(void);
void m_current_control(float target_iq);

#endif
