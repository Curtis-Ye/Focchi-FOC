#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "main.h"

/*----工作模式选择：开环/闭环----*/

// #define OPENLOOP
#define CLOSELOOP

/*----三种模式：普通SPWM，经典SVPWM，进阶SVPWM。只能开启其中一个模式!----*/

// #define SPWM
// #define SVPWM_CLASSIC
#define SVPWM_ADVANCED

#define FOC_TIM htim1 // 产生调制波的定时器

#define CURRENT_MODE POSITION // 当前电机运行模式。可选项：POSITION位置模式，VELOCITY速度模式，TORQUE力矩模式

#define POLE_PAIRS 10 // 电机极对数

#define FOC_ISR_FREQ 20000.0f // TIM1更新中断频率 20kHz

#define FOC_OPENLOOP_FREQ 20000.0f // 开环模式控制频率20kHz

#define VEL_CAL_CNT 2 // 速度计算分频系数（20kHz / 2 = 10kHz）

#define VEL_CAL_FREQ (FOC_ISR_FREQ / (float)VEL_CAL_CNT) // 速度计算频率 10kHz

#define VELOCITY_CNT 80 // 速度环分频系数

#define POSITION_CNT 100 // 位置环分频系数

#define VEL_FILTER_TS (1.0f / VEL_CAL_FREQ) // 速度采样周期 Ts（s）

#define VEL_FILTER_TAU 0.005f // 滤波时间常数 tau（5ms，截止频率约 31.8Hz）

#define OPEN_LOOP_UQ 4000 // 开环控制Uq

#define UQ_MAX 15000.0f // Uq 上限。满幅 32767 会让占空比顶到 99.9%，自举电容来不及充电

#define POS_UQ_MAX 15000.0f // 位置环Uq限幅

#define VEL_UQ_MAX 12000.0f // 速度环Uq限幅

#define KEY1 GPIO_PIN_4 // 用户自定义按键，根据实际引脚配置
#define KEY2 GPIO_PIN_5

#endif
