#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "main.h"

/**   STM32F103CBT6 GPIO Configuration
 *
    PB6      ------> I2C1_SCL
    PB7      ------> I2C1_SDA

    PB10     ------> I2C2_SCL
    PB11     ------> I2C2_SDA

    PA8      ------> TIM1_CH1
    PA9      ------> TIM1_CH2
    PA10     ------> TIM1_CH3

    PA2      ------> USART2_TX
    PA3      ------> USART2_RX

    PA7      ------> ADC1_IN7
    PB0      ------> ADC1_IN8
    PB1      ------> ADC1_IN9

    PA15     ------> DRV8313 EN 驱动默认使能

    PA1      ------> LED 烧录成功后默认点亮，用于指示程序是否成功烧录运行

    PA4      ------> KEY1
    PA5      ------> KEY2
*/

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

#define FOC_OPENLOOP_FREQ 20000.0f // 开环模式控制频率20kHz

#define OPEN_LOOP_UQ 4000 // 开环控制Uq

#define SPEED_CNT 80 // 速度环分频系数

#define POSITION_CNT 100 // 位置环分频系数

#define UQ_MAX 15000.0f // Uq 上限。满幅 32767 会让占空比顶到 99.9%，自举电容来不及充电

#define POS_UQ_MAX 15000.0f // 位置环Uq限幅

#define VEL_UQ_MAX 12000.0f // 速度环Uq限幅

#define KEY1 GPIO_PIN_4 // 用户自定义按键，根据实际引脚配置
#define KEY2 GPIO_PIN_5

#endif
