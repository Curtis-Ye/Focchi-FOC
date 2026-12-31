#include "bsp_callback.h"

/* 定时器中断回调函数 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
        if (htim->Instance == TIM1) // 20KHz
        {

#ifdef CLOSELOOP
                g_current_angle = encoder_get_angle(); // 获取当前角度 20KHz

                static uint8_t last_mode = 0xFF;
                if (current_mode != last_mode) // 模式切换保护处理
                {
                        last_mode = current_mode;
                        PID_reset(&pos_pid);
                        PI_reset(&vel_pi);
                        g_uq_out = 0;
                }
                static uint8_t div = 0;
                if (++div >= VEL_CAL_CNT) // 获取当前速度 1KHz
                {
                        div = 0;
                        g_current_velocity = encoder_get_velocity();
                }

                if (current_mode == POSITION)
                {
                        static uint8_t position_cal_time = 0;

                        if (++position_cal_time >= POSITION_CNT)
                        {
                                position_cal_time = 0;
                                position_control(10.0f); // 200Hz
                        }
                }

                else if (current_mode == VELOCITY)
                {
                        static uint8_t vel_div = 0;
                        vel_div++;

                        if (vel_div >= VELOCITY_CNT) // 速度环与测速窗口 250Hz（4ms）
                        {
                                vel_div = 0;
                                velocity_control(test_velocity);
                        }
                }

                g_elec_angle = (g_current_angle - g_machine_angle_offset) * (float)POLE_PAIRS;
                while (g_elec_angle >= 360.0f)
                        g_elec_angle -= 360.0f;
                while (g_elec_angle < 0.0f)
                        g_elec_angle += 360.0f;
                foc_control(g_elec_angle, g_uq_out); // FOC计算 20KHZ
#endif

#ifdef OPENLOOP // 40KHz
                FOC_OpenLoop_Update();
#endif
        }
}

/* 按键中断回调函数 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
        if (GPIO_Pin == GPIO_PIN_4)
        {
                // PA4 按键触发中断
        }
        else if (GPIO_Pin == GPIO_PIN_5)
        {
                // PA4 按键触发中断
        }
}
