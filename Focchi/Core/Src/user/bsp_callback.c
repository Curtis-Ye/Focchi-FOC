#include "bsp_callback.h"

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
        if (hadc->Instance == ADC1)
        {
#ifdef CLOSELOOP

                g_current_angle = encoder_get_angle();

                /* 1. 先算电角度 */
                g_elec_angle = (g_current_angle - g_machine_angle_offset) * (float)POLE_PAIRS;
                while (g_elec_angle >= 360.0f)
                        g_elec_angle -= 360.0f;
                while (g_elec_angle < 0.0f)
                        g_elec_angle += 360.0f;

                /* 2. 采电流并变换到 dq（无论哪个模式都能实时监控 id/iq） */
                Three_phase_current i_abc = get_three_phase_current();
                current_dq = get_dq_current(&i_abc, angle_reverse(g_elec_angle));

                /* 3. 模式切换清零 */
                static uint8_t last_mode = 0xFF;
                if (current_mode != last_mode)
                {
                        last_mode = current_mode;
                        PID_reset(&pos_pid);
                        PI_reset(&vel_pi);
                        PI_reset(&id_pi);
                        PI_reset(&iq_pi);
                        g_uq_out = 0;
                        g_ud_out = 0;
                }

                /* 4. 速度计算（1 kHz） */
                static uint8_t div = 0;
                if (++div >= VEL_CAL_CNT)
                {
                        div = 0;
                        g_current_velocity = encoder_get_velocity();
                }

                /* 5. 各环控制（独立的 if / else if，不要挂在模式切换的 if 后面） */
                if (current_mode == POSITION)
                {
                        static uint8_t position_cal_time = 0;
                        if (++position_cal_time >= POSITION_CNT)
                        {
                                position_cal_time = 0;
                                m_position_control(10.0f); // 200 Hz
                        }
                        g_ud_out = 0;
                }
                else if (current_mode == VELOCITY)
                {
                        static uint8_t vel_div = 0;
                        if (++vel_div >= VELOCITY_CNT)
                        {
                                vel_div = 0;
                                m_velocity_control(test_velocity); // 250 Hz
                        }
                        g_ud_out = 0;
                }
                else if (current_mode == CURRENT)
                {
                        m_current_control(test_iq); // 10 kHz，不分频
                }

                /* 6. 输出 PWM */
                foc_control(g_elec_angle, g_uq_out, g_ud_out);
#endif

#ifdef OPENLOOP // 40KHz
                foc_openloop_update();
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
