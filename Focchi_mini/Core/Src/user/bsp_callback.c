#include "bsp_callback.h"

/* 定时器中断回调函数 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
        if (htim->Instance == TIM1) // 20KHz
        {

#ifdef CLOSELOOP
                if (current_mode == POSITION)
                {
                        static uint8_t position_cal_time = 0;
                        if (++position_cal_time >= POSITION_CNT)
                        {
                                position_cal_time = 0;
                                position_control(10.0); // 5KHz
                        }
                }

                if (current_mode == VELOCITY)
                {
                        static uint8_t vel_div = 0;
                        vel_div++;

                        if (vel_div >= SPEED_CNT) // 速度环与测速窗口 250Hz（4ms）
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
                FOC_control(g_elec_angle, g_uq_out); // FOC计算 20KHZ
#endif

#ifdef OPENLOOP // 40KHz
                FOC_OpenLoop_Update();
#endif
        }

        else if (htim->Instance == TIM2) // 定时器2中断中调用I2C1中断读取 4KHz
        {
                if (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY)
                {
                        HAL_I2C_Mem_Read_IT(
                            &hi2c1,
                            AS5600_I2C_ADDR,
                            AS5600_REG_ANGLE_H,
                            I2C_MEMADD_SIZE_8BIT,
                            (uint8_t *)angle_data,
                            2);
                }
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

/* I2C采样完成中断处理函数 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
        float current_angle = 0;

        if (hi2c->Instance != I2C1)
                return;
        if (hi2c->Instance == I2C1)
        {
                uint16_t encoder_raw = (uint16_t)((((uint16_t)angle_data[0] << 8) | angle_data[1]) & 0x0FFF);
                current_angle = (float)encoder_raw * 0.087890625f;

                g_current_angle = current_angle; // 送入FOC计算
        }
}

/* I2C总线报错中断处理函数 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
        if (hi2c->Instance == I2C1)
        {
                AS5600_FailCount++;
                if (AS5600_FailCount >= 3)
                        I2C1_ERR = true;
        }
}
