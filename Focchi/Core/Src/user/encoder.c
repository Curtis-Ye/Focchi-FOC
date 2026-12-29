#include "encoder.h"

volatile float g_current_angle = 0;        // 当前角度，全局量
volatile float g_current_velocity = 0;     // 当前速度，全局量
volatile float g_machine_angle_offset = 0; // 机械角预设

int32_t encoder_cnt = 0;
int32_t encoder_last_cnt = 0;

static void encoder_get_raw_cnt(void)
{
        encoder_cnt = (int32_t)TIM3->CNT;
}

float encoder_get_angle(void)
{
        encoder_get_raw_cnt();
        float angle = encoder_cnt * 0.087890625f;
        return angle;
}

float encoder_get_velocity(void) // 初步采用M法测速
{
        static uint8_t vel_inited = 0;
        int32_t current_cnt = encoder_cnt;

        if (!vel_inited)
        {
                vel_inited = 1;
                encoder_last_cnt = current_cnt;
                return 0.0f;
        }

        int32_t temp = current_cnt - encoder_last_cnt;
        encoder_last_cnt = current_cnt;

        // 通用回绕处理（适用于上溢或下溢）
        if (temp > (int32_t)(4096 / 2))
                temp -= (int32_t)4096;
        else if (temp < -(int32_t)(4096 / 2))
                temp += (int32_t)4096;

        float diff = (float)temp * 0.087890625f;
        float velocity = diff * VEL_CAL_FREQ;
        float velocity_fil = low_pass_filter(VEL_FILTER_TS, VEL_FILTER_TAU, velocity);
        return velocity_fil;
}

void encoder_zeroing(void)
{
        /* delay to wait for the power supply voltage to be normal */
        HAL_Delay(1000);

        /* set that there is only a magnetic field on the straight axis. */
        FOC_control(270, OPEN_LOOP_UQ);
        HAL_Delay(300);
        g_machine_angle_offset = 0;

        /* read the angle at this time as the offset angle */
        g_machine_angle_offset = encoder_get_angle();

        /* zero the torque in all directions to release the motor */
        FOC_control(0, 0);
        HAL_Delay(300);
}
