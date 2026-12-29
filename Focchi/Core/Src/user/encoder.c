#include "encoder.h"

volatile float g_current_angle = 0;
volatile float g_last_angle = 0;
volatile float g_machine_angle_offset = 0;

uint16_t encoder_cnt = 0;

static void get_raw_cnt(void)
{
        encoder_cnt = TIM3->CNT;
}

float encoder_get_angle(void)
{
        get_raw_cnt();
        float angle = encoder_cnt * 0.087890625f;
        return angle;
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
