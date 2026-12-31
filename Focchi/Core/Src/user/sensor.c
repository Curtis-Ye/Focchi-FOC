#include "sensor.h"
#include "adc.h"

/* ADC的采样范围0~4095，Q15范围：-32768~32768
   整体流程：ia/ib → clarke → park(角度) → id/iq → PI → Ud/Uq → 现有的 park_inverse/SVPWM
*/

uint16_t raw_data_buffer[2] = {0};
int32_t offset_a = 2048, offset_b = 2048;
ParkTrans current_dq = {0};

void current_offset_calibrate(void)
{
    int32_t sa = 0, sb = 0;
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
    for (int i = 0; i < 1024; i++)
    {
        while (!__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOC))
        {
        }
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
        sa += (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        sb += (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    }
    offset_a = sa >> 10;
    offset_b = sb >> 10;
}

Three_phase_current get_three_phase_current(void)
{
    Three_phase_current c = {0};
    raw_data_buffer[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    raw_data_buffer[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);

    int32_t da = (int32_t)raw_data_buffer[0] - offset_a;
    int32_t db = (int32_t)raw_data_buffer[1] - offset_b;
    c.ia = sat_q15(da * 16);
    c.ib = sat_q15(db * 16);
    c.ic = sat_q15(-(int32_t)c.ia - c.ib);
    return c;
}

ParkTrans get_dq_current(Three_phase_current *c, uint16_t angle)
{
    ClarkeTrans ct = clarke_trans(c->ia, c->ib); // 克拉克变换
    ParkTrans pt = park_trans(&ct, angle);       // 帕克变换
    return pt;
}
