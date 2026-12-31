#ifndef __SENSOR__H
#define __SENSOR__H

#include "adc.h"
#include "foc_math.h"

#define I_BASE_A 37.5f // = (ADC_VREF/2)/SENSOR_SENS, Q15 满量程对应电流

typedef struct
{
    int16_t ia, ib, ic;
} Three_phase_current;

extern uint16_t raw_data_buffer[2];
extern ParkTrans current_dq;

void current_offset_calibrate(void);
Three_phase_current get_three_phase_current(void);
ParkTrans get_dq_current(Three_phase_current *c, uint16_t angle);

#endif
