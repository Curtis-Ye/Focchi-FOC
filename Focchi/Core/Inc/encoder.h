#ifndef __ENCODER__H
#define __ENCODER__H

#include "stdint.h"
#include "tim.h"

extern volatile float g_current_angle;
extern volatile float g_last_angle;
extern volatile float g_machine_angle_offset;
extern uint16_t encoder_cnt;

float encoder_get_angle(void);
void encoder_zeroing(void);

#endif
