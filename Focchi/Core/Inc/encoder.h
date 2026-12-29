#ifndef __ENCODER__H
#define __ENCODER__H

#include "stdint.h"
#include "tim.h"
#include "filter.h"

extern volatile float g_current_angle;
extern volatile float g_current_velocity;
extern volatile float g_machine_angle_offset;

extern int32_t encoder_cnt;
extern int32_t encoder_last_cnt;

float encoder_get_angle(void);
float encoder_get_velocity(void);
void encoder_zeroing(void);

#endif
