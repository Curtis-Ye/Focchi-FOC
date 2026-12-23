#ifndef __PID_H
#define __PID_H

#define TS 0.001

typedef struct PID
{
    float Kp;
    float Ki;
    float Kd;

    float last_error;
    float current_error;
    float sum_error;

    float output;
    float max_output;
    float min_output;

    float integral_limit;

} PID;

typedef struct
{
    float Kp;
    float Ki;

    float current_value;
    float target_value;
    float error;

    float intergral;
    float output;
    float max_output;
    float min_output;
    float max_integral;
    float min_integral;

} PI_Controller;

float PID_calculate(PID *pid, float current_value, float target_value);
/* 直接以"误差"为输入，位置环用这个（需要调用方先把角度差归一化到 (-180,180]） */
float PID_calculate_error(PID *pid, float error);
void PID_init(PID *pid, float Kp, float Ki, float Kd, float max_output, float min_output, float integral_limit);
void PID_reset(PID *pid);
void PI_control(PI_Controller *pi);
void PI_reset(PI_Controller *pi);
void PI_init(PI_Controller *pi, float Kp, float Ki, float max_output, float min_output, float max_integral, float min_integral);
#endif
