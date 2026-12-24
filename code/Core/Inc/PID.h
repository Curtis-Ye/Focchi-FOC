#ifndef __PID_H
#define __PID_H

typedef struct
{
    float Kp;
    float Ki;
    float Kd;

    float Ts;

    float current_value;
    float target_value;

    float last_error;
    float current_error;
    float integral;

    float output;
    float max_output;
    float min_output;

    float integral_limit;

} PID_Controller;

typedef struct
{
    float Kp;
    float Ki;

    float Ts;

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

float PID_calculate_error(PID_Controller *pid); /* 直接以"误差"为输入，位置环用这个（需要调用方先把角度差归一化到 (-180,180]） */
void PID_init(PID_Controller *pid, float Kp, float Ki, float Kd, float Ts, float max_output, float min_output, float integral_limit);
void PID_reset(PID_Controller *pid);
void PI_control(PI_Controller *pi);
void PI_reset(PI_Controller *pi);
void PI_init(PI_Controller *pi, float Kp, float Ki, float Ts, float max_output, float min_output, float max_integral, float min_integral);
#endif
