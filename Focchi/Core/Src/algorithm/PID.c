#include "PID.h"

static inline float limit_sat(float Uint, float U_max, float U_min)
{
    float Uout;

    if (Uint <= U_min)
        Uout = U_min;
    else if (Uint >= U_max)
        Uout = U_max;
    else
        Uout = Uint;
    return Uout;
}

void PID_init(PID_Controller *pid, float Kp, float Ki, float Kd, float Ts, float max_output, float min_output, float integral_limit)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->Ts = Ts;
    pid->max_output = max_output;
    pid->min_output = min_output;
    pid->integral_limit = integral_limit;

    PID_reset(pid);
}

void PID_reset(PID_Controller *pid)
{
    pid->output = 0.0f;
    pid->last_error = 0.0f;
    pid->current_error = 0.0f;
    pid->integral = 0.0f;
}

void PI_init(PI_Controller *pi, float Kp, float Ki, float Ts, float max_output, float min_output, float max_integral, float min_integral)
{
    pi->Kp = Kp;
    pi->Ki = Ki;
    pi->Ts = Ts;
    pi->max_output = max_output;
    pi->min_output = min_output;
    pi->max_integral = max_integral;
    pi->min_integral = min_integral;

    PI_reset(pi);
}

void PI_reset(PI_Controller *pi)
{
    pi->target_value = 0.0f;
    pi->output = 0.0f;
    pi->intergral = 0.0f;
}

/* 核心：以"误差"为输入。
   位置环必须先把角度差归一化到 (-180, 180] 再送进来，
   否则 359° -> 1° 会被算成 -358° 的巨大误差。 */
float PID_calculate_error(PID_Controller *pid)
{
    pid->integral += pid->current_error; // 积分累加

    // 积分限幅
    if (pid->integral > pid->integral_limit)
    {
        pid->integral = pid->integral_limit;
    }
    if (pid->integral < -(pid->integral_limit))
    {
        pid->integral = -(pid->integral_limit);
    }

    pid->output = (pid->Kp) * (pid->current_error) + (pid->Ki) * pid->integral * (pid->Ts) + (pid->Kd) * (((pid->current_error) - (pid->last_error)) / pid->Ts); // PID输出

    // 输出限幅
    pid->output = (pid->output) > (pid->max_output) ? (pid->max_output) : (pid->output);
    pid->output = (pid->output) < (pid->min_output) ? (pid->min_output) : (pid->output);

    pid->last_error = pid->current_error;

    return pid->output;
}

void PI_control(PI_Controller *pi)
{
    pi->error = pi->target_value - pi->current_value;

    float p_term = pi->Kp * pi->error;
    float next_int = pi->intergral + pi->Ki * pi->error * pi->Ts;
    float raw_out = p_term + next_int;

    /* 仅在未饱和，或误差能把输出往回拉时才更新积分（抗饱和） */
    if (!((raw_out > pi->max_output && pi->error > 0.0f) ||
          (raw_out < pi->min_output && pi->error < 0.0f)))
    {
        pi->intergral = limit_sat(next_int, pi->max_integral, pi->min_integral);
    }

    pi->output = limit_sat(p_term + pi->intergral, pi->max_output, pi->min_output);
}
