#include "control.h"

/* ============================ 全局量 ============================ */

PID_Controller pos_pid;
PI_Controller vel_pi;
PI_Controller id_pi;
PI_Controller iq_pi;
Three_phase_current i_abc;

volatile uint8_t current_mode = 0;  /* 当前运行模式 */
volatile float g_elec_angle = 0.0f; /* 换算后的电角度，0 ~ 360° */
volatile float pid_error = 0.0f;
int16_t g_uq_out = 0;
int16_t g_ud_out = 0;
volatile float test_position = 0.0f; /* 调试位置，单位：° */
volatile float test_velocity = 0.0f; /* 调试速度，单位：RPM */
volatile float test_iq = 0.0f;       /* 目标 q 轴电流，单位 A */

/* Uq 输出方向符号：1 或 -1，调试器可实时改。 */
volatile int8_t uq_sign = 1;

/* ============================ 内部函数 ============================ */

/* 角度差归一化到 (-180, 180]
   角度是圆周量：电机在 359°、目标 1° 时，真实误差是 +2° 而不是 -358°。
   不做这一步，电机会"绕远路"反向转 358°，或者来回震荡。 */
static float angle_error(float target, float current)
{
    float e = target - current;
    while (e > 180.0f)
        e -= 360.0f;
    while (e <= -180.0f)
        e += 360.0f;
    return e;
}

/* float -> int16_t 的正确姿势：先限幅，再四舍五入
   1) 必须先限幅：C 标准里 float 转整数时若值超出目标范围是"未定义行为"，
      不是"截断成边界值"。
   2) 四舍五入：直接 (int16_t) 是向零截断，会带来固定的 -0.5 LSB 系统偏差。 */
static int16_t uq_from_float(float uq)
{
    if (uq > UQ_MAX)
        uq = UQ_MAX;
    if (uq < -UQ_MAX)
        uq = -UQ_MAX;

    return (int16_t)((uq >= 0.0f) ? (uq + 0.5f) : (uq - 0.5f));
}

/* ============================ 对外接口 ============================ */

/*---- PID 只在启动时初始化一次。----*/
void position_control_init(void)
{
    PID_init(&pos_pid,
             /*Kp*/ 25.0f,
             /*Ki*/ 80.0f,
             /*Kd*/ 0.0f,
             /*Ts*/ 0.005f,
             /*max_output*/ UQ_MAX,
             /*min_output*/ -UQ_MAX,
             /*integral_limit*/ 1000.0f);
}

void m_position_control(float target_angle)
{
    /* 位置环：误差先归一化，再交给 PID */
    pos_pid.current_value = g_current_angle;
    pos_pid.target_value = target_angle;
    pid_error = angle_error(target_angle, g_current_angle); // 其中g_current_angle变量由编码器读取，定义在编码器驱动文件内。
    pos_pid.current_error = pid_error;

    float pid_output = PID_calculate_error(&pos_pid);

    /* 力矩方向与 Uq 符号的对应关系是硬件属性，位置环同样要乘 */
    g_uq_out = uq_from_float(pid_output * (float)uq_sign);
}

/* 速度环一般用PI控制，P用来控制响应速度，I用来消除稳态误差，
    D很少用，因为会放大编码器速度测量噪声。 */
void velocity_control_init(void)
{
    PI_init(&vel_pi,
            /*Kp*/ 8.0f,
            /*Ki*/ 10.0f,
            /*Ts*/ 0.004f,
            /*max_output*/ VEL_UQ_MAX,
            /*min_output*/ -VEL_UQ_MAX,
            /*max_integral*/ 12000.0f,
            /*min_integral*/ -12000.0f);
}

void m_velocity_control(float target_velocity)
{
    const float ramp_step = 2.0f; /* 每 4ms 最多变 2 RPM（加速度 500 RPM/s），可按需改 */

    if (vel_pi.target_value < target_velocity - ramp_step)
        vel_pi.target_value += ramp_step;
    else if (vel_pi.target_value > target_velocity + ramp_step)
        vel_pi.target_value -= ramp_step;
    else
        vel_pi.target_value = target_velocity;

    vel_pi.current_value = g_current_velocity;
    PI_control(&vel_pi);
    float pid_output = vel_pi.output;

    g_uq_out = uq_from_float(pid_output * (float)uq_sign);
}

void current_control_init(void)
{
    PI_init(&id_pi,
            /*Kp*/ 0.0f,
            /*Ki*/ 0.0f,
            /*Ts*/ 0.0001f,
            /*max_output*/ CUR_UQ_MAX,
            /*min_output*/ -CUR_UQ_MAX,
            /*max_integral*/ 3000.0f,
            /*min_integral*/ -3000.0f);
    PI_init(&iq_pi,
            /*Kp*/ 0.0f,
            /*Ki*/ 0.0f,
            /*Ts*/ 0.0001f,
            /*max_output*/ CUR_UQ_MAX,
            /*min_output*/ -CUR_UQ_MAX,
            /*max_integral*/ 3000.0f,
            /*min_integral*/ -3000.0f);
}

void m_current_control(float target_iq)
{
    id_pi.target_value = 0.0f;
    id_pi.current_value = (float)current_dq.id * Q15_TO_AMP;

    iq_pi.target_value = target_iq;
    iq_pi.current_value = (float)current_dq.iq * Q15_TO_AMP;

    PI_control(&id_pi);
    PI_control(&iq_pi);

    g_ud_out = uq_from_float(id_pi.output);
    g_uq_out = uq_from_float(iq_pi.output * (float)uq_sign);
}
