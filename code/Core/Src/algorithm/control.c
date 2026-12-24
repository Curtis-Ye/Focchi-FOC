#include "control.h"

/* ============================ 全局量 ============================ */

PID_Controller pos_pid;
PI_Controller pi;

volatile float g_elec_angle = 0.0f; /* 换算后的电角度，0 ~ 360 */
float pid_error = 0.0f;             /* 归一化后的角度误差，调试用 */
float pid_output = 0.0f;            /* PID 输出（float），调试用 */
volatile float delta_angle = 0.0f;  /* 窗口内累计角度差（度/VEL_DIV 周期），调试用 */
int16_t g_uq_out = 0;               /* 最终送给 FOC 的 Uq，调试用 */
float test_velocity = 0;            /* 调试速度 */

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
             /*Kp*/ 0.0f,
             /*Ki*/ 0.0f,
             /*Kd*/ 0.0f,
             /*Ts*/ 0.0002f,
             /*max_output*/ UQ_MAX,
             /*min_output*/ -UQ_MAX,
             /*integral_limit*/ 1000.0f);
}

void position_control(float target_angle)
{
    /* 位置环：误差先归一化，再交给 PID */
    pid_error = angle_error(target_angle, g_current_angle);
    pos_pid.current_error = pid_error;

    pid_output = PID_calculate_error(&pos_pid);

    /* 力矩方向与 Uq 符号的对应关系是硬件属性，位置环同样要乘 */
    g_uq_out = uq_from_float(pid_output * (float)uq_sign);
}

float get_velocity(void)
{
    static float vel_filt = 0.0f;
    static uint8_t vel_inited = 0;
    static uint32_t last = 0;
    uint32_t now = DWT->CYCCNT;
    float angle = g_current_angle; /* 单次快照，避免被 0 级 I2C1_EV 抢占导致两次读值不一致 */

    if (!vel_inited)
    {
        vel_inited = 1;
        g_last_angle = angle;
        delta_angle = 0.0f;
    }
    else
    {
        float d = angle - g_last_angle;
        if (d > 180.0f)
            d -= 360.0f;
        else if (d <= -180.0f)
            d += 360.0f;

        g_last_angle = angle;
        delta_angle = d;
        float dt = (float)(now - last) * (1.0f / 72000000.0f);

        if (dt > 1e-6f)
        {
            float v_raw = d / dt; /* 度/s */
            /* 采样周期 4 ms（250 Hz），时间常数 tau = 25 ms，截止频率约 6.4 Hz */
            vel_filt = low_pass_filter(0.004f, 0.025f, v_raw);
        }
    }

    last = now;
    return vel_filt;
}

/* 速度环一般用PI控制，P用来控制响应速度，I用来消除稳态误差，
    D很少用，因为会放大编码器速度测量噪声。 */
void velocity_control_init(void)
{
    PI_init(&pi,
            /*Kp*/ 0.0f,
            /*Ki*/ 0.0f,
            /*Ts*/ 0.004f,
            /*max_output*/ VEL_UQ_MAX,
            /*min_output*/ -VEL_UQ_MAX,
            /*max_integral*/ 12000.0f,
            /*min_integral*/ -12000.0f);
}

void velocity_control(float target_velocity)
{
    pi.current_value = get_velocity();
    pi.target_value = target_velocity;
    PI_control(&pi);
    pid_output = pi.output;

    /* pid_output 是 PID 原始输出，uq_out 是乘了方向符号后的实际输出，
   两者符号可能相反，看调试窗口时别混淆。 */
    g_uq_out = uq_from_float(pid_output * (float)uq_sign);
}
