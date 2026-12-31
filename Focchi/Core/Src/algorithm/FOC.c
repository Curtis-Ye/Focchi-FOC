#include <stdint.h>
#include "foc.h"

/* 占空比满量程直接取 TIM1 的 ARR，避免 tim.c 与本文件两处硬编码不一致 */
#define ARR ((int32_t)FOC_TIM.Init.Period)

/*
    int16_t 由1个符号位和15个bit组成
    uint16_t 则由16个bit组成

    帕克逆变换说明：角度angle为AS5600编码器所读取的数值乘以极对数，Ud则是控制输入量
*/

float open_loop_elec_angle = 0.0f; // 电角度，单位度
float open_loop_elec_freq = 2.0f;  // 电频率 2Hz

volatile unsigned char phase_sequence = 0;

int32_t ccrA;
int32_t ccrB;
int32_t ccrC;

#ifdef SVPWM_CLASSIC

static int32_t actuation_array[6];

// 将 Q15 占空比转换为 TIM1 CCR
static inline int32_t q15_to_ccr(int32_t duty)
{
    return (int32_t)(((int64_t)duty * ARR + 16384) >> 15); // 这里加16384是为了四舍五入
}

static inline int32_t calc_time_q15(int32_t value)
{
    return (int32_t)(((int64_t)value * 32768) / Us); // 这里乘以32768是为了保持Q15比例，否则数据会有问题。
}

// 获取SVPWM扇区
static uint8_t get_SVPWM_sector(int16_t U_alpha, int16_t U_beta)
{
    // 局部变量先初始化为0
    int32_t X = 0, Y = 0, Z = 0;
    uint8_t NX = 0, NY = 0, NZ = 0;

    // 3个判断参数
    X = U_beta;

    int32_t temp = ((int32_t)SQRT3_Q15 * U_alpha) >> 15;

    Y = (temp - U_beta) / 2;
    Z = (-temp - U_beta) / 2;

    NX = (X > 0);
    NY = (Y > 0);
    NZ = (Z > 0);

    // 组合成三位编码
    uint8_t code = (NX << 0) | (NY << 1) | (NZ << 2);

    switch (code)
    {
    case 3:
        return v1;
    case 1:
        return v2;
    case 5:
        return v3;
    case 4:
        return v4;
    case 6:
        return v5;
    case 2:
        return v6;

    default:
        return error;
    }
}

// 计算固定值
static inline void actuation_time_cal(int16_t U_alpha, int16_t U_beta)
{
    int32_t alpha = U_alpha;
    int32_t beta = U_beta;

    int32_t beta_div_sqrt3 = q15_mul(beta, INV_SQRT3_Q15); // 计算 U_beta / sqrt(3)
    int32_t two_beta_div_sqrt3 = 2 * beta_div_sqrt3;       // 计算 2 * U_beta / sqrt(3)

    // 这里保存的是 Q15 比例值，还不是 TIM1 的 CCR 计数值

    actuation_array[0] =
        calc_time_q15(alpha - beta_div_sqrt3);

    actuation_array[1] =
        calc_time_q15(alpha + beta_div_sqrt3);

    actuation_array[2] =
        calc_time_q15(two_beta_div_sqrt3);

    actuation_array[3] =
        calc_time_q15(-alpha + beta_div_sqrt3);

    actuation_array[4] =
        calc_time_q15(-alpha - beta_div_sqrt3);

    actuation_array[5] =
        calc_time_q15(-two_beta_div_sqrt3);
}

// 获取不同扇区T1,T2作用时间
ActuationTime get_actuation_time(uint8_t sector)
{
    ActuationTime AT = {0};
    switch (sector)
    {
    case v1:
        AT.T1 = actuation_array[0];
        AT.T2 = actuation_array[2];
        break;

    case v2:
        AT.T1 = actuation_array[1];
        AT.T2 = actuation_array[3];
        break;

    case v3:
        AT.T1 = actuation_array[2];
        AT.T2 = actuation_array[4];
        break;

    case v4:
        AT.T1 = actuation_array[3];
        AT.T2 = actuation_array[5];
        break;

    case v5:
        AT.T1 = actuation_array[4];
        AT.T2 = actuation_array[0];
        break;

    case v6:
        AT.T1 = actuation_array[5];
        AT.T2 = actuation_array[1];
        break;

    case error: // 时间不可能小于0，返回负数表示出错
        AT.T1 = -1;
        AT.T2 = -1;
        break;
    }

    return AT;
}

// SVPWM生成PWM函数
static void SVPWM_generate_pwm_classic(uint8_t sector, int32_t T1, int32_t T2)
{
    int32_t T0 = 0;
    int32_t half_T0 = 0;

    int32_t Ta = 0;
    int32_t Tb = 0;
    int32_t Tc = 0;

    // 限制负作用时间
    if (T1 < 0)
        T1 = 0;
    if (T2 < 0)
        T2 = 0;

    // 过调制保护：T1 + T2 不能超过一个完整周期
    if ((T1 + T2) > 32768)
    {
        int32_t sum = T1 + T2;

        T1 = (int32_t)((int64_t)T1 * 32768 / sum);
        T2 = 32768 - T1;
    }

    // 计算零矢量时间
    T0 = 32768 - T1 - T2;
    half_T0 = T0 / 2;

    // 根据扇区分配三相作用时间
    switch (sector)
    {
    case v1:
        Ta = half_T0 + T1 + T2;
        Tb = half_T0 + T2;
        Tc = half_T0;
        break;

    case v2:
        Ta = half_T0 + T1;
        Tb = half_T0 + T1 + T2;
        Tc = half_T0;
        break;

    case v3:
        Ta = half_T0;
        Tb = half_T0 + T1 + T2;
        Tc = half_T0 + T2;
        break;

    case v4:
        Ta = half_T0;
        Tb = half_T0 + T1;
        Tc = half_T0 + T1 + T2;
        break;

    case v5:
        Ta = half_T0 + T2;
        Tb = half_T0;
        Tc = half_T0 + T1 + T2;
        break;

    case v6:
        Ta = half_T0 + T1 + T2;
        Tb = half_T0;
        Tc = half_T0 + T1;
        break;

    default:
        // 扇区异常时输出三相 50% 占空比
        Ta = 16384;
        Tb = 16384;
        Tc = 16384;
        break;
    }

    // Q15 占空比转换为 TIM1 比较值
    ccrA = q15_to_ccr(Ta);
    ccrB = q15_to_ccr(Tb);
    ccrC = q15_to_ccr(Tc);

    if (ccrA < 0)
        ccrA = 0;
    if (ccrA > ARR)
        ccrA = ARR;
    if (ccrB < 0)
        ccrB = 0;
    if (ccrB > ARR)
        ccrB = ARR;
    if (ccrC < 0)
        ccrC = 0;
    if (ccrC > ARR)
        ccrC = ARR;

    // 写入 TIM1
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_1, ccrA);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_2, ccrB);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_3, ccrC);
}

#endif

#ifdef SPWM

static void SPWM_generate_pwm(int16_t U_alpha, int16_t U_beta)
{
    ClarkeInv threephase;
    Duty duty;

    threephase = clark_inverse(U_alpha, U_beta);

    duty.dutyA = (((int32_t)threephase.Ua + 32768) * ARR) >> 16; // 加32768的含义是平移电压，避免出现负值
    duty.dutyB = (((int32_t)threephase.Ub + 32768) * ARR) >> 16;
    duty.dutyC = (((int32_t)threephase.Uc + 32768) * ARR) >> 16;

    // 限幅到 [0, ARR]，防止异常值把 CCR 写得比 ARR 还大
    if (duty.dutyA < 0)
        duty.dutyA = 0;
    if (duty.dutyA > ARR)
        duty.dutyA = ARR;
    if (duty.dutyB < 0)
        duty.dutyB = 0;
    if (duty.dutyB > ARR)
        duty.dutyB = ARR;
    if (duty.dutyC < 0)
        duty.dutyC = 0;
    if (duty.dutyC > ARR)
        duty.dutyC = ARR;

    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_1, duty.dutyA);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_2, duty.dutyB);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_3, duty.dutyC);
}

#endif

#ifdef SVPWM_ADVANCED

/*
    本方法的本质是利用线电压差构造三个投影向量，利用目标电压在三个方向上的投影判断所处扇区。
    PWM生成的本质是Ma/Vdc
*/
static void SVPWM_generate_pwm(M_SVPWM *pv)
{
    // 三个相隔 60 度的投影。
    pv->u1 = pv->U_beta;
    pv->u2 = (((int64_t)pv->U_beta * 16384) >> 15) + (((int64_t)(pv->U_alpha) * SQRT3_2_Q15) >> 15);
    pv->u3 = pv->u2 - pv->u1;

    // 根据三个投影的符号编码空间矢量所在扇区 1..6。
    pv->VecSector = 3;
    pv->VecSector = (pv->u2 > 0) ? (pv->VecSector - 1) : pv->VecSector;
    pv->VecSector = (pv->u3 > 0) ? (pv->VecSector - 1) : pv->VecSector;
    pv->VecSector = (pv->u1 < 0) ? (7 - pv->VecSector) : pv->VecSector;

    // 对置扇区共用一组代数式，生成三相对称调制量。
    if ((pv->VecSector == 1) || (pv->VecSector == 4))
    {
        pv->Ta = pv->u2;
        pv->Tb = pv->u1 - pv->u3;
        pv->Tc = -pv->u2;
    }
    else if ((pv->VecSector == 2) || (pv->VecSector == 5))
    {
        pv->Ta = pv->u3 + pv->u2;
        pv->Tb = pv->u1;
        pv->Tc = -pv->u1;
    }
    else if ((pv->VecSector == 3) || (pv->VecSector == 6))
    {
        pv->Ta = pv->u3;
        pv->Tb = -pv->u3;
        pv->Tc = -(pv->u1 + pv->u2);
    }
    else // 非法扇区退化为零电压矢量，三相比较值最终位于 50%。
    {
        pv->Ta = 0;
        pv->Tb = 0;
        pv->Tc = 0;
    }

    Duty duty;
    duty.dutyA = ((int32_t)(pv->Ta + 32768) * ARR) >> 16;
    duty.dutyB = ((int32_t)(pv->Tb + 32768) * ARR) >> 16;
    duty.dutyC = ((int32_t)(pv->Tc + 32768) * ARR) >> 16;

    if (duty.dutyA < 0)
        duty.dutyA = 0;
    if (duty.dutyA > ARR)
        duty.dutyA = ARR;
    if (duty.dutyB < 0)
        duty.dutyB = 0;
    if (duty.dutyB > ARR)
        duty.dutyB = ARR;
    if (duty.dutyC < 0)
        duty.dutyC = 0;
    if (duty.dutyC > ARR)
        duty.dutyC = ARR;

    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_1, duty.dutyA);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_2, duty.dutyB);
    __HAL_TIM_SET_COMPARE(&FOC_TIM, TIM_CHANNEL_3, duty.dutyC);
}

#endif
// FOC控制
void foc_control(float current_angle, int16_t Uq, int16_t Ud)
{
    uint16_t Angle = angle_reverse(current_angle); // 角度转化Q15对应值，电角度

    ParkInv pi;
    pi = park_inverse(Angle, Uq, Ud);

#ifdef SPWM

    SPWM_generate_pwm(pi.U_alpha, pi.U_beta);

#endif

#ifdef SVPWM_CLASSIC

    ActuationTime AT;
    uint8_t sector = get_SVPWM_sector(pi.U_alpha, pi.U_beta); // 判断扇区
    actuation_time_cal(pi.U_alpha, pi.U_beta);                // 获取时间数组
    AT = get_actuation_time(sector);                          // 获取当前扇区作用时间
    SVPWM_generate_pwm_classic(sector, AT.T1, AT.T2);         // SVPWM计算

#endif

#ifdef SVPWM_ADVANCED

    M_SVPWM svpwm = {0};
    svpwm.U_alpha = pi.U_alpha;
    svpwm.U_beta = pi.U_beta;

    M_SVPWM *pv = &svpwm;
    SVPWM_generate_pwm(pv);

#endif
}

void foc_openloop_update(void)
{
    // 每个调用周期角度增加
    open_loop_elec_angle += 360.0f * open_loop_elec_freq / FOC_OPENLOOP_FREQ;

    // 归一化到 0~360
    if (open_loop_elec_angle >= 360.0f)
        open_loop_elec_angle -= 360.0f;

    // 调用 FOC 函数
    foc_control(open_loop_elec_angle, OPEN_LOOP_UQ, 0);
}
