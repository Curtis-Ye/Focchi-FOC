#include <stdint.h>
#include "FOC.h"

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

// Q15: -32768 ~ 32767 对应 -1.0 ~ 1.0
// 由 PC 端生成，或初始化时用 sinf 生成一次
const int16_t sin_tab[1025] = {
    0,
    201,
    402,
    603,
    804,
    1005,
    1206,
    1407,
    1608,
    1809,
    2009,
    2210,
    2410,
    2611,
    2811,
    3012,
    3212,
    3412,
    3612,
    3811,
    4011,
    4210,
    4410,
    4609,
    4808,
    5007,
    5205,
    5404,
    5602,
    5800,
    5998,
    6195,
    6393,
    6590,
    6786,
    6983,
    7179,
    7375,
    7571,
    7767,
    7962,
    8157,
    8351,
    8545,
    8739,
    8933,
    9126,
    9319,
    9512,
    9704,
    9896,
    10087,
    10278,
    10469,
    10659,
    10849,
    11039,
    11228,
    11417,
    11605,
    11793,
    11980,
    12167,
    12353,
    12539,
    12725,
    12910,
    13094,
    13279,
    13462,
    13645,
    13828,
    14010,
    14191,
    14372,
    14553,
    14732,
    14912,
    15090,
    15269,
    15446,
    15623,
    15800,
    15976,
    16151,
    16325,
    16499,
    16673,
    16846,
    17018,
    17189,
    17360,
    17530,
    17700,
    17869,
    18037,
    18204,
    18371,
    18537,
    18703,
    18868,
    19032,
    19195,
    19357,
    19519,
    19680,
    19841,
    20000,
    20159,
    20317,
    20475,
    20631,
    20787,
    20942,
    21096,
    21250,
    21403,
    21554,
    21705,
    21856,
    22005,
    22154,
    22301,
    22448,
    22594,
    22739,
    22884,
    23027,
    23170,
    23311,
    23452,
    23592,
    23731,
    23870,
    24007,
    24143,
    24279,
    24413,
    24547,
    24680,
    24811,
    24942,
    25072,
    25201,
    25329,
    25456,
    25582,
    25708,
    25832,
    25955,
    26077,
    26198,
    26319,
    26438,
    26556,
    26674,
    26790,
    26905,
    27019,
    27133,
    27245,
    27356,
    27466,
    27575,
    27683,
    27790,
    27896,
    28001,
    28105,
    28208,
    28310,
    28411,
    28510,
    28609,
    28706,
    28803,
    28898,
    28992,
    29085,
    29177,
    29268,
    29358,
    29447,
    29534,
    29621,
    29706,
    29791,
    29874,
    29956,
    30037,
    30117,
    30195,
    30273,
    30349,
    30424,
    30498,
    30571,
    30643,
    30714,
    30783,
    30852,
    30919,
    30985,
    31050,
    31113,
    31176,
    31237,
    31297,
    31356,
    31414,
    31470,
    31526,
    31580,
    31633,
    31685,
    31736,
    31785,
    31833,
    31880,
    31926,
    31971,
    32014,
    32057,
    32098,
    32137,
    32176,
    32213,
    32250,
    32285,
    32318,
    32351,
    32382,
    32412,
    32441,
    32469,
    32495,
    32521,
    32545,
    32567,
    32589,
    32609,
    32628,
    32646,
    32663,
    32678,
    32692,
    32705,
    32717,
    32728,
    32737,
    32745,
    32752,
    32757,
    32761,
    32765,
    32766,
    32767,
    32766,
    32765,
    32761,
    32757,
    32752,
    32745,
    32737,
    32728,
    32717,
    32705,
    32692,
    32678,
    32663,
    32646,
    32628,
    32609,
    32589,
    32567,
    32545,
    32521,
    32495,
    32469,
    32441,
    32412,
    32382,
    32351,
    32318,
    32285,
    32250,
    32213,
    32176,
    32137,
    32098,
    32057,
    32014,
    31971,
    31926,
    31880,
    31833,
    31785,
    31736,
    31685,
    31633,
    31580,
    31526,
    31470,
    31414,
    31356,
    31297,
    31237,
    31176,
    31113,
    31050,
    30985,
    30919,
    30852,
    30783,
    30714,
    30643,
    30571,
    30498,
    30424,
    30349,
    30273,
    30195,
    30117,
    30037,
    29956,
    29874,
    29791,
    29706,
    29621,
    29534,
    29447,
    29358,
    29268,
    29177,
    29085,
    28992,
    28898,
    28803,
    28706,
    28609,
    28510,
    28411,
    28310,
    28208,
    28105,
    28001,
    27896,
    27790,
    27683,
    27575,
    27466,
    27356,
    27245,
    27133,
    27019,
    26905,
    26790,
    26674,
    26556,
    26438,
    26319,
    26198,
    26077,
    25955,
    25832,
    25708,
    25582,
    25456,
    25329,
    25201,
    25072,
    24942,
    24811,
    24680,
    24547,
    24413,
    24279,
    24143,
    24007,
    23870,
    23731,
    23592,
    23452,
    23311,
    23170,
    23027,
    22884,
    22739,
    22594,
    22448,
    22301,
    22154,
    22005,
    21856,
    21705,
    21554,
    21403,
    21250,
    21096,
    20942,
    20787,
    20631,
    20475,
    20317,
    20159,
    20000,
    19841,
    19680,
    19519,
    19357,
    19195,
    19032,
    18868,
    18703,
    18537,
    18371,
    18204,
    18037,
    17869,
    17700,
    17530,
    17360,
    17189,
    17018,
    16846,
    16673,
    16499,
    16325,
    16151,
    15976,
    15800,
    15623,
    15446,
    15269,
    15090,
    14912,
    14732,
    14553,
    14372,
    14191,
    14010,
    13828,
    13645,
    13462,
    13279,
    13094,
    12910,
    12725,
    12539,
    12353,
    12167,
    11980,
    11793,
    11605,
    11417,
    11228,
    11039,
    10849,
    10659,
    10469,
    10278,
    10087,
    9896,
    9704,
    9512,
    9319,
    9126,
    8933,
    8739,
    8545,
    8351,
    8157,
    7962,
    7767,
    7571,
    7375,
    7179,
    6983,
    6786,
    6590,
    6393,
    6195,
    5998,
    5800,
    5602,
    5404,
    5205,
    5007,
    4808,
    4609,
    4410,
    4210,
    4011,
    3811,
    3612,
    3412,
    3212,
    3012,
    2811,
    2611,
    2410,
    2210,
    2009,
    1809,
    1608,
    1407,
    1206,
    1005,
    804,
    603,
    402,
    201,
    0,
    -201,
    -402,
    -603,
    -804,
    -1005,
    -1206,
    -1407,
    -1608,
    -1809,
    -2009,
    -2210,
    -2410,
    -2611,
    -2811,
    -3012,
    -3212,
    -3412,
    -3612,
    -3811,
    -4011,
    -4210,
    -4410,
    -4609,
    -4808,
    -5007,
    -5205,
    -5404,
    -5602,
    -5800,
    -5998,
    -6195,
    -6393,
    -6590,
    -6786,
    -6983,
    -7179,
    -7375,
    -7571,
    -7767,
    -7962,
    -8157,
    -8351,
    -8545,
    -8739,
    -8933,
    -9126,
    -9319,
    -9512,
    -9704,
    -9896,
    -10087,
    -10278,
    -10469,
    -10659,
    -10849,
    -11039,
    -11228,
    -11417,
    -11605,
    -11793,
    -11980,
    -12167,
    -12353,
    -12539,
    -12725,
    -12910,
    -13094,
    -13279,
    -13462,
    -13645,
    -13828,
    -14010,
    -14191,
    -14372,
    -14553,
    -14732,
    -14912,
    -15090,
    -15269,
    -15446,
    -15623,
    -15800,
    -15976,
    -16151,
    -16325,
    -16499,
    -16673,
    -16846,
    -17018,
    -17189,
    -17360,
    -17530,
    -17700,
    -17869,
    -18037,
    -18204,
    -18371,
    -18537,
    -18703,
    -18868,
    -19032,
    -19195,
    -19357,
    -19519,
    -19680,
    -19841,
    -20000,
    -20159,
    -20317,
    -20475,
    -20631,
    -20787,
    -20942,
    -21096,
    -21250,
    -21403,
    -21554,
    -21705,
    -21856,
    -22005,
    -22154,
    -22301,
    -22448,
    -22594,
    -22739,
    -22884,
    -23027,
    -23170,
    -23311,
    -23452,
    -23592,
    -23731,
    -23870,
    -24007,
    -24143,
    -24279,
    -24413,
    -24547,
    -24680,
    -24811,
    -24942,
    -25072,
    -25201,
    -25329,
    -25456,
    -25582,
    -25708,
    -25832,
    -25955,
    -26077,
    -26198,
    -26319,
    -26438,
    -26556,
    -26674,
    -26790,
    -26905,
    -27019,
    -27133,
    -27245,
    -27356,
    -27466,
    -27575,
    -27683,
    -27790,
    -27896,
    -28001,
    -28105,
    -28208,
    -28310,
    -28411,
    -28510,
    -28609,
    -28706,
    -28803,
    -28898,
    -28992,
    -29085,
    -29177,
    -29268,
    -29358,
    -29447,
    -29534,
    -29621,
    -29706,
    -29791,
    -29874,
    -29956,
    -30037,
    -30117,
    -30195,
    -30273,
    -30349,
    -30424,
    -30498,
    -30571,
    -30643,
    -30714,
    -30783,
    -30852,
    -30919,
    -30985,
    -31050,
    -31113,
    -31176,
    -31237,
    -31297,
    -31356,
    -31414,
    -31470,
    -31526,
    -31580,
    -31633,
    -31685,
    -31736,
    -31785,
    -31833,
    -31880,
    -31926,
    -31971,
    -32014,
    -32057,
    -32098,
    -32137,
    -32176,
    -32213,
    -32250,
    -32285,
    -32318,
    -32351,
    -32382,
    -32412,
    -32441,
    -32469,
    -32495,
    -32521,
    -32545,
    -32567,
    -32589,
    -32609,
    -32628,
    -32646,
    -32663,
    -32678,
    -32692,
    -32705,
    -32717,
    -32728,
    -32737,
    -32745,
    -32752,
    -32757,
    -32761,
    -32765,
    -32766,
    -32767,
    -32766,
    -32765,
    -32761,
    -32757,
    -32752,
    -32745,
    -32737,
    -32728,
    -32717,
    -32705,
    -32692,
    -32678,
    -32663,
    -32646,
    -32628,
    -32609,
    -32589,
    -32567,
    -32545,
    -32521,
    -32495,
    -32469,
    -32441,
    -32412,
    -32382,
    -32351,
    -32318,
    -32285,
    -32250,
    -32213,
    -32176,
    -32137,
    -32098,
    -32057,
    -32014,
    -31971,
    -31926,
    -31880,
    -31833,
    -31785,
    -31736,
    -31685,
    -31633,
    -31580,
    -31526,
    -31470,
    -31414,
    -31356,
    -31297,
    -31237,
    -31176,
    -31113,
    -31050,
    -30985,
    -30919,
    -30852,
    -30783,
    -30714,
    -30643,
    -30571,
    -30498,
    -30424,
    -30349,
    -30273,
    -30195,
    -30117,
    -30037,
    -29956,
    -29874,
    -29791,
    -29706,
    -29621,
    -29534,
    -29447,
    -29358,
    -29268,
    -29177,
    -29085,
    -28992,
    -28898,
    -28803,
    -28706,
    -28609,
    -28510,
    -28411,
    -28310,
    -28208,
    -28105,
    -28001,
    -27896,
    -27790,
    -27683,
    -27575,
    -27466,
    -27356,
    -27245,
    -27133,
    -27019,
    -26905,
    -26790,
    -26674,
    -26556,
    -26438,
    -26319,
    -26198,
    -26077,
    -25955,
    -25832,
    -25708,
    -25582,
    -25456,
    -25329,
    -25201,
    -25072,
    -24942,
    -24811,
    -24680,
    -24547,
    -24413,
    -24279,
    -24143,
    -24007,
    -23870,
    -23731,
    -23592,
    -23452,
    -23311,
    -23170,
    -23027,
    -22884,
    -22739,
    -22594,
    -22448,
    -22301,
    -22154,
    -22005,
    -21856,
    -21705,
    -21554,
    -21403,
    -21250,
    -21096,
    -20942,
    -20787,
    -20631,
    -20475,
    -20317,
    -20159,
    -20000,
    -19841,
    -19680,
    -19519,
    -19357,
    -19195,
    -19032,
    -18868,
    -18703,
    -18537,
    -18371,
    -18204,
    -18037,
    -17869,
    -17700,
    -17530,
    -17360,
    -17189,
    -17018,
    -16846,
    -16673,
    -16499,
    -16325,
    -16151,
    -15976,
    -15800,
    -15623,
    -15446,
    -15269,
    -15090,
    -14912,
    -14732,
    -14553,
    -14372,
    -14191,
    -14010,
    -13828,
    -13645,
    -13462,
    -13279,
    -13094,
    -12910,
    -12725,
    -12539,
    -12353,
    -12167,
    -11980,
    -11793,
    -11605,
    -11417,
    -11228,
    -11039,
    -10849,
    -10659,
    -10469,
    -10278,
    -10087,
    -9896,
    -9704,
    -9512,
    -9319,
    -9126,
    -8933,
    -8739,
    -8545,
    -8351,
    -8157,
    -7962,
    -7767,
    -7571,
    -7375,
    -7179,
    -6983,
    -6786,
    -6590,
    -6393,
    -6195,
    -5998,
    -5800,
    -5602,
    -5404,
    -5205,
    -5007,
    -4808,
    -4609,
    -4410,
    -4210,
    -4011,
    -3811,
    -3612,
    -3412,
    -3212,
    -3012,
    -2811,
    -2611,
    -2410,
    -2210,
    -2009,
    -1809,
    -1608,
    -1407,
    -1206,
    -1005,
    -804,
    -603,
    -402,
    -201,
    0,
};

// 正弦函数
static inline int16_t sin_q15(uint16_t angle)
{
    uint16_t idx = angle >> SIN_TAB_SHIFT;     // 0 ~ 1023
    uint16_t frac = angle & SIN_TAB_FRAC_MASK; // 0 ~ 63

    int32_t s0 = sin_tab[idx];
    int32_t s1 = sin_tab[idx + 1];

    // 线性插值，加 32 实现四舍五入
    int32_t sum = s0 * (64 - frac) + s1 * frac;
    return (int16_t)((sum + 32) >> 6);
}

// 余弦函数
static inline int16_t cos_q15(uint16_t angle)
{
    // cos(θ) = sin(θ + 90°)
    // 90° 对应 16384
    return sin_q15((uint16_t)(angle + 16384));
}

// 限幅
static inline int16_t sat_q15(int32_t x)
{
    if (x > 32767)
        return 32767;
    if (x < -32768)
        return -32768;
    return (int16_t)x;
}

static inline uint16_t angle_reverse(float angle)
{
    // 归一化到 [0, 360)，避免浮点除法和越界
    while (angle >= 360.0f)
        angle -= 360.0f;
    while (angle < 0.0f)
        angle += 360.0f;

    // 65536 / 360 = 182.0444...
    return (uint16_t)((uint32_t)(angle * (65536.0f / 360.0f)) & 0xFFFF);
}

// 帕克逆变换
static ElectricAngle park_inverse(uint16_t angle, int16_t Uq, int16_t Ud)
{
    int16_t s = sin_q15(angle);
    int16_t c = cos_q15(angle);

    // 注意：必须用 int32_t 承接，结果是带符号的。
    // 若用 uint16_t 承接，负半周会回绕成大正数，再经 sat_q15 被钳到 +32767。
    int32_t alpha = ((int32_t)Ud * c - (int32_t)Uq * s) >> 15;
    int32_t beta = ((int32_t)Uq * c + (int32_t)Ud * s) >> 15;

    ElectricAngle out;
    out.U_alpha = sat_q15(alpha);
    out.U_beta = sat_q15(beta);
    return out;
}

#ifdef SVPWM_CLASSIC

static int32_t actuation_array[6];

// Q15 格式乘法处理
static inline int32_t q15_mul(int32_t a, int32_t b)
{
    return (a * b) >> 15;
}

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
// 克拉克逆变换
static ThreePhase clark_inverse(int16_t U_alpha, int16_t U_beta)
{
    // 原文 (-1 / 2) 是整数除法，结果为 0，U_alpha 项被整个丢掉
    int32_t half_alpha = (int32_t)U_alpha / 2;
    // 原文 >> 15 的优先级低于 +，会变成 (a + b) >> 15，必须加括号
    int32_t beta_term = ((int32_t)SQRT3_2_Q15 * (int32_t)U_beta) >> 15;

    ThreePhase out;
    out.Ua = U_alpha;
    out.Ub = sat_q15(-half_alpha + beta_term);
    out.Uc = sat_q15(-half_alpha - beta_term);
    return out;
}

static void SPWM_generate_pwm(int16_t U_alpha, int16_t U_beta)
{
    ThreePhase threephase;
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
void FOC_control(float current_angle, int16_t Uq)
{
    uint16_t Angle = angle_reverse(current_angle); // 角度转化Q15对应值，电角度

    ElectricAngle electricangle;
    electricangle = park_inverse(Angle, Uq, 0);

#ifdef SPWM

    SPWM_generate_pwm(electricangle.U_alpha, electricangle.U_beta);

#endif

#ifdef SVPWM_CLASSIC

    ActuationTime AT;
    uint8_t sector = get_SVPWM_sector(electricangle.U_alpha, electricangle.U_beta); // 判断扇区
    actuation_time_cal(electricangle.U_alpha, electricangle.U_beta);                // 获取时间数组
    AT = get_actuation_time(sector);                                                // 获取当前扇区作用时间
    SVPWM_generate_pwm_classic(sector, AT.T1, AT.T2);                               // SVPWM计算

#endif

#ifdef SVPWM_ADVANCED

    M_SVPWM svpwm = {0};
    svpwm.U_alpha = electricangle.U_alpha;
    svpwm.U_beta = electricangle.U_beta;

    M_SVPWM *pv = &svpwm;
    SVPWM_generate_pwm(pv);

#endif
}

void FOC_OpenLoop_Update(void)
{
    // 每个调用周期角度增加
    open_loop_elec_angle += 360.0f * open_loop_elec_freq / FOC_OPENLOOP_FREQ;

    // 归一化到 0~360
    if (open_loop_elec_angle >= 360.0f)
        open_loop_elec_angle -= 360.0f;

    // 调用 FOC 函数
    FOC_control(open_loop_elec_angle, OPEN_LOOP_UQ);
}
