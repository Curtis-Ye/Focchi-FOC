#ifndef __MATH__H
#define __MATH__H

#include "stdint.h"

#define SIN_TAB_SIZE 1024
#define SIN_TAB_SHIFT 6        // 16 - log2(1024)
#define SIN_TAB_FRAC_MASK 0x3F // 63
#define SQRT3_2_Q15 28378      // sqrt(3)/2 * 32768 二分之根号三
#define SQRT3_Q15 56756        // sqrt(3) * 32768 根号三
#define INV_SQRT3_Q15 18919    // 1/sqrt(3)*32768 根号三分之一

extern const int16_t sin_tab[1025];

/* 定子坐标电流 */
typedef struct
{
    int16_t i_alpha;
    int16_t i_beta;
} ClarkeTrans;

/* 转子坐标电流 */
typedef struct
{
    int16_t iq;
    int16_t id;
} ParkTrans;

typedef struct
{
    int16_t U_alpha;
    int16_t U_beta;
} ParkInv;

typedef struct
{
    int16_t Ua;
    int16_t Ub;
    int16_t Uc;
} ClarkeInv;

int32_t q15_mul(int32_t a, int32_t b);
int16_t sat_q15(int32_t x);
uint16_t angle_reverse(float angle);
int16_t sin_q15(uint16_t angle);
int16_t cos_q15(uint16_t angle);
ClarkeTrans clarke_trans(int16_t a, int16_t b);
ParkTrans park_trans(ClarkeTrans *ct, uint16_t angle);
ParkInv park_inverse(uint16_t angle, int16_t q, int16_t d);
ClarkeInv clark_inverse(int16_t alpha, int16_t beta);

#endif
