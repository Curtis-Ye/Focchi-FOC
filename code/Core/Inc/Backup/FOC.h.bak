#ifndef __FOC_H__
#define __FOC_H__

#include "stdint.h"
#include "tim.h"
#include "AS5600.h"
#include "config.h"

#define SIN_TAB_SIZE 1024
#define SIN_TAB_SHIFT 6        // 16 - log2(1024)
#define SIN_TAB_FRAC_MASK 0x3F // 63
#define SQRT3_2_Q15 28378      // sqrt(3)/2 * 32768
#define SQRT3_Q15 56756        // sqrt(3) * 32768
#define INV_SQRT3_Q15 18919    // 1/sqrt(3)*32768

#define Us 21845 // Us是2/3*Udc

extern int32_t ccrA;
extern int32_t ccrB;
extern int32_t ccrC;

typedef enum
{
    v1 = 1,
    v2,
    v3,
    v4,
    v5,
    v6,
    error
} sector;

typedef struct
{
    int32_t u1;
    int32_t u2;
    int32_t u3;

    int16_t U_alpha;
    int16_t U_beta;

    int32_t X;
    int32_t Y;
    int32_t Z;

    int32_t T1;
    int32_t T2;

    int32_t Ta;
    int32_t Tb;
    int32_t Tc;

    uint8_t VecSector;
} M_SVPWM;

typedef struct
{
    int32_t T1;
    int32_t T2;
} ActuationTime;

typedef struct ElectricAngle
{
    int16_t U_alpha;
    int16_t U_beta;
} ElectricAngle;

typedef struct ThreePhase
{
    int16_t Ua;
    int16_t Ub;
    int16_t Uc;
} ThreePhase;

typedef struct Duty
{
    int32_t dutyA;
    int32_t dutyB;
    int32_t dutyC;
} Duty;

ElectricAngle park_inverse(uint16_t angle, int16_t Uq, int16_t Ud);
uint8_t get_SVPWM_sector(int16_t U_alpha, int16_t U_beta);
ThreePhase clark_inverse(int16_t U_alpha, int16_t U_beta);
void FOC_control(float current_angle, int16_t Uq);
void FOC_OpenLoop_Update(void);

#endif
