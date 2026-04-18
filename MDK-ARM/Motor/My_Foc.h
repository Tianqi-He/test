#ifndef MY_FOC_H
#define MY_FOC_H
#include <stdint.h>

#include "Motor.h"

#define SQRT3 1.73205080757f//根号3
#define SQRT3_2 0.86602540378f//根号3除2

#define DCBUSVALUE 11.1f//母线电压
#define PWM_PERIOD 8400//定时器的ARR

#define TS 0.0001f//10kHz,与PWM周期一致，设定范围小于等于PWM周期
#define K (SQRT3 * TS / DCBUSVALUE)//根号3 * Ts / Udc

#define VOLTAGE_LIMITED 6.408f // 限制电压 = DCBUSVALUE/根号3

#define V_COMP_MAG 0.0624f//死区补偿值 = (死区时间 / PWM周期) * 母线电压 = (520ns / 100000ns) * 12

float Limit(float min, float max, float value);
void ParkInverse(MOTOR_s *motor, float ud, float uq);
void Dead_Compensation(MOTOR_s *motor);
void Set_SPWM_Compare(uint8_t mot_num, float ua, float ub, float uc);
void SVPWM(MOTOR_s *motor);
void Set_SVPWM_Compare(uint8_t mot_num, uint16_t ca, uint16_t cb, uint16_t cc);
void SPWM_Open_Loop(MOTOR_s *motor, float uq, float ud);

#endif //MY_FOC_H
