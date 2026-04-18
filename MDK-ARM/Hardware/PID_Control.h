#ifndef __PID_CONTROL_H
#define __PID_CONTROL_H

#include "tim.h"
#include "math.h"

//积分饱和时，容忍的最大误差
#define TOLERATE_ERROR 0.3f 

// float PID_Controller(float Kp, float Ki, float Kd, float Error);
// float  _constrain(float amt, float low, float high);

//PID相关结构体
typedef struct
{
    float error;
    float error_last;
    float error_P;
    float error_I;
    float error_D;
    float value;
    float kp, ki, kd;
	float integral_max;
	float integral_min;
    uint8_t i_flag;

    float error_last_last;
	float last_value;
} PID_s;

#define P   0
#define I   1
#define D   2

void PID_Init(PID_s *pid, float kp, float ki, float kd, float i_min, float i_max);
void PID_Controller(PID_s *pid, float real_val, float target_val);
void PID_Controller_Angle(PID_s *pid, float real_yaw, float target_yaw);

#endif


