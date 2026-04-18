#ifndef __LOWPASS_FILTER_H
#define __LOWPASS_FILTER_H

#include "tim.h"

typedef struct
{
    float Last_y;
    uint16_t last_s1;
}LOWPASS_s;

float Lowpassfilter(float Tf, float x, LOWPASS_s *lowpass);
// float Lowpassfilter(float Tf, float x);
// float Lowpassfilter_id(float Tf, float x);
// void Lowpassfilter(float tf, LOWPASS_s *lowpass);
// float Lowpassfilter_sim(float x);

#endif


