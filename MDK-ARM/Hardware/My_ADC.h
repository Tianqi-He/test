#ifndef __MY_ADC_H
#define __MY_ADC_H
#include <stdint.h>

#define IA_M0	0
#define IB_M0	1
#define IA_M1	2
#define IB_M1	3
#define IA_M2	4
#define IB_M2	5
#define IA_M3	6
#define IB_M3	7

#define COV	            (3.3f / 4096.0f)//转化系数
#define GAIN_OF_SENSOR	50.0f  //传感器电压增益
#define	RESISTOR	    0.01f//检测电阻值
#define DIR             -1  //传感器检测电流的方向

#define INV_SQRT3 (0.57735026919f) // 1/sqrt(3)
#define CURRENT_SCALE (COV / (GAIN_OF_SENSOR * RESISTOR))

#define THRESHOLD 0.01f

// Iq，Id电流结构体
typedef struct
{
    float iq;//Q轴分量
    float id;//D轴分量
}CURRENT_s;


extern uint16_t AD_value[8];//存储ADC采样值
extern uint16_t AD_INJ_value[4]; // ADC注入组的采样值

void Current_Detection_Init(void);//电流检测初始化
void Zero_Bias_Detetion(void);    // 零偏电流检测
CURRENT_s ADC_Get_Iq_Id(uint8_t num, float electric_angle);

#endif
