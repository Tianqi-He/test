
#include "tim.h"
#include "adc.h"
#include "main.h"
#include <math.h>
#include "Motor.h"
#include "My_ADC.h"

uint16_t AD_value[8] = {0};//存储ADC采样值
uint16_t AD_INJ_value[4] = {0};//ADC注入组的采样值


/**
 * @brief 函数功能：零偏电流检测
 */
void Zero_Bias_Detetion(void)//零偏电流检测
{
    const uint16_t loop_times = 1000;
    for (int i = 0; i < loop_times; i++)
    {
        motor[M0].zero_bias_ia += AD_INJ_value[IA_M0];
        motor[M0].zero_bias_ib += AD_INJ_value[IB_M0];
        motor[M1].zero_bias_ia += AD_INJ_value[IA_M1];
        motor[M1].zero_bias_ib += AD_INJ_value[IB_M1];
//        motor[M2].zero_bias_ia += AD_value[IA_M2];
//        motor[M2].zero_bias_ib += AD_value[IB_M2];
//        motor[M3].zero_bias_ia += AD_value[IA_M3];
//        motor[M3].zero_bias_ib += AD_value[IB_M3];
        HAL_Delay(1);
    }
    motor[M0].zero_bias_ia /= loop_times;
    motor[M0].zero_bias_ib /= loop_times;
    motor[M1].zero_bias_ia /= loop_times;
    motor[M1].zero_bias_ib /= loop_times;
//    motor[M2].zero_bias_ia /= loop_times;
//    motor[M2].zero_bias_ib /= loop_times;
//    motor[M3].zero_bias_ia /= loop_times;
//    motor[M3].zero_bias_ib /= loop_times;
}

/**
 * @brief 函数功能：电流检测使能
 */
void Current_Detection_Init(void)//电流检测初始化
{
	// HAL_ADC_Start_DMA(&hadc1, (uint32_t*)AD_value, 8);

    HAL_ADCEx_InjectedStart(&hadc1);
    HAL_ADCEx_InjectedStart(&hadc2);
    __HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOC);
    __HAL_ADC_ENABLE_IT(&hadc2, ADC_IT_JEOC);
}

/**
 * @brief 函数功能：将检测到的三相电流转化为Iq
 * @param num 电机编号
 * @param electric_angle 电角度[弧度制]
 * @return Q轴和D轴的电流分量 [CURRENT_s结构体]
 */
CURRENT_s ADC_Get_Iq_Id(uint8_t num, float electric_angle)
{
    //定义电流变量
    CURRENT_s current;
    // 1. 安全检查
    if (num > NUM_MOTORS - 1)
    {
        current.iq = 0.0f;
        current.id = 0.0f;
        return current;
    }

    // 2. 获取当前电机结构体指针
    MOTOR_s* m = &motor[num];
    
    // 3. 获取三相电流
    float ia = 0.0f, ib = 0.0f;
    
    switch (num)
    {
        case M0:
            ia = DIR * (AD_INJ_value[IA_M0] - (uint16_t)m->zero_bias_ia);
            ib = DIR * (AD_INJ_value[IB_M0] - (uint16_t)m->zero_bias_ib);
            break;
        case M1:
            ia = -DIR * (AD_INJ_value[IA_M1] - (uint16_t)m->zero_bias_ia);
            ib = -DIR * (AD_INJ_value[IB_M1] - (uint16_t)m->zero_bias_ib);
            break;
        case M2:
            ia = DIR * (AD_value[IA_M2] - (uint16_t)m->zero_bias_ia);
            ib = DIR * (AD_value[IB_M2] - (uint16_t)m->zero_bias_ib);
            break;
        case M3:
            ia = DIR * (AD_value[IA_M3] - (uint16_t)m->zero_bias_ia);
            ib = DIR * (AD_value[IB_M3] - (uint16_t)m->zero_bias_ib);
            break;
    }

    // 4. 应用传感器增益和电阻换算
    ia *= CURRENT_SCALE;
    ib *= CURRENT_SCALE;
    //判断电流方向，以进行死区补偿
    if(ia > THRESHOLD)
        m->sign_ia = 1;
    else if(ia < -THRESHOLD)
        m->sign_ia = -1;
    else
        m->sign_ia = 0;

    if (ib > THRESHOLD)
        m->sign_ib = 1;
    else if (ib < -THRESHOLD)
        m->sign_ib = -1;
    else
        m->sign_ib = 0;

    // 5. Clarke变换
    float i_alpha = ia;
    float i_beta = (ia + 2.0f * ib) * INV_SQRT3;  // 使用预计算的1/sqrt(3)

    // 6. 预计算三角函数值
    float cos_theta = cosf(electric_angle);
    float sin_theta = sinf(electric_angle);

    // 7. Park变换计算Iq,Id
    current.id = i_alpha * cos_theta + i_beta * sin_theta;
    current.iq = -i_alpha * sin_theta + i_beta * cos_theta;

    return current;
}
