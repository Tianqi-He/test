//
// Created by k0921 on 25-7-9.
//
#include "tim.h"
#include "main.h"
#include "pwm.h"
#include "adc.h"
#include "My_ADC.h"
#include "Serial.h"
#include "My_Foc.h"
#include "AS5048.h"
#include "Test.h"
#include "Motor.h"
#include "Path.h"
#include "ShengGuang.h"
#include "Tracking.h"
#include "Lowpass_Filter.h"
#include <stdio.h>

//程序初始化
uint8_t init_over_flag = 0;
//云台位置初始化
uint8_t init_gimbal_flag = 0;
//ADC采集完成
uint8_t get_over[2] = {0};

//X轴云台运动方向
int8_t dir_speed = 1;
//Y轴云台当前位置
float pos = INIT_ANGLE_Y;
//初始化搜寻函数
uint8_t init_tracking_x = 1;
uint8_t init_tracking_y = 1;
//初始化寻找目标函数
uint8_t init_look_for_target = 1;

uint8_t buzeer_flag = 0;

//丢失状态
uint8_t lost_flag = 0;
uint16_t lost_t = 0;

// 全局状态变量
GimbalState gimbalState = STATE_INITIALIZING;
TargetDetection currentTarget = {0};


float lastValidPosX, lastValidPosY;

/**
 * @brief 用户初始化
 */
void User_Init(void)
{
    Motor_Init();//电机相关初始化
	ShengGuang_Init();
	Serial_Init();
	rdk_Init();
    Motor_PID_Init();
    PID_Tracking_Init();
	Current_Detection_Init();
	Zero_Find();//获取电机初始角度
    HAL_TIM_Base_Start(&htim6);   // 开启定时器
    // HAL_TIM_Base_Start_IT(&htim1);//开启定时中断
    HAL_TIM_Base_Start_IT(&htim5); // 开启定时中断
    Laser(1);
    init_over_flag = 1;
}

/**
 * @brief 主循环
 */
void User_Main_Loop(void)
{
	
}

/**
* @brief 定时器触发ADC采集完成中断（优先级0）
*/
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)//ADC中断
{
	if(hadc->Instance == ADC1)
	{
		get_over[0] = 1;
		AD_INJ_value[IB_M0] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
		AD_INJ_value[IA_M1] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
	}
	if(hadc->Instance == ADC2)
	{
		get_over[1] = 1;
		AD_INJ_value[IA_M0] = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
		AD_INJ_value[IB_M1] = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
	}
    //串口接收数据
    if (rx_finished)
    {
        Serial_Get_Data();
    }
    //初始化完成
	if(init_over_flag)
	{
        //======================串口打印调试======================
		if(get_over[0] == 1 && get_over[1] == 1)
		{
            // printf("%.6f, %.6f\n", motor[X].zero_bias_angle, motor[Y].zero_bias_angle);
            printf("%.2f, %d, %.2f, %.2f\n", position_x_pid.error, currentTarget.lastSeen, rdk_DATA.Cx, rdk_DATA.Cy);
            get_over[0] = 0;
			get_over[1] = 0;
		}
        //======================串口打印调试======================

        //=======================云台控制=========================

        if (init_over_flag)
        {
//            // 更新目标信息
//            currentTarget.cx = rdk_DATA.Cx;
//            currentTarget.cy = rdk_DATA.Cy;

//            uint16_t current_time = __HAL_TIM_GetCounter(&htim6);
//            float deltaT;

//             if (currentTarget.lastSeen > current_time)
//                deltaT = (htim6.Instance->ARR - currentTarget.lastSeen + current_time) / 8.0f * 1e-6f;
//            else
//                deltaT = (current_time - currentTarget.lastSeen) / 8.0f * 1e-6f;

//            if (deltaT < 0.0f || deltaT >= 0.005f)
//                deltaT = 0.001f;

//            if (deltaT <= 0.0f)
//                deltaT = 0.0015f;

//            currentTarget.lastSeen = current_time;

//            // currentTarget.lastSeen = HAL_GetTick();

//            // 目标有效性检测 (基于持续时间和位置稳定性)
//            static uint16_t validCounter = 0;
//            static uint16_t prevCx = 0, prevCy = 0;

//            if (abs(currentTarget.cx - prevCx) < 20 &&
//                abs(currentTarget.cy - prevCy) < 20)
//            {
//                validCounter = MIN(validCounter +2, 100);//+1
//            }
//            else
//            {
//                validCounter = MAX(validCounter - 1, 0);//-5
//            }

//            currentTarget.valid = validCounter;
//            prevCx = currentTarget.cx;
//            prevCy = currentTarget.cy;

//            // 状态机处理
//            switch (gimbalState)
//            {
//                case STATE_INITIALIZING:
//                    if (init_gimbal_flag == 0)
//                    {
//                        init_gimbal_flag = Gimbal_Position_Init(INIT_ANGLE_X, INIT_ANGLE_Y);
//                    }
//                    else if (currentTarget.valid > 60)
//                    {
//                        gimbalState = STATE_TRACKING;
//                    }
//                    else
//                    {
//                        gimbalState = STATE_SEARCHING;
//                    }
//                    break;

//                case STATE_TRACKING:
//                    if (currentTarget.valid < 30)
//                    {
//                        gimbalState = STATE_LOST;
//                        // 保存最后有效位置
//                        lastValidPosX = motor[X].unlimited_shaft_angle;
//                        lastValidPosY = motor[Y].unlimited_shaft_angle;
//                    }
//                    else
//                    {
//                        dir_speed = Tracking_X(&init_tracking_x, currentTarget.cx, 10, 0.8f);
//                        pos = Tracking_Y(&init_tracking_y, currentTarget.cy, 10, 0.8f);

//                        if (rdk_DATA.stay_flag && currentTarget.valid > 80)
//                        {
//                            buzeer_flag = 1;
//                            // Buzzer(1);
//                        }
//                        // else
//                        // {
//                        //     Buzzer(0);
//                        // }
//                    }
//                    break;

//                case STATE_SEARCHING:
//                    if (currentTarget.valid > 60)
//                    {
//                        gimbalState = STATE_TRACKING;
//                        init_tracking_x = 1;
//                        init_tracking_y = 1;
//                        init_look_for_target = 1;
//                    }
//                    else
//                    {
//                        // Search_Pattern();
//                        Look_For_Target(dir_speed, pos, &init_look_for_target, -50, 60, 2, 0.5f);
//                    }
//                    break;

//                case STATE_LOST:
//                    if (currentTarget.valid > 60)
//                    {
//                        lost_flag = 0;
//                        gimbalState = STATE_TRACKING;
//                    }
//                    // else if (HAL_GetTick() - currentTarget.lastSeen > 3000)
//                    else if (lost_t > 300)//3s
//                    {
//                        lost_flag = 0;
//                        gimbalState = STATE_SEARCHING;
//                    }
//                    else
//                    {
//                        lost_flag = 1;
//                        // 返回最后已知位置
//                        SVPWM_Position_Speed_Current_Loop(&motor[X], lastValidPosX, 20, 0.8f);
//                        SVPWM_Position_Speed_Current_Loop(&motor[Y], lastValidPosY, 20, 0.8f);
//                    }
//                    break;
//            }
//        }

        //云台位置初始化
        if(init_gimbal_flag == 0)
        {
            init_gimbal_flag = Gimbal_Position_Init(INIT_ANGLE_X, INIT_ANGLE_Y);
        }
        //云台位置初始化完成
        else
        {

             //发现目标
             if ((rdk_DATA.Cx != 630 || rdk_DATA.Cx != 650) && rdk_DATA.Cy != 360)
             {
                //进行追踪
                dir_speed = Tracking_X(&init_tracking_x, rdk_DATA.Cx, 10, 0.8f);
                pos = Tracking_Y(&init_tracking_y, rdk_DATA.Cy, 10, 0.8f);

                if (rdk_DATA.stay_flag)
                    buzeer_flag = 1;
                init_look_for_target = 1;
             }
             //丢失/未发现目标
             else
             {
                 Look_For_Target(dir_speed, pos, &init_look_for_target, -60, 150, 1, 0.8f);
                 init_tracking_x = 1;
                 init_tracking_y = 1;
             }
        }
        //=======================云台控制=========================
		}
	}
}


/**
 * @brief 100khz定时中断（优先级2）
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5)
    {
        static uint16_t t = 0;
        if (init_over_flag)
        {
            //丢失时间测量
            if(lost_flag == 1)
                lost_t++;
            else
                lost_t = 0;

            //声光报警
            if (buzeer_flag == 1)
            {
                t++;
                Buzzer(1);
				LED(1);
                if (t >= 300)
                {
					buzeer_flag = 0;
					Buzzer(0);
					LED(0);
                }
            }
            else
            {
                t = 0;
                Buzzer(0);
				LED(0);
            }
        }
    }
}
