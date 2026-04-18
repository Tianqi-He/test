#include "main.h"
#include "Delay.h"
#include "My_Foc.h"
#include "PID_Control.h"
#include <main.h>

/**
 * @brief 函数功能：PID参数初始化
 */
void PID_Init(PID_s *pid, float kp, float ki, float kd, float i_min, float i_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->error = 0;
    pid->error_P = 0;
    pid->error_I = 0;
    pid->error_D = 0;
    pid->error_last = 0;
    pid->value = 0;
    pid->integral_max = i_max; // 根据需求设置
    pid->integral_min = i_min;
    pid->i_flag = 0;
}

/**
 * @brief 函数功能PID控制器
 * @param pid [PID结构体指针]
 * @param real_val [实际值]
 * @param target_val [目标值]
 * @param [最终输出]pid->value
 * @note 使用前先设置好kp,ki,kd和pid->error_I的最大值integral_max,最小值integral_min
 */
void PID_Controller(PID_s *pid, float real_val, float target_val)
{
    pid->error = target_val - real_val;
    pid->error_P = pid->error;
    // //对积分饱和时误差仍较大时的处理
    // if(pid->error >= 0)
    // {
    //     if (pid->error_I == pid->integral_max)
    //     {
    //         if (fabsf(pid->error) >= TOLERATE_ERROR)
    //             pid->i_flag = 1; // 正向积分饱和且误差较大时进入反向积分
    //     }
    //     else if (pid->error_I == pid->integral_min)
    //     {
    //         if (fabsf(pid->error) >= TOLERATE_ERROR)
    //             pid->i_flag = 0; // 反向积分饱和且误差较大时进入反向积分
    //     }
    // }
    // else
    // {
    //     if (pid->error_I == pid->integral_min)
    //     {
    //         if (fabsf(pid->error) >= TOLERATE_ERROR)
    //             pid->i_flag = 1; // 正向积分饱和且误差较大时进入反向积分
    //     }
    //     else if (pid->error_I == pid->integral_max)
    //     {
    //         if (fabsf(pid->error) >= TOLERATE_ERROR)
    //             pid->i_flag = 0; // 反向积分饱和且误差较大时进入反向积分
    //     }
    // }

    // if (pid->i_flag == 0)//正向积分
    // {
        pid->error_I += pid->error;
    // }
    // else if (pid->i_flag == 1) // 反向积分
    // {
    //     pid->error_I -= pid->error;
    // }
    pid->error_D = pid->error - pid->error_last;
    pid->error_last = pid->error;

    //I的限幅
    pid->error_I = Limit(pid->integral_min, pid->integral_max, pid->error_I);

    pid->value = pid->kp * pid->error_P + pid->ki * pid->error_I + pid->kd * pid->error_D;
}

/**
 * @brief 函数功能:针对旋转角度的PID控制器
 * @param pid [PID结构体指针]
 * @param real_yaw [实际值]
 * @param target_yaw [目标值，范围[-180,180]]
 * @param [最终输出]pid->value
 * @note 使用前先设置好kp,ki,kd和pid->error_I的最大值integral_max,最小值integral_min
 */
void PID_Controller_Angle(PID_s *pid, float real_yaw, float target_yaw)
{
    //[-180,180]范围的角度
    pid->error = target_yaw - real_yaw;
    //当实际与目标差值过大，则将角度换成[0,360]范围
    if (fabsf(pid->error) > 180)
    {
        if (target_yaw < 0)
            target_yaw += 360;
        if (real_yaw < 0)
            real_yaw += 360;

        pid->error = target_yaw - real_yaw;
    }

    pid->error_P = pid->error;
    // 对积分饱和时误差仍较大时的处理
    if (pid->error >= 0)
    {
        if (pid->error_I == pid->integral_max)
        {
            if (fabsf(pid->error) >= TOLERATE_ERROR)
                pid->i_flag = 1; // 正向积分饱和且误差较大时进入反向积分
        }
        else if (pid->error_I == pid->integral_min)
        {
            if (fabsf(pid->error) >= TOLERATE_ERROR)
                pid->i_flag = 0; // 反向积分饱和且误差较大时进入反向积分
        }
    }
    else
    {
        if (pid->error_I == pid->integral_min)
        {
            if (fabsf(pid->error) >= TOLERATE_ERROR)
                pid->i_flag = 1; // 正向积分饱和且误差较大时进入反向积分
        }
        else if (pid->error_I == pid->integral_max)
        {
            if (fabsf(pid->error) >= TOLERATE_ERROR)
                pid->i_flag = 0; // 反向积分饱和且误差较大时进入反向积分
        }
    }

    if (pid->i_flag == 0) // 正向积分
    {
        pid->error_I += pid->error;
    }
    else if (pid->i_flag == 1) // 反向积分
    {
        pid->error_I -= pid->error;
    }
    pid->error_D = pid->error - pid->error_last;
    pid->error_last = pid->error;

    // I的限幅
    pid->error_I = Limit(pid->integral_min, pid->integral_max, pid->error_I);

    pid->value = pid->kp * pid->error_P + pid->ki * pid->error_I + pid->kd * pid->error_D;
}
