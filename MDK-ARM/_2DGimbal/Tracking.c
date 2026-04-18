#include "Motor.h"
#include "Path.h"
#include "My_Foc.h"
#include "Serial.h"
#include "Tracking.h"
#include "Lowpass_Filter.h"
#include "PID_Control.h"


//发现目标
uint8_t find_target;
uint16_t x, y;
// PID_s iq_x, id_x;
// PID_s iq_y, id_y;
PID_s speed_x_pid, speed_y_pid;
PID_s position_x_pid, position_y_pid;

//前馈增益
float K_VFF_X = 0;
float K_VFF_Y = 0;
//前馈可补偿的速度
float FORDWARE_COMP_X = 0;
float FORDWARE_COMP_Y = 0;
// 低通滤波的目标位置的截止频率，影响响应速度
float W_POS_X = 0.001f;
float W_POS_Y = 0.01f;

/**
 * @brief 函数功能：PID参数初始化
 */
void PID_Tracking_Init(void)
{
//=======================以下是X方向电机PID参数=======================
    //电流环参数
    PID_Init(&iq_pid[X], 6.4756f, 0.0175f, 0.0f, -2000, 2000);
    PID_Init(&id_pid[X], 2.34574f, 0.001f, 0.0f, -2000, 2000);
    //速度环参数
    PID_Init(&speed_x_pid, 0.08f, 0.002f, 0.15f, -1000, 1000);
    //位置环参数
    PID_Init(&position_x_pid, 0.03f, 0.0f, 0.1f, -100, 100);
    // 前馈增益
    K_VFF_X = 0.0f;
    //目标位置的截止频率
    W_POS_X = 0.01f;
    //前馈补偿的速度rad/s
    FORDWARE_COMP_X = 0;
//=======================以上是X方向电机PID参数=======================

//=======================以下是Y方向电机PID参数=======================
    // 电流环参数
    PID_Init(&iq_pid[Y], 6.4756f, 0.0175f, 0.0f, -2000, 2000);
    PID_Init(&id_pid[Y], 2.34574f, 0.015f, 0.0f, -2000, 2000);
    //速度环参数
    PID_Init(&speed_y_pid, 0.02f, 0.001f, 0.1f, -1000, 1000);
    //位置环参数
    PID_Init(&position_y_pid, 0.01f, 0.0f, 0.0f, -100, 100);
    // 前馈增益
    K_VFF_Y = 0.0f;
    //目标位置的截止频率
    W_POS_Y = 0.1f;
    //前馈补偿的速度rad/s
    FORDWARE_COMP_Y = 0;
//=======================以上是Y方向电机PID参数=======================
}

/**
 * @brief 函数功能：二维云台位置初始化
 * @param pos_x [X轴云台初始位置]
 * @param pos_y [Y轴云台初始位置]
 * @return 初始化完成返回1，未完成返回0
 */
uint8_t Gimbal_Position_Init(float pos_x, float pos_y)
{
    SVPWM_Position_Speed_Current_Loop(&motor[X], pos_x, 20, 0.8f);
    SVPWM_Position_Speed_Current_Loop(&motor[Y], pos_y, 20, 0.8f);

    float x_pos_err = motor[X].unlimited_shaft_angle - pos_x;
    float y_pos_err = motor[Y].unlimited_shaft_angle - pos_y;

    if (fabsf(x_pos_err) < 0.1f && fabsf(y_pos_err) < 0.1f)
        return 1;
    else
        return 0;
}

/**
 * brief 函数功能：判断是否丢失目标
 */
uint8_t is_lost_target(void)
{
    if (rdk_DATA.Cy == 360 && (rdk_DATA.Cx == 630 || rdk_DATA.Cx == 650))
        return 1;
    else
        return 0;
}


/**
* @brief 函数功能：云台X方向的跟踪到画面X轴中心
* @param init_flag 初始化标志位
* @param target_x [目标x轴位置，单位：像素]
* @param max_speed [最大速度， 单位：rad/s]
* @param max_iq [最大iq电流，单位：A]
* @return 速度方向，正向为1，反向为-1
*/
int8_t Tracking_X(uint8_t *init_flag, float target_x, float max_speed, float max_iq)
{
    //速度和位置的低通滤波结构体
    static LOWPASS_s lowapss_speed;
    static LOWPASS_s lowapss_pos;
    static LOWPASS_s lowpass_feedforward_x; // X轴前馈滤波
    // 分频系数
    static uint8_t div_f = 0;

    //上次位置
    static float last_x = 0;
    
    //时间差
    float deltaT = 0.0;
    //当前时间和上次时间
    static uint16_t now_t, last_t;

    //获取当前时间
    now_t = htim6.Instance->CNT;

    // 首次使用进行初始化
    if (*init_flag)
    {
        // 对上次目标位置进行初始化
        last_x = target_x;
        // 对上次的时间进行初始化
        last_t = now_t;
        *init_flag = 0;
        return 1; // 首次不执行控制
    }

    if (last_t > now_t)
        deltaT = (htim6.Instance->ARR - last_t + now_t) * (1.0f / (8e6f));//8MHz时钟
    else
        deltaT = (now_t - last_t) * (1.0f / (8e6f));

    // 防止除零和负时间（处理定时器重置）
    if (deltaT <= 0 || deltaT > 0.1f) // 超过100ms视为异常
        deltaT = 0.001f;              // 默认1ms周期

    last_t = now_t;

    //对目标位置进行低通滤波
    target_x = Lowpassfilter(W_POS_X, target_x, &lowapss_pos);

    // // 获取当前位置
    // motor[X].unlimited_shaft_angle = Motor_Get_UnLimted_Angle(X);

    // 速度前馈
    float feedforward = (target_x - last_x) / deltaT;
    feedforward = Lowpassfilter(0.3f, feedforward, &lowpass_feedforward_x);
    last_x = target_x;

    //获取当前速度
    Motor_Get_Speed(&motor[X]);
    motor[X].speed = Lowpassfilter(0.01f, motor[X].speed, &lowapss_speed);
    // PID调制
    if (div_f++ == 4)
    {
        div_f = 0;
        PID_Controller(&position_x_pid, X_CENTER, target_x);
        position_x_pid.value = Limit(-max_speed, max_speed, position_x_pid.value);

        // //仅在差距较大时使用前馈
        // if (fabsf(position_x_pid.error) > 200)
        //     K_VFF_X = 0.5f;
        // else
        //     K_VFF_X = 0.0f;

        // 对速度前馈的补偿(-10~10)
        float velocity_command = position_x_pid.value + K_VFF_X * feedforward;

        velocity_command = Limit(-max_speed - FORDWARE_COMP_X, max_speed + FORDWARE_COMP_X, velocity_command);

        //在阈值范围内减速
        if(fabsf(position_x_pid.error) < 40 && fabsf(position_x_pid.error) > 20)
            velocity_command = Limit(-5, 5, velocity_command);
        else if (fabsf(position_x_pid.error) < 20 && fabsf(position_x_pid.error) > 10)
            velocity_command = Limit(-2, 2, velocity_command);
        else if (fabsf(position_x_pid.error) < 10)
            velocity_command = Limit(-0, 0, velocity_command);

        PID_Controller(&speed_x_pid, motor[X].speed, velocity_command);
        speed_x_pid.value = Limit(-max_iq, max_iq, speed_x_pid.value);
    }

    // 电流内环
    SVPWM_Current_Loop(&motor[X], speed_x_pid.value, 0.0f);

    //返回速度方向
    if(motor[X].speed >= 0)
        return 1;
    else
        return -1;
}

/**
 * @brief 函数功能：云台Y方向的跟踪，跟踪目标到画面y轴中心
 * @param init_flag 初始化标志位
 * @param target_y [目标y轴位置,单位：像素]
 * @param max_speed [最大速度， 单位：rad/s]
 * @param max_iq [最大iq电流，单位：A]
 * @return 返回Y轴云台当前位置
 */
float Tracking_Y(uint8_t *init_flag, float target_y, float max_speed, float max_iq)
{
    // 速度和位置的低通滤波结构体
    static LOWPASS_s lowapss_speed;
    static LOWPASS_s lowapss_pos;
    // // 分频系数
    // static uint8_t div_f = 0;

    // 上次位置
    static float last_y = 0;

    // 时间差
    float deltaT = 0.0;
    // 当前时间和上次时间
    static uint16_t now_t, last_t;

    // 获取当前时间
    now_t = htim6.Instance->CNT;

    // 首次使用进行初始化
    if (*init_flag)
    {
        // 对上次目标位置进行初始化
        last_y = target_y;
        // 对上次的时间进行初始化
        last_t = now_t;
        *init_flag = 0;
        return motor[Y].unlimited_shaft_angle; // 首次不执行控制
    }

    if (last_t > now_t)
        deltaT = (htim6.Instance->ARR - last_t + now_t) * (1.0f / (8e6f)); // 8MHz时钟
    else
        deltaT = (now_t - last_t) * (1.0f / (8e6f));

    // 防止除零和负时间（处理定时器重置）
    if (deltaT <= 0 || deltaT > 0.1f) // 超过100ms视为异常
        deltaT = 0.001f;              // 默认1ms周期

    last_t = now_t;


    // 对目标位置进行低通滤波
    target_y = Lowpassfilter(W_POS_Y, target_y, &lowapss_pos);
        

    // 获取当前位置和速度
    motor[Y].unlimited_shaft_angle = Motor_Get_UnLimted_Angle(Y);

    // 速度前馈
    float feedforward = (target_y - last_y) / deltaT;
    last_y = target_y;

    Motor_Get_Speed(&motor[Y]);
    motor[Y].speed = Lowpassfilter(0.01f, motor[Y].speed, &lowapss_speed);
    // PID调制
    // if (div_f++ == 4)
    // {
    //     div_f = 0;
        PID_Controller(&position_y_pid, Y_CENTER, target_y);
        position_y_pid.value = Limit(-max_speed, max_speed, position_y_pid.value);

        // 对速度前馈的补偿(-10~10)
        float velocity_command = position_y_pid.value;
        velocity_command = Limit(-max_speed - FORDWARE_COMP_Y, max_speed + FORDWARE_COMP_Y, velocity_command);

        PID_Controller(&speed_y_pid, motor[Y].speed, velocity_command);
        speed_y_pid.value = Limit(-max_iq, max_iq, speed_y_pid.value);
    // }

    // 电流内环
    SVPWM_Current_Loop(&motor[Y], speed_y_pid.value, 0.0f);

    return motor[Y].unlimited_shaft_angle;
}

/**
 * @brief 函数功能：X轴云台往返运动，Y轴云台固定位置
 * @param dir_x [X轴云台追踪时的运动方向]
 * @param pos_y [Y轴云台追踪时的位置]
 * @param init_dir [初始化标志]
 * @param max_left_angle [离初始位置的左边距离]
 * @param max_right_angle [离初始位置的右边距离]
 * @param taeget_speed [目标速度]
 * @param target_iq [目标电流]
 */
void Look_For_Target(int8_t dir_x, float pos_y, uint8_t *init_dir, float max_left_angle, float max_right_angle, float taeget_speed, float target_iq)
{
    //当前运动方向，默认正向
    static int8_t dir_now = 1;
    //当前目标速度
    static float target_speed_now = 0;
    motor[X].unlimited_shaft_angle = Motor_Get_UnLimted_Angle(X);
    //当前位置和初始位置的差值
    float dif_angle = INIT_ANGLE_X - motor[X].unlimited_shaft_angle;

    // 获取当前方向
    if (*init_dir == 1)
    {
        dir_now = dir_x;
        *init_dir = 0;
    }

    //若运动方向为正
    if(dir_now == 1)
    {
        //对目标速度进行缓冲
        if(target_speed_now > -taeget_speed)
            target_speed_now -= 300 * FUN_PERIOD;
        target_speed_now = Limit(-taeget_speed, taeget_speed, target_speed_now);
        SVPWM_Speed_Current_Loop(&motor[X], target_speed_now, target_iq);
        //到达右边位置，则反向运动
        if (dif_angle > max_right_angle)
            dir_now = -1;
    }
    else
    {
        // 对目标速度进行缓冲
        if (target_speed_now < taeget_speed)
            target_speed_now += 300 * FUN_PERIOD;
        target_speed_now = Limit(-taeget_speed, taeget_speed, target_speed_now);
        SVPWM_Speed_Current_Loop(&motor[X], target_speed_now, target_iq);
        //到达左边位置，则反向运动
        if (dif_angle < max_left_angle)
            dir_now = 1;
    }

    //Y轴云台固定位置
    SVPWM_Position_Speed_Current_Loop(&motor[Y], 212, taeget_speed, target_iq);
}

