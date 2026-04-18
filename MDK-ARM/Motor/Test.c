#include "Motor.h"
#include "AS5048.h"
#include "My_Foc.h"
#include "Test.h"
#include "Lowpass_Filter.h"
#include "Tracking.h"


// 初始化卡尔曼滤波器
void Kalman_Init(KalmanFilter *kf, float q, float r, float initial_value)
{
    kf->q = q;
    kf->r = r;
    kf->x = initial_value;
    kf->p = 1.0f; // 初始估计协方差
}

// 卡尔曼滤波更新
float Kalman_Update(KalmanFilter *kf, float measurement)
{
    // 预测步骤
    kf->p = kf->p + kf->q;

    // 更新步骤
    kf->k = kf->p / (kf->p + kf->r);
    kf->x = kf->x + kf->k * (measurement - kf->x);
    kf->p = (1 - kf->k) * kf->p;

    return kf->x;
}

float MIN(float a, float b)
{
    return (a < b) ? a : b;
}

float MAX(float a, float b)
{
    return (a > b) ? a : b;
}

// 增强型X轴追踪控制
int8_t Enhanced_Tracking_X(uint8_t *init_flag, float target_x, float max_speed, float max_iq)
{
    static KalmanFilter kf_x;
    static float prev_target = X_CENTER;
    static uint32_t last_time = 0;
    static LOWPASS_s lowpass_speed;
    static uint8_t div_f = 0;

    Adaptive_PID_Tuning();

    if (*init_flag)
    {
        // 增大过程噪声协方差(q)使滤波器对快速变化更敏感
        // 减小测量噪声协方差(r)提高对传感器数据的信任度
        Kalman_Init(&kf_x, 0.01f, 0.1f, X_CENTER); // 原值(0.01f, 0.1f)
        prev_target = X_CENTER;
        last_time = __HAL_TIM_GetCounter(&htim6);
        *init_flag = 0;
    }

    // 计算时间差
    // uint32_t current_time = HAL_GetTick();
    // float deltaT = (current_time - last_time) / 1000.0f;
    // last_time = current_time;
    uint16_t current_time = __HAL_TIM_GetCounter(&htim6);
    float deltaT;

    if (last_time > current_time)
        deltaT = (htim6.Instance->ARR - last_time + current_time) / 8.0f * 1e-6f;
    else
        deltaT = (current_time - last_time) / 8.0f * 1e-6f;

    if (deltaT < 0.0f || deltaT >= 0.005f)
        deltaT = 0.001f;

    if (deltaT <= 0.0f)
        deltaT = 0.0015f;

    last_time = current_time;

    // 卡尔曼滤波平滑目标位置
    float filtered_target = Kalman_Update(&kf_x, target_x);

    // 速度预测 (基于位置变化率)
    float target_velocity = (filtered_target - prev_target) / deltaT;
    prev_target = filtered_target;

    float velocity_command;
    
    // 位置控制 (带速度前馈)
    PID_Controller(&position_x_pid, X_CENTER, filtered_target);
    position_x_pid.value = Limit(-max_speed, max_speed, position_x_pid.value);

    // 速度前馈补偿
    velocity_command = position_x_pid.value + K_VFF_X * target_velocity;

    // 自适应减速区
    float error = fabsf(position_x_pid.error);
    if (error < 50.0f && error > 20.0f)
    {
        velocity_command = Limit(-10, 10, velocity_command);
    }
    else if (error <= 20.0f && error > 10.0f)
    {
        velocity_command = Limit(-5, 5, velocity_command);
    }
    else if (error < 10.0f)
    {
        velocity_command = 0;
    }

    // 速度控制
    Motor_Get_Speed(&motor[X]);
    motor[X].speed = Lowpassfilter(0.01f, motor[X].speed, &lowpass_speed);
    PID_Controller(&speed_x_pid, motor[X].speed, velocity_command);
    speed_x_pid.value = Limit(-max_iq, max_iq, speed_x_pid.value);

    // 电流控制
    SVPWM_Current_Loop(&motor[X], speed_x_pid.value, 0.0f);

    return (motor[X].speed >= 0) ? 1 : -1;
}

// 增强型Y轴追踪控制
int8_t Enhanced_Tracking_Y(uint8_t *init_flag, float target_y, float max_speed, float max_iq)
{
    static KalmanFilter kf_y;
    static float prev_target = Y_CENTER;
    static uint32_t last_time = 0;
    static LOWPASS_s lowpass_speed;
    static uint8_t div_f = 0;

    Adaptive_PID_Tuning();

    if (*init_flag)
    {
        // 增大过程噪声协方差(q)使滤波器对快速变化更敏感
        // 减小测量噪声协方差(r)提高对传感器数据的信任度
        Kalman_Init(&kf_y, 0.01f, 0.1f, Y_CENTER); // 原值(0.01f, 0.1f)
        prev_target = Y_CENTER;
        last_time = __HAL_TIM_GetCounter(&htim6);
        *init_flag = 0;
    }

    // 计算时间差
    // uint32_t current_time = HAL_GetTick();
    // float deltaT = (current_time - last_time) / 1000.0f;
    // last_time = current_time;
    uint16_t current_time = __HAL_TIM_GetCounter(&htim6);
    float deltaT;

    if (last_time > current_time)
        deltaT = (htim6.Instance->ARR - last_time + current_time) / 8.0f * 1e-6f;
    else
        deltaT = (current_time - last_time) / 8.0f * 1e-6f;

    if (deltaT < 0.0f || deltaT >= 0.005f)
        deltaT = 0.001f;

    if (deltaT <= 0.0f)
        deltaT = 0.0015f;

    last_time = current_time;

    // 卡尔曼滤波平滑目标位置
    float filtered_target = Kalman_Update(&kf_y, target_y);

    // 速度预测 (基于位置变化率)
    float target_velocity = (filtered_target - prev_target) / deltaT;
    prev_target = filtered_target;

    float velocity_command;
    if (div_f++ == 99)
    {
        div_f = 0;
        // 位置控制 (带速度前馈)
        PID_Controller(&position_y_pid, Y_CENTER, filtered_target);
        position_y_pid.value = Limit(-max_speed, max_speed, position_y_pid.value);

        // 速度前馈补偿
        velocity_command = position_y_pid.value + K_VFF_Y * target_velocity;
    }

    // 自适应减速区
    float error = fabsf(position_y_pid.error);
    if (error < 50.0f && error > 20.0f)
    {
        velocity_command = Limit(-10, 10, velocity_command);
    }
    else if (error <= 20.0f && error > 10.0f)
    {
        velocity_command = Limit(-5, 5, velocity_command);
    }
    else if (error < 10.0f)
    {
        velocity_command = 0;
    }

    // 速度控制
    Motor_Get_Speed(&motor[Y]);
    motor[Y].speed = Lowpassfilter(0.01f, motor[Y].speed, &lowpass_speed);
    PID_Controller(&speed_y_pid, motor[Y].speed, velocity_command);
    speed_y_pid.value = Limit(-max_iq, max_iq, speed_y_pid.value);

    // 电流控制
    SVPWM_Current_Loop(&motor[Y], speed_y_pid.value, 0.0f);

    motor[Y].unlimited_shaft_angle = Motor_Get_UnLimted_Angle(Y);

    return motor[Y].unlimited_shaft_angle;
}

// 智能搜索模式
void Search_Pattern(void)
{
    static uint8_t searchPhase = 0;
    static uint32_t phaseStartTime = 0;
    const float searchAreas[][4] = {
        {INIT_ANGLE_X - 30, INIT_ANGLE_Y - 20, INIT_ANGLE_X + 30, INIT_ANGLE_Y - 20}, // 上
        {INIT_ANGLE_X - 40, INIT_ANGLE_Y, INIT_ANGLE_X + 40, INIT_ANGLE_Y},           // 中
        {INIT_ANGLE_X - 30, INIT_ANGLE_Y + 20, INIT_ANGLE_X + 30, INIT_ANGLE_Y + 20}  // 下
    };

    if (searchPhase == 0)
    {
        phaseStartTime = __HAL_TIM_GetCounter(&htim6);
        searchPhase = 1;
    }

    // 计算当前相位进度 (0-1)
    float progress = (__HAL_TIM_GetCounter(&htim6) - phaseStartTime) / 8.0f * 1e-6f / 2.0f; // 每区域2秒

    if (progress > 1.0f)
    {
        searchPhase = (searchPhase % 3) + 1; // 循环1-3区域
        phaseStartTime = __HAL_TIM_GetCounter(&htim6);
        progress = 0;
    }

    // 计算当前目标位置
    float targetX = searchAreas[searchPhase - 1][0] +
                    progress * (searchAreas[searchPhase - 1][2] - searchAreas[searchPhase - 1][0]);
    float targetY = searchAreas[searchPhase - 1][1] +
                    progress * (searchAreas[searchPhase - 1][3] - searchAreas[searchPhase - 1][1]);

    // 平滑移动到目标位置
    SVPWM_Position_Speed_Current_Loop(&motor[X], targetX, 15, 0.5f);
    SVPWM_Position_Speed_Current_Loop(&motor[Y], targetY, 15, 0.5f);
}

// 自适应PID调整
void Adaptive_PID_Tuning(void)
{
    // static LOWPASS_s lowpass_speed;
    // 根据误差动态调整位置环增益
    float errorX = fabsf(position_x_pid.error);
    float errorY = fabsf(position_y_pid.error);

    // X轴自适应
    if (errorX > 50.0f)
    {
        // 高速大误差状态：提高D增益抑制超调
        position_x_pid.kp = 0.0325f;
        position_x_pid.ki = 0.0001f; // 降低积分作用
        position_x_pid.kd = 0.3f;    // 提高微分增益
    }
    else if (errorX > 20.0f)
    {
        // 中速状态：平衡参数
        position_x_pid.kp = 0.01f;
        position_x_pid.ki = 0.001f;
        position_x_pid.kd = 0.15f;
    }
    else
    {
        // 低速/稳定状态：标准参数
        position_x_pid.kp = 0.01f;
        position_x_pid.ki = 0.001f;
        position_x_pid.kd = 0.1f;
    }

    // // 根据目标速度调整前馈增益
    // Motor_Get_Speed(&motor[X]);
    // motor[X].speed = Lowpassfilter(0.01f, motor[X].speed, &lowpass_speed);
    // float speedX = fabsf(motor[X].speed);

    // if (speedX > 30.0f)
    // {
    //     K_VFF_X = 0.5f;
    // }
    // else if (speedX > 10.0f)
    // {
    //     K_VFF_X = 0.3f;
    // }
    // else
    // {
    //     K_VFF_X = 0.0f;
    // }
}
