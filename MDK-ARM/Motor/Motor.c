#include "Motor.h"
#include "AS5048.h"
#include "My_Foc.h"
#include "My_ADC.h"
#include "Table.h"
#include "pwm.h"
//#include "Path.h"
#include "Lowpass_Filter.h"
#include "PID_Control.h"

MOTOR_s motor[NUM_MOTORS];//各电机的结构体
PID_s iq_pid[NUM_MOTORS], id_pid[NUM_MOTORS]; // 电流环的PID结构体
PID_s speed_pid[NUM_MOTORS];//速度环的PID结构体
PID_s position_pid[NUM_MOTORS];//位置环的PID结构体

CURRENT_s test_current;

/**
 * @brief 函数功能：PID各参数初始化
 */
void Motor_PID_Init(void)
{
//***************以下为电机0的参数*********************//
    //=============以下为电流环PID===============
    iq_pid[M0].kp = 6.4756f;//带宽 * 相电感 * 2pi
    iq_pid[M0].ki = 0.0175f;//带块 * 相电阻 * 2pi / 积分时间
    iq_pid[M0].kd = 0.0f;
    iq_pid[M0].integral_max = 2000;
    iq_pid[M0].integral_min = -2000;
	
    id_pid[M0].kp = 2.34574f;
    id_pid[M0].ki = 0.001f;
    id_pid[M0].kd = 0.0f;
//    id_pid[M0].kp = iq_pid[M0].kp;
//    id_pid[M0].ki = iq_pid[M0].ki;
//    id_pid[M0].kd = iq_pid[M0].kd;
    id_pid[M0].integral_max = iq_pid[M0].integral_max;
    id_pid[M0].integral_min = iq_pid[M0].integral_min; // Id和Iq赋予同
    //=============以上为电流环PID===============

    //=============以下为速度环PID===============
    speed_pid[M0].kp = 0.1f;//若跑飞则修改符号
    speed_pid[M0].ki = 0.005f;
    speed_pid[M0].kd = 0.05f;
    speed_pid[M0].integral_max = 1000;
    speed_pid[M0].integral_min = -1000;
    //=============以上为电流环PID===============

    //=============以下为位置环PID===============
    position_pid[M0].kp = 0.5f;
    position_pid[M0].ki = 0.0f;
    position_pid[M0].kd = 0.1f;
    position_pid[M0].integral_max = 100;
    position_pid[M0].integral_min = -100;
    //=============以上为位置环PID===============
//***************以上为电机0的参数*********************//

//***************以下为电机2的参数*********************//
    //=============以下为速度环PID===============
    speed_pid[M2].kp = 1.0f; // 若跑飞则修改符号
    speed_pid[M2].ki = 0.0f;
    speed_pid[M2].kd = 0.01f;
    speed_pid[M2].integral_max = 20000;
    speed_pid[M2].integral_min = -20000;
    //=============以上为电流环PID===============

    //=============以下为位置环PID===============
    position_pid[M2].kp = 1.85f;
    position_pid[M2].ki = 0.001f;
    position_pid[M2].kd = 0.0f;
    position_pid[M2].integral_max = 20000;
    position_pid[M2].integral_min = -20000;
    //=============以上为位置环PID===============
//***************以上为电机2的参数*********************//

    //***************以下为电机1的参数*********************//
    //=============以下为电流环PID===============
    iq_pid[M1].kp = 6.4756f; // 带宽 * 相电感 * 2pi
    iq_pid[M1].ki = 0.0175f; // 带块 * 相电阻 * 2pi / 积分时间
    iq_pid[M1].kd = 0.0f;
    iq_pid[M1].integral_max = 2000;
    iq_pid[M1].integral_min = -2000;

    id_pid[M1].kp = 2.34574f;
    id_pid[M1].ki = 0.015f;
    id_pid[M1].kd = 0.0f;
    //    id_pid[M0].kp = iq_pid[M0].kp;
    //    id_pid[M0].ki = iq_pid[M0].ki;
    //    id_pid[M0].kd = iq_pid[M0].kd;
    id_pid[M1].integral_max = iq_pid[M1].integral_max;
    id_pid[M1].integral_min = iq_pid[M1].integral_min; // Id和Iq赋予同
    //=============以上为电流环PID===============

    //=============以下为速度环PID===============
    speed_pid[M1].kp = 0.03f; // 若跑飞则修改符号
    speed_pid[M1].ki = 0.002f;
    speed_pid[M1].kd = 0.1f;
    speed_pid[M1].integral_max = 1000;
    speed_pid[M1].integral_min = -1000;
    //=============以上为电流环PID===============

    //=============以下为位置环PID===============
    position_pid[M1].kp = 0.5f;
    position_pid[M1].ki = 0.001f;
    position_pid[M1].kd = 0.2f;
    position_pid[M1].integral_max = 100;
    position_pid[M1].integral_min = -100;
    //=============以上为位置环PID===============
//***************以上为电机1的参数*********************//

//***************以下为电机3的参数*********************//
    //=============以下为速度环PID===============
    speed_pid[M3].kp = 1.0f; // 若跑飞则修改符号
    speed_pid[M3].ki = 0.001f;
    speed_pid[M3].kd = 0.0f;
    speed_pid[M3].integral_max = 20000;
    speed_pid[M3].integral_min = -20000;
    //=============以上为电流环PID===============

    //=============以下为位置环PID===============
    position_pid[M3].kp = 1.85f;
    position_pid[M3].ki = 0.001f;
    position_pid[M3].kd = 0.0f;
    position_pid[M3].integral_max = 20000;
    position_pid[M3].integral_min = -20000;
    //=============以上为位置环PID===============
//***************以上为电机3的参数*********************//
}

/**
 * @brief 电机初始化
 */
void Motor_Init(void)
{
    //PWM输出初始化
    PWM_Init();
    //电机参数初始化
    for (int i = 0;i < NUM_MOTORS;i++)
    {
        motor[i] = (MOTOR_s)
        {
            .num = i,  // 电机序号
            .mode = 0, // 默认控制模式
            .dir = 1,  // 默认方向
            .sign_ia = 0,
            .sign_ib = 0, // 默认方向
            .ua = 0.0f,
            .ub = 0.0f,
            .uc = 0.0f, // 三相电压清零
            .u_alpha = 0.0f,
            .u_beta = 0.0f,         // αβ电压清零
            .electric_angle = 0.0f, // 电角度归零
            .shaft_angle = 0.0f,//机械角度归零
            .unlimited_shaft_angle = 0.0f,//不限范围的机械角度归零
            .zero_bias_angle = 0.0f,
            .zero_bias_ia = 0.0f,
            .zero_bias_ib = 0.0f, // 零点偏差清零
            .ccra = 0,
            .ccrb = 0,
            .ccrc = 0, // 三相占空比为0
            .current.iq = 0.0f,
            .current.id = 0.0f,
            .as5048_status.init_flag = 0
        };
    }
    motor[M1].zero_bias_angle = 151.159134f;
    motor[M0].zero_bias_angle = 112.440941f;
    //根据接线不同修改正负
    // motor[M1].dir = -1;
    // motor[M3].dir = -1;
}

/**
 * @brief 将角度转换为弧度0~2Π
 * @param angle 角度制
 * @return float 弧度制0~2Π
 */
float NormalizeAngle(float angle)
{
    float a = fmod(angle, 360.0f);
    float b = ((a >= 0) ? a : (a + 360));
    return b / 180 * PI;
}

/**
 * @brief 函数功能：获取累计角度
 * @param num [电机编号]
 * @return angle_accumulated[num] [单位：度]
 */
float Motor_Get_UnLimted_Angle(uint8_t num)
{
    // 获取当前编码器绝对角度角度（0~360度）
    float angle_now = GetAngle_Limited(num);
    // 获取当前编码器相对角度角度（-180~180度）
    // float angle_now = GetAngle_StarZero(num);

    // 静态变量存储每个电机的状态
    static float angle_last[NUM_MOTORS] = {0};    // 上一次的有限角度
    static float angle_accumulated[NUM_MOTORS] = {0}; // 累计角度（无限制）
    static uint8_t initialized[NUM_MOTORS] = {0};     // 初始化标志

    // 检查是否是第一次调用该电机
    if (!initialized[num])
    {
        angle_last[num] = angle_now;
        angle_accumulated[num] = angle_now;
        initialized[num] = 1;
        return angle_accumulated[num];
    }

    // 计算角度差值
    float delta = angle_now - angle_last[num];

    // 处理180°边界跳变（关键步骤）
    // 针对-180~180度范围优化跳变检测
    if (delta > 180.0f)
    {
        delta -= 360.0f; // 正向跨过180°边界
    }
    else if (delta < -180.0f)
    {
        delta += 360.0f; // 负向跨过180°边界
    }

    // // 处理360°边界跳变（关键步骤）
    // if (delta > 180.0f)
    // {
    //     delta -= 360.0f; // 正向跨过360°边界
    // }
    // else if (delta < -180.0f)
    // {
    //     delta += 360.0f; // 负向跨过360°边界
    // }

    // 更新累计角度
    angle_accumulated[num] += delta;

    // 保存当前角度供下次使用
    angle_last[num] = angle_now;

    return angle_accumulated[num];
}


/**
 * @brief 函数功能：电机获取电角度\n
 * @param [输入]motor->num电机序号
 * @param [输出]motor->electric_angle电角度
 * @note 使用前要先获取电机机械角度和电角度的偏差motor->zero_bias_angle和角度传感器方向motor->dir
 */
void Motor_Get_Electric_Angle(MOTOR_s * motor)
{
    motor->shaft_angle = GetAngle_Limited(motor->num);
    motor->electric_angle = NormalizeAngle((motor->shaft_angle - motor->zero_bias_angle) * MOTOR_PP * motor->dir);
}

/**
 * @brief 函数功能：电机获取角速度[单位rad/s]
 * @param motor [电机相关结构体]
 * @param [最终输出] motor->speed[rad/s]
 * @note 对motor->speed进行滤波效果更好
 */
void Motor_Get_Speed(MOTOR_s *motor)
{
    float t;
    motor->shaft_angle = GetAngle_Limited(motor->num);

    if (motor->as5048_status.init_flag != 1)
    {
        motor->as5048_status.angle_last = motor->shaft_angle;
        motor->as5048_status.s_last = htim6.Instance->CNT;
        motor->as5048_status.init_flag = 1;
        motor->speed = 0;
        return;
    }

    uint16_t s_now = htim6.Instance->CNT;

    if (motor->as5048_status.s_last > s_now)
        t = (htim6.Instance->ARR - motor->as5048_status.s_last + s_now) / 8.0f * 1e-6f;
    else
        t = (s_now - motor->as5048_status.s_last) / 8.0f * 1e-6f;

    if (t < 0.00001f)
        t = 10000;

    float angle_div = motor->shaft_angle - motor->as5048_status.angle_last;
    if (angle_div > 180)
        angle_div -= 360;
    else if (angle_div < -180)
        angle_div += 360;

    motor->speed = angle_div / t * 0.01745329f; // rad/s 0.01745329f=PI/180

    motor->as5048_status.angle_last = motor->shaft_angle;
    motor->as5048_status.s_last = s_now;
}

/**
 *@brief 函数功能：1、机械角度和电角度的零点偏差获取\n
 *       2、电流校正\n
 *@param 无
 *@return 无
*/
void Zero_Find(void)
{
//     uint8_t ud = 5; // Ud，不是Uq

//     float u_alpha = ud;
//     float u_beta = 0;

//     float ua = (u_alpha + DCBUSVALUE * 0.5f) / DCBUSVALUE * PWM_PERIOD;
//     float ub = (-0.5f * u_alpha + SQRT3_2 * u_beta + DCBUSVALUE * 0.5f) / DCBUSVALUE * PWM_PERIOD;
//     float uc = (-0.5f * u_alpha - SQRT3_2 * u_beta + DCBUSVALUE * 0.5f) / DCBUSVALUE * PWM_PERIOD;

//     Set_SVPWM_Compare(M0, ua, ub, uc);
//     Set_SVPWM_Compare(M1, ua, ub, uc);
// //    Set_SVPWM_Compare(M2, ua, ub, uc);
// //    Set_SVPWM_Compare(M3, ua, ub, uc);

//     HAL_Delay(1000);
//     motor[M0].zero_bias_angle = GetAngle_Limited(M0);
//     motor[M1].zero_bias_angle = GetAngle_Limited(M1);
// //    motor[M2].zero_bias_angle = GetAngle_Limited(M2);
// //    motor[M3].zero_bias_angle = GetAngle_Limited(M3);
//     HAL_Delay(100);
//     motor[M0].zero_bias_angle = GetAngle_Limited(M0);
//     motor[M1].zero_bias_angle = GetAngle_Limited(M1);
// //    motor[M2].zero_bias_angle = GetAngle_Limited(M2);
// //    motor[M3].zero_bias_angle = GetAngle_Limited(M3);

//     Set_SVPWM_Compare(M0, 4200, 4200, 4200);
//     Set_SVPWM_Compare(M1, 4200, 4200, 4200);
// //    Set_SVPWM_Compare(M2, 4200, 4200, 4200);
// //    Set_SVPWM_Compare(M3, 4200, 4200, 4200); // 若不置0，则测出的电流幅值中点会有偏移

    Zero_Bias_Detetion();
}

/**
 * @brief 函数功能：SVPWM开环
 * @param motor 电机结构体指针
 * @param uq Q轴分量
 * @param ud D轴分量
 * @param target_w 目标角速度（rad/s）
 */
void SVPWM_Open_Contorl(MOTOR_s *motor, float uq, float ud, float target_w)
{
    double Ts = 0.0;
    static uint16_t now_s1[NUM_MOTORS], last_s1[NUM_MOTORS];

    now_s1[motor->num] = __HAL_TIM_GetCounter(&htim6);

    if (last_s1[motor->num] > now_s1[motor->num])
        Ts = (htim6.Instance->ARR - last_s1[motor->num] + now_s1[motor->num]) / 8.0f * 1e-6f;
    else
        Ts = (now_s1[motor->num] - last_s1[motor->num]) / 8.0f * 1e-6f;

    if (Ts < 0 || Ts >= 0.005f)
        Ts = 0.001f;

    motor->electric_angle = NormalizeAngle((motor->electric_angle + MOTOR_PP * target_w * Ts) / PI * 180);

//    Motor_Get_Electric_Angle(motor);
    ParkInverse(motor, ud, uq);
    SVPWM(motor);
    Set_SVPWM_Compare(motor->num, motor->ccra, motor->ccrb, motor->ccrc);

    last_s1[motor->num] = now_s1[motor->num];
}

/**
 * @brief 函数功能：单电流闭环
 * @param motor [电机结构体指针]
 * @param target_iq [目标Iq]
 * @param target_id [目标Id]
 */
void SVPWM_Current_Loop(MOTOR_s *motor, float target_iq, float target_id)
{
    static LOWPASS_s lowpass_iq[NUM_MOTORS], lowpass_id[NUM_MOTORS];
    //1.获取电角度
    Motor_Get_Electric_Angle(motor);
    //2.获取实际的Iq，Id
    motor->current = ADC_Get_Iq_Id(motor->num, motor->electric_angle);
    //滤波
    motor->current.iq = Lowpassfilter(0.01f, motor->current.iq, &lowpass_iq[motor->num]);
    motor->current.id = Lowpassfilter(0.01f, motor->current.id, &lowpass_id[motor->num]);

    // 3.Iq,Id的PID调节
    PID_Controller(&iq_pid[motor->num], motor->current.iq, target_iq);
    PID_Controller(&id_pid[motor->num], motor->current.id, target_id);

    // //获取电机角速度
    // Motor_Get_Speed(motor);
    // motor->speed = Lowpassfilter(0.01f, motor->speed, &lowpass_speed);

    //电流异常处理
    // if (fabsf(iq_pid.value) >= 2.0f && fabsf(id_pid.value) >= 2.0f && fabsf(motor->speed) < 0.2f)
    // {
    //     id_pid.value = 0.0f;
    //     id_pid.error_I = 0.0f;
    //     iq_pid.value = 0;
    //     iq_pid.error_I = 0;
    // }
    // if(target_iq >= 0.0f)
    // {
    //     if (iq_pid.value < 0.0f)
    //     {
    //         id_pid.value = 0.0f;
    //         id_pid.error_I = 0.0f;
    //         iq_pid.value = 0;
    //         iq_pid.error_I = 0;
    //     }
    // }
    // else if (target_iq < 0.0f)
    // {
    //     if (iq_pid.value > 0.0f)
    //     {
    //         id_pid.value = 0.0f;
    //         id_pid.error_I = 0.0f;
    //         iq_pid.value = 0;
    //         iq_pid.error_I = 0;
    //     }
    // }

    if (fabsf(id_pid[motor->num].value) >= 2.0f)
    {
        id_pid[motor->num].value = 0.0f;
        id_pid[motor->num].error_I = 0.0f;
    }

    float cov = sqrtf(id_pid[motor->num].value * id_pid[motor->num].value + iq_pid[motor->num].value * iq_pid[motor->num].value);
    if (cov > VOLTAGE_LIMITED)
    {
        if(id_pid[motor->num].value >= 0)
            id_pid[motor->num].value = sqrtf(id_pid[motor->num].value) / cov * VOLTAGE_LIMITED;
        else
            id_pid[motor->num].value = -sqrtf(-id_pid[motor->num].value) / cov * VOLTAGE_LIMITED;
        if (iq_pid[motor->num].value >= 0)
            iq_pid[motor->num].value = sqrtf(iq_pid[motor->num].value) / cov * VOLTAGE_LIMITED;
        else
            iq_pid[motor->num].value = -sqrtf(-iq_pid[motor->num].value) / cov * VOLTAGE_LIMITED;
    }
    // PID输出值限幅
    id_pid[motor->num].value = Limit(-VOLTAGE_LIMITED, VOLTAGE_LIMITED, id_pid[motor->num].value);
    iq_pid[motor->num].value = Limit(-VOLTAGE_LIMITED, VOLTAGE_LIMITED, iq_pid[motor->num].value);

    Motor_Get_Electric_Angle(motor);
    ParkInverse(motor, id_pid[motor->num].value, iq_pid[motor->num].value);
    // 死区补偿（可选）
    // Dead_Compensation(motor);
    SVPWM(motor);
    Set_SVPWM_Compare(motor->num, motor->ccra, motor->ccrb, motor->ccrc);
}


/**
 * @brief 函数功能：速度闭环控制
 * @param motor [电机相关结构体]
 * @param target_rad [目标角速度，单位rad/s]
 */
void SVPWM_Speed_Loop(MOTOR_s *motor, float target_rad)
{
    static LOWPASS_s lowapss_speed[NUM_MOTORS];
    // 获取速度并滤波
    Motor_Get_Speed(motor);
    motor->speed = Lowpassfilter(0.01f, motor->speed, &lowapss_speed[motor->num]);

    // PID调制
    PID_Controller(&speed_pid[motor->num], motor->speed, target_rad);
    speed_pid[motor->num].value = Limit(-VOLTAGE_LIMITED, VOLTAGE_LIMITED, speed_pid[motor->num].value);

    // SVPWM调制并输出
    Motor_Get_Electric_Angle(motor);
    ParkInverse(motor, 0.0f, speed_pid[motor->num].value);
    // 死区补偿（可选）
    //  Dead_Compensation(motor);
    SVPWM(motor);
    Set_SVPWM_Compare(motor->num, motor->ccra, motor->ccrb, motor->ccrc);
}

/**
 * @brief 函数功能：位置闭环控制
 * @param motor [电机相关结构体]
 * @param target_position [目标位置，单位：度]
 */
void SVPWM_Position_Loop(MOTOR_s *motor, float target_position)
{
    // static LOWPASS_s lowapss_position;
    // 获取当前位置
    motor->unlimited_shaft_angle = Motor_Get_UnLimted_Angle(motor->num);

    // PID调制
    PID_Controller(&position_pid[motor->num], motor->unlimited_shaft_angle, target_position);
    position_pid[motor->num].value = Limit(-VOLTAGE_LIMITED, VOLTAGE_LIMITED, position_pid[motor->num].value);

    // SVPWM调制并输出
    Motor_Get_Electric_Angle(motor);
    ParkInverse(motor, 0.0f, position_pid[motor->num].value);
    // 死区补偿（可选）
    //  Dead_Compensation(motor);
    SVPWM(motor);
    Set_SVPWM_Compare(motor->num, motor->ccra, motor->ccrb, motor->ccrc);
}

/**
 * @brief 函数功能：位置-速度闭环控制
 * @param motor [电机相关结构体]
 * @param target_rad [目标角速度，单位：rad/s]
 * @param target_position [目标位置，单位：度]
 */
void SVPWM_Position_Speed_Loop(MOTOR_s *motor, float target_rad, float target_position)
{
    static LOWPASS_s lowapss_speed[NUM_MOTORS];
    motor->unlimited_shaft_angle = Motor_Get_UnLimted_Angle(motor->num);

    // PID调制
    PID_Controller(&position_pid[motor->num], motor->unlimited_shaft_angle, target_position);
    position_pid[motor->num].value = Limit(-target_rad, target_rad, position_pid[motor->num].value);

    Motor_Get_Speed(motor);
    motor->speed = Lowpassfilter(0.01f, motor->speed, &lowapss_speed[motor->num]);
    PID_Controller(&speed_pid[motor->num], motor->speed, position_pid[motor->num].value);

    speed_pid[motor->num].value = Limit(-VOLTAGE_LIMITED, VOLTAGE_LIMITED, speed_pid[motor->num].value);

    // SVPWM调制并输出
    Motor_Get_Electric_Angle(motor);
    ParkInverse(motor, 0.0f, speed_pid[motor->num].value);
    // 死区补偿（可选）
    //  Dead_Compensation(motor);
    SVPWM(motor);
    Set_SVPWM_Compare(motor->num, motor->ccra, motor->ccrb, motor->ccrc);
}

/**
 * @brief 函数功能：位置-电流闭环
 * @param motor [电机相关结构体]
 * @param target_position [目标角速度，单位rad/s]
 * @param target_iq [目标电流值]
 */
void SVPWM_Position_Current_Loop(MOTOR_s *motor, float target_position, float target_iq)
{
    static uint8_t div_f = 0;
    motor->unlimited_shaft_angle = Motor_Get_UnLimted_Angle(motor->num);
    if (div_f++ == 4)
    {
        div_f = 0;
        PID_Controller(&position_pid[motor->num], motor->unlimited_shaft_angle, target_position);
    }
    position_pid[motor->num].value = Limit(-target_iq, target_iq, position_pid[motor->num].value);
    SVPWM_Current_Loop(motor, position_pid[motor->num].value, 0.0f);
}

/**
 * @brief 函数功能：速度-电流闭环控制
 * @param motor [电机相关结构体]
 * @param target_rad [目标角速度，单位rad/s]
 * @param target_iq [目标电流值]
 * @note 速度为正时逆时针转，为负时顺时针转，iq要一直为正
 */
void SVPWM_Speed_Current_Loop(MOTOR_s *motor, float target_rad, float target_iq)
{
    static LOWPASS_s lowapss_speed;
    static uint8_t div_f = 0;
    Motor_Get_Speed(motor);
    motor->speed = Lowpassfilter(0.01f, motor->speed, &lowapss_speed);
    if(div_f++ == 4)
    {
        div_f = 0;
        // motor->speed = Lowpassfilter(0.01f, motor->speed, &lowapss_speed);
        PID_Controller(&speed_pid[motor->num], motor->speed, target_rad);
    }
    speed_pid[motor->num].value = Limit(-target_iq, target_iq, speed_pid[motor->num].value);
    SVPWM_Current_Loop(motor, speed_pid[motor->num].value, 0.0f);
}

/**
 * @brief 函数功能：位置-速度-电流闭环控制
 * @param motor [电机相关结构体]
 * @param target_position [目标位置，单位：度]
 * @param target_rad [目标角速度，单位：rad/s]
 * @param target_iq [目标电流值]
 */
void SVPWM_Position_Speed_Current_Loop(MOTOR_s *motor, float target_position, float target_rad, float target_iq)
{
    static LOWPASS_s lowapss_speed[NUM_MOTORS];
    static LOWPASS_s lowapss_pos[NUM_MOTORS];
    static uint8_t div_f[NUM_MOTORS] = {0};

    target_position = Lowpassfilter(0.1f, target_position, &lowapss_pos[motor->num]);

    // 获取当前位置和速度
    motor->unlimited_shaft_angle = Motor_Get_UnLimted_Angle(motor->num);
    Motor_Get_Speed(motor);
    motor->speed = Lowpassfilter(0.01f, motor->speed, &lowapss_speed[motor->num]);
    // PID调制
    if(div_f[motor->num]++ == 4)
    {
        div_f[motor->num] = 0;
        PID_Controller(&position_pid[motor->num], motor->unlimited_shaft_angle, target_position);
        position_pid[motor->num].value = Limit(-target_rad, target_rad, position_pid[motor->num].value);
        PID_Controller(&speed_pid[motor->num], motor->speed, position_pid[motor->num].value);
        speed_pid[motor->num].value = Limit(-target_iq, target_iq, speed_pid[motor->num].value);
    }

    //电流内环
    SVPWM_Current_Loop(motor, speed_pid[motor->num].value, 0.0f);
}

/**
 *@brief 电机控制函数
 *@param mode 模式选择
 *
*/
void Motor_Control(uint8_t mode)
{
    //电机控制模式选择
    switch (mode)
    {
        //开环
        case OPEN:
            break;
        //位置环
        case POS:
            break;
        //速度环
        case VEL:
            break;
        //电流环
        case CUR:
            break;
        //位置速度环
        case POS_VEL:
            break;
        //位置电流环
        case POS_CUR:
            break;
        //速度电流环
        case VEL_CUR:
            break;
        //位置速度电流环
        case POS_VEL_CUR:
            break;
        default:
            break;
    }
}
