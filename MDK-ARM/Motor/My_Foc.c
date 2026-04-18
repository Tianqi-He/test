#include "My_Foc.h"
#include "AS5048.h"
#include "Motor.h"
#include "pwm.h"

//限幅函数
float Limit(float min, float max, float value)
{
    if (value > max)
        value = max;
    else if (value < min)
        value = min;
	
	return value;
}

/**
 * @brief 执行反克拉克变换（αβ 到 abc 坐标系转换）
 *
 * 将两相静止坐标系(α, β)转换为三相坐标系(a, b, c)，结果直接写入电机结构体
 *
 * 变换公式：
 *   ua = u_alpha
 *   ub = -1/2 * u_alpha + (√3/2) * u_beta
 *   uc = -1/2 * u_alpha - (√3/2) * u_beta
 *
 * @param[in,out] motor 电机控制结构体指针
 *   - 输入：u_alpha, u_beta (αβ坐标系分量)
 *   - 输出：ua, ub, uc (三相坐标系分量)
 *
 * @note 性能优化：
 *   - 直接修改结构体成员，避免数据拷贝
 *   - 使用预定义常量 SQRT3_2 (√3/2 ≈ 0.8660254)
 *   - 无浮点除法等耗时操作
 *
 * @see SQRT3_2 常量定义
 */
void ClarkeInverse(MOTOR_s * motor)
{
    motor->ua = motor->u_alpha + DCBUSVALUE * 0.5f;
    motor->ub = -0.5f * motor->u_alpha + SQRT3_2 * motor->u_beta + DCBUSVALUE * 0.5f;
    motor->uc = -0.5f * motor->u_alpha - SQRT3_2 * motor->u_beta + DCBUSVALUE * 0.5f;
}

/**
 * @brief 执行反帕克变换（dq 到 αβ 坐标系转换）
 * @param motor 电机结构体指针
 * @param ud D轴分量
 * @param uq Q轴分量
 * @note 使用前需要获取电机的电角度motor->electric_angle
 */
void ParkInverse(MOTOR_s * motor, float ud, float uq)
{
    // 获取当前电角度的三角函数值
    float cos_theta = cosf(motor->electric_angle);
    float sin_theta = sinf(motor->electric_angle);

    // 执行反Park变换计算
    motor->u_alpha = ud * cos_theta - uq * sin_theta;
    motor->u_beta  = ud * sin_theta + uq * cos_theta;
}

/**
 * @brief 根据电机序号，ua，ub，uc的大小设置占空比
 * @param mot_num 电机序号
 * @param ua A相电压
 * @param ub B相电压
 * @param uc C相电压
 */
void Set_SPWM_Compare(uint8_t mot_num, float ua, float ub, float uc)
{
    const float scale = 1.0f / DCBUSVALUE;
    ua = Limit(0.0f, DCBUSVALUE, ua) * scale;
    ub = Limit(0.0f, DCBUSVALUE, ub) * scale;
    uc = Limit(0.0f, DCBUSVALUE, uc) * scale;

    switch (mot_num)
    {
        case M0:
            M0_PWM_A(ua * 4800);
            M0_PWM_B(ub * 4800);
            M0_PWM_C(uc * 4800);
            break;
        case M1:
            M1_PWM_A(ua * 4800);
            M1_PWM_B(ub * 4800);
            M1_PWM_C(uc * 4800);
            break;
//        case M2:
//            M2_PWM_A(ua * 4800);
//            M2_PWM_B(ub * 4800);
//            M2_PWM_C(uc * 4800);
//            break;
//        case M3:
//            M3_PWM_A(ua * 4800);
//            M3_PWM_B(ub * 4800);
//            M3_PWM_C(uc * 4800);
//            break;
        default:
            break;
    }
}

/**
 * @brief 函数功能：根据电机序号，直接设置三相占空比
 * @param mot_num 电机序号
 * @param ca A相占空比
 * @param cb B相占空比
 * @param cc C相占空比
 */
void Set_SVPWM_Compare(uint8_t mot_num, uint16_t ca, uint16_t cb, uint16_t cc)
{
    ca = Limit(0, PWM_PERIOD, ca);
    cb = Limit(0, PWM_PERIOD, cb);
    cc = Limit(0, PWM_PERIOD, cc);
    switch (mot_num)
    {
        case M0:
            M0_PWM_A(ca);
            M0_PWM_B(cb);
            M0_PWM_C(cc);
            break;
        case M1:
            M1_PWM_A(ca);
            M1_PWM_B(cb);
            M1_PWM_C(cc);
            break;
//        case M2:
//            M2_PWM_A(ca);
//            M2_PWM_B(cb);
//            M2_PWM_C(cc);
//            break;
//        case M3:
//            M3_PWM_A(ca);
//            M3_PWM_B(cb);
//            M3_PWM_C(cc);
//            break;
        default:
            break;
        }
}

/**
 *@brief SPWM控制\n
 *@param motor \n
 *[输入]motor->electric_angle和Uq，Ud\n
 *[输出]motor->Ua，Ub，Uc
 *@note 使用前要先获取motor->electric_angle
 */
void SPWM_Control(MOTOR_s *motor, float uq, float ud)
{
    ud = 0;

    if(uq > VOLTAGE_LIMITED)
        uq = VOLTAGE_LIMITED;
    else if (uq < -VOLTAGE_LIMITED)
        uq = -VOLTAGE_LIMITED;

    //帕克逆变换
    ParkInverse(motor, ud, uq);

    //克拉克逆变换
    ClarkeInverse(motor);

    Set_SPWM_Compare(motor->num, motor->ua, motor->ub, motor->uc);
}

/**
 * @brief 函数功能：SPMW控制开环
 * @param motor MOTOR_s *
 * @param uq
 * @param ud
 */
void SPWM_Open_Loop(MOTOR_s * motor, float uq, float ud)
{
    Motor_Get_Electric_Angle(motor);

    SPWM_Control(motor, uq, ud);
}

/**
 * @brief 函数功能：SVPWM调制器
 * @param [输出]三相占空比motor->ccra，motor->ccrb，motor->ccrc
 * @note 使用前，先使用帕克逆变换将Uq，Ud转化为motor->u_alpha，motor->u_beta
 */
void SVPWM(MOTOR_s * motor)
{
    // ========= 参数初始化 ==========
    float Ualpha = motor->u_alpha;
    float Ubeta = motor->u_beta;

    // 计算关键常数
    const float HALF = 0.5f;

    // ========= 扇区判断 ==========
    float Vref1 = Ubeta;
    float Vref2 = (SQRT3 * Ualpha - Ubeta) * HALF;
    float Vref3 = (-SQRT3 * Ualpha - Ubeta) * HALF;

    uint8_t A = (Vref1 > 0) ? 1 : 0;
    uint8_t B = (Vref2 > 0) ? 1 : 0;
    uint8_t C = (Vref3 > 0) ? 1 : 0;

    uint8_t N = 4 * C + 2 * B + A;
    uint8_t sector = 0;

    const uint8_t sector_map[7] = {0, 2, 6, 1, 4, 3, 5}; // 优化扇区映射
    if (N >= 1 && N <= 6)
    {
        sector = sector_map[N];
    }

    // ========= 矢量作用时间计算 ==========
    float T1 = 0, T2 = 0; // 两个有效矢量作用时间
    float T0 = 0;         // 零矢量作用时间

    switch (sector)
    {
    case 1:
        T2 = K * Vref1;
        T1 = K * Vref2;
        break;
    case 2:
        T2 = -K * Vref2;
        T1 = -K * Vref3;
        break;
    case 3:
        T1 = K * Vref1;
        T2 = K * Vref3;
        break;
    case 4:
        T2 = -K * Vref1;
        T1 = -K * Vref2;
        break;
    case 5:
        T2 = K * Vref2;
        T1 = K * Vref3;
        break;
    case 6:
        T1 = -K * Vref1;
        T2 = -K * Vref3;
        break;
    default:
        // 处理错误或默认值
        T1 = 0;
        T2 = 0;
        break;
    }

    // 过调制处理
    if (T1 + T2 > TS)
    {
        float scale = TS / (T1 + T2);
        T1 *= scale;
        T2 *= scale;
        T0 = 0;
    }
    else
    {
        T0 = TS - T1 - T2;
    }

    float T0_half = T0 * HALF;

    // ========= 计算各相导通时间 ==========
    float Ta, Tb, Tc;

    switch (sector)
    {
    case 1:
        Ta = T1 + T2 + T0_half;
        Tb = T2 + T0_half;
        Tc = T0_half;
        break;
    case 2:
        Ta = T1 + T0_half;
        Tb = T1 + T2 + T0_half;
        Tc = T0_half;
        break;
    case 3:
        Ta = T0_half;
        Tb = T1 + T2 + T0_half;
        Tc = T2 + T0_half;
        break;
    case 4:
        Ta = T0_half;
        Tb = T1 + T0_half;
        Tc = T1 + T2 + T0_half;
        break;
    case 5:
        Ta = T2 + T0_half;
        Tb = T0_half;
        Tc = T1 + T2 + T0_half;
        break;
    case 6:
        Ta = T1 + T2 + T0_half;
        Tb = T0_half;
        Tc = T1 + T0_half;
        break;
    default:
        // 默认50%占空比（零矢量）
        Ta = Tb = Tc = TS * HALF;
        break;
    }

    // ========= 转换为PWM比较值 ==========
    // 使用乘法代替除法提高性能
    const float inv_TS = 1.0f / TS;
    motor->ccra = (uint16_t)(Ta * inv_TS * PWM_PERIOD);
    motor->ccrb = (uint16_t)(Tb * inv_TS * PWM_PERIOD);
    motor->ccrc = (uint16_t)(Tc * inv_TS * PWM_PERIOD);


    // //=========以下为扇区判断==================
    // float uA = motor->u_beta;
    // float uB = 0.5f * (SQRT3 * motor->u_alpha - motor->u_beta);//多乘0.5是为下面各基本矢量作用时间的计算，不影响扇区判断
    // float uC = -SQRT3 * motor->u_alpha - motor->u_beta;

    // uint8_t A, B, C, N;//扇区判断中间变量
    // uint8_t sector;//扇区

    // if(uA > 0)
    //     A = 1;
    // else
    //     A = 0;
    
    // if (uB > 0)
    //     B = 1;
    // else
    //     B = 0;

    // if(uC > 0)
    //     C = 1;
    // else
    //     C = 0;

    // N = 4 * C + 2 * B + A;

    // switch (N)
    // {
    // case 3:
    //     sector = 1;
    //     break;
    // case 1:
    //     sector = 2;
    //     break;
    // case 5:
    //     sector = 3;
    //     break;
    // case 4:
    //     sector = 4;
    //     break;
    // case 6:
    //     sector = 5;
    //     break;
    // case 2:
    //     sector = 6;
    //     break;
    // default:
    //     break;
    // }
    // //=============以上为扇区判断===============

    // //===============以下为各基本矢量作用时间的计算=============
    // float T0, T1, T2, T3, T4, T5, T6, T7; // 各基本矢量作用时间

    // switch (sector)
    // {
    // case 1:
    //     T4 = K * uB;
    //     T6 = K * uA;
    //     T7 = T0 = (TS - T4 - T6) * 0.5f;
    //     break;
    // case 2:
    //     T6 = -K * uC;
    //     T2 = -K * uB;
    //     T7 = T0 = (TS - T6 - T2) * 0.5f;
    //     break;
    // case 3:
    //     T2 = K * uA;
    //     T3 = K * uC;
    //     T7 = T0 = (TS - T2 - T3) * 0.5f;
    //     break;
    // case 4:
    //     T3 = -K * uC;
    //     T1 = -K * uA;
    //     T7 = T0 = (TS - T3 - T1) * 0.5f;
    //     break;
    // case 5:
    //     T1 = K * uC;
    //     T5 = K * uB;
    //     T7 = T6 = (TS - T1 - T5) * 0.5f;
    //     break;
    // case 6:
    //     T5 = -K * uA;
    //     T4 = -K * uC;
    //     T7 = T0 = (TS - T5 - T4) * 0.5f;
    //     break;
    // default:
    //     break;
    // }
    // //===============以上为各基本矢量作用时间的计算=============

    // //===============以下为处理过调制及计算各相占空比==================
    // float T0_t, T1_t, T2_t, T3_t, T4_t, T5_t, T6_t, T7_t;//调制后的作用时间
    // switch (sector)
    // {
    // case 1:
    //     if((T4 + T6) > TS)
    //     {
    //         T4_t = T4 / (T4 + T6) * TS;
    //         T6_t = T6 / (T4 + T6) * TS;
    //         T7_t = T0_t = (TS - T4_t - T6_t) * 0.5f;
    //         T4 = T4_t;
    //         T6 = T6_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T4 + T6 + T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T6 + T0) / TS * PWM_PERIOD;
    //     motor->ccrc = T0 / TS * PWM_PERIOD;
    //     break;
    // case 2:
    //     if((T2 + T6) > TS)
    //     {
    //         T2_t = T2 / (T2 + T6) * TS;
    //         T6_t = T6 / (T2 + T6) * TS;
    //         T7_t = T0_t = (TS - T2_t - T6_t) * 0.5f;
    //         T2 = T2_t;
    //         T6 = T6_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T2 + T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T2 + T6 + T0) / TS * PWM_PERIOD;
    //     motor->ccrc = T0 / TS * PWM_PERIOD;
    //     break;
    // case 3:
    //     if((T2 + T3) > TS)
    //     {
    //         T2_t = T2 / (T2 + T3) * TS;
    //         T3_t = T3 / (T2 + T3) * TS;
    //         T7_t = T0_t = (TS - T2_t - T3_t) * 0.5f;
    //         T2 = T2_t;
    //         T3 = T3_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T2 + T3 + T0) / TS * PWM_PERIOD;
    //     motor->ccrc = (T3 + T0) / TS * PWM_PERIOD;
    //     break;
    // case 4:
    //     if ((T1 + T3) > TS)
    //     {
    //         T1_t = T1 / (T1 + T3) * TS;
    //         T3_t = T3 / (T1 + T3) * TS;
    //         T7_t = T0_t = (TS - T1_t - T3_t) * 0.5f;
    //         T1 = T1_t;
    //         T3 = T3_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T1 + T0) / TS * PWM_PERIOD;
    //     motor->ccrc = (T1 + T3 + T0) / TS * PWM_PERIOD;
    //     break;
    // case 5:
    //     if ((T1 + T5) > TS)
    //     {
    //         T1_t = T1 / (T1 + T5) * TS;
    //         T5_t = T5 / (T1 + T5) * TS;
    //         T7_t = T0_t = (TS - T1_t - T5_t) * 0.5f;
    //         T1 = T1_t;
    //         T5 = T5_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T5 + T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T0) / TS * PWM_PERIOD;
    //     motor->ccrc = (T1 + T5 + T0) / TS * PWM_PERIOD;
    //     break;
    // case 6:
    //     if ((T4 + T5) > TS)
    //     {
    //         T4_t = T4 / (T4 + T5) * TS;
    //         T5_t = T5 / (T4 + T5) * TS;
    //         T7_t = T0_t = (TS - T4_t - T5_t) * 0.5f;
    //         T4 = T4_t;
    //         T5 = T5_t;
    //         T7 = T0 = T7_t;
    //     }
    //     motor->ccra = (T4 + T5 + T0) / TS * PWM_PERIOD;
    //     motor->ccrb = (T0) / TS * PWM_PERIOD;
    //     motor->ccrc = (T4 + T0) / TS * PWM_PERIOD;
    //     break;
    // default:
    //     break;
    // }
    // //===============以下为处理过调制及计算各相占空比==================
}

/**
 * @brief 函数功能：死区补偿，对α和β进行补偿
 * @param motor [电机相关结构体指针]
 * @note 必须配合ADC_Get_Iq_Id获取电流方向后，在反帕克变换后使用
 */
void Dead_Compensation(MOTOR_s *motor)
{
    // 计算三相补偿电压（需电流方向）
    float v_comp_a = motor->sign_ia * V_COMP_MAG; // V_comp_mag = (T_dead/T_pwm)*V_dc
    float v_comp_b = motor->sign_ib * V_COMP_MAG;

    //Clark变换补偿量 → αβ坐标系
    float v_comp_alpha = v_comp_a;                            // α分量 = V_comp_a
    float v_comp_beta = (v_comp_a + 2 * v_comp_b) * INV_SQRT3; // β分量公式

    //叠加补偿
    motor->u_alpha += v_comp_alpha;
    motor->u_beta += v_comp_beta;
}
