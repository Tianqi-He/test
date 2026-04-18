// #include "DFOC.h"
// #include <math.h>
// #include "Lowpass_Filter.h"
// #include "PID_Control.h"
// #include "My_ADC.h"


// #define PI         3.14159265359f
// #define _3PI_2     4.71238898f
// #define _1_SQRT3 	 0.57735026919f
// #define _2_SQRT3   1.15470053838f

// struct Motor_ M0 = {0};  
// struct Motor_ M1 = {1}; 
// struct Motor_ M2 = {2};  
// struct Motor_ M3 = {3}; 

// struct AS5048_Sensor Angle_Sensor0 = {0};
// struct AS5048_Sensor Angle_Sensor1 = {1};
// struct AS5048_Sensor Angle_Sensor2 = {2};
// struct AS5048_Sensor Angle_Sensor3 = {3};

// struct Current_Sensor Current_Sensor0 = {0};
// struct Current_Sensor Current_Sensor1 = {1};
// struct Current_Sensor Current_Sensor2 = {2};
// struct Current_Sensor Current_Sensor3 = {3};
 
// float voltage_limit = 12.6;
// float voltage_power_supply = 0.0;
// float M0_zero_elc_Angle = 0.0, M1_zero_elc_Angle = 0.0,M2_zero_elc_Angle = 0.0, M3_zero_elc_Angle = 0.0;

// extern int M0_PP , M0_DIR ;
// extern int M1_PP , M1_DIR ;
// extern int M2_PP , M2_DIR ;
// extern int M3_PP , M3_DIR ;

// //限制幅值
// float constrain(float amt, float low, float high)
// {
// 	 return ((amt<low)?(low):((amt)>(high)?(high):(amt)));
// }

// //将角度归化到0-2PI
// float normalizeAngle(float angle)
// {
// 	float a = fmod(angle, 2*PI);
// 	return ((a>=0) ? a : (a + 2*PI));
// }

// //将角度归化到0-2PI
// float NormalizeAngle(float angle)//输入为角度值，非弧度制
// {
//    float a = fmod(angle, 360.0f);
//    float b = ((a >= 0) ? a : (a + 360));
//    return b / 180 * PI;
// }

// float M0_electricAngle(void)
// {
// 	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor0) * M0_PP * M0_DIR) - M0_zero_elc_Angle);
// }

// float M1_electricAngle(void)
// {
// 	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor1) * M1_PP * M1_DIR) - M1_zero_elc_Angle);
// }

// float M2_electricAngle(void)
// {
// 	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor2) * M2_PP * M2_DIR) - M2_zero_elc_Angle);
// }

// float M3_electricAngle(void)
// {
// 	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor3) * M3_PP * M3_DIR) - M3_zero_elc_Angle);
// }

// void SetPwm(int Mot_num, float Ua, float Ub, float Uc)
// {
// 	float U_a=0.0;
// 	float U_b=0.0;
// 	float U_c=0.0;
	
// 	U_a = constrain(Ua, 0.0f, voltage_limit);
// 	U_b = constrain(Ub, 0.0f, voltage_limit);
// 	U_c = constrain(Uc, 0.0f, voltage_limit); 
	
// 	if(Mot_num == 0)
// 	{
// 		M0.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
// 		M0.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
// 		M0.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);
		
// 		M0_PWM_A(M0.dc_a * 4800.0f);  // 频率15k
// 		M0_PWM_B(M0.dc_b * 4800.0f);
// 		M0_PWM_C(M0.dc_c * 4800.0f);
// 	}
// 	else if(Mot_num == 1)
// 	{
// 		M1.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
// 		M1.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
// 		M1.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);
		
// 		M1_PWM_A(M1.dc_a * 4800.0f);  // 频率15k
// 		M1_PWM_B(M1.dc_b * 4800.0f);
// 		M1_PWM_C(M1.dc_c * 4800.0f);
// 	}
// 	else if(Mot_num == 2)
// 	{
// 		M2.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
// 		M2.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
// 		M2.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);
		
// 		M2_PWM_A(M2.dc_a * 4800.0f);  // 频率15k
// 		M2_PWM_B(M2.dc_b * 4800.0f);
// 		M2_PWM_C(M2.dc_c * 4800.0f);
// 	}
// 	else if(Mot_num == 3)
// 	{
// 		M3.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
// 		M3.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
// 		M3.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);
		
// 		M3_PWM_A(M3.dc_a * 4800.0f);  // 频率15k
// 		M3_PWM_B(M3.dc_b * 4800.0f);
// 		M3_PWM_C(M3.dc_c * 4800.0f);
// 	}
// }


// void My_FOC_GetZeroAngle(void) // 获取电角度和机械角度偏差
// {
//    uint8_t Ud = 2;//Ud，不是Uq

//    float Ualpha = Ud * cos(0);
//    float Ubeta = Ud * sin(0);
	
//    float Ua = Ualpha + voltage_power_supply / 2;
// 	float Ub = (sqrt(3) * Ubeta - Ualpha) / 2.0 + voltage_power_supply / 2;
// 	float Uc = -(sqrt(3) * Ubeta + Ualpha) / 2.0 + voltage_power_supply / 2;

//    SetPwm(0, Ua, Ub, Uc);
   
//    HAL_Delay(2000);
// 	M0_zero_elc_Angle = GetAngle_NoTrack(&Angle_Sensor0);
// 	SetPwm(0, 0, 0, 0);//若不置0，则测出的电流幅值中点会有偏移
// //	HAL_Delay(3000);
// }


// //FOC核心算法，克拉克逆变换/帕克逆变换
// void SetPhaseVoltage(struct Motor_ *Motor, float Uq, float angle_el)
// {
// //	angle_el = normalizeAngle(angle_el);
	
// 	Motor->Ualpha = -Uq*sin(angle_el);
// 	Motor->Ubeta = Uq*cos(angle_el);
	
// 	Motor->Ua = Motor->Ualpha + voltage_power_supply / 2;
// 	Motor->Ub = (sqrt(3)*Motor->Ubeta - Motor->Ualpha) / 2 + voltage_power_supply / 2;
// 	Motor->Uc = -(Motor->Ualpha + sqrt(3)*Motor->Ubeta) / 2 + voltage_power_supply / 2;
	
// 	SetPwm(Motor->Mot_num, Motor->Ua,Motor->Ub,Motor->Uc);
// }

// float cal_Iq_Id(float current_a,float current_b,float angle_el)
// {
	
//  float I_alpha=current_a;
//  float I_beta = _1_SQRT3 * current_a + _2_SQRT3 * current_b;

//  float ct = cos(angle_el);
//  float st = sin(angle_el);
//  float I_q = I_beta * ct - I_alpha * st;
	
//  return I_q;
// }

// void Check_Sensor(void)
// {
// //	My_FOC_GetZeroAngle();
	
// 	SetPhaseVoltage(&M0, 3, _3PI_2);
// 	HAL_Delay(500);
// 	M0_zero_elc_Angle = M0_electricAngle();
// 	SetPhaseVoltage(&M0, 0, _3PI_2);
// //	SetPwm(0,0,0,0);
	
// 	SetPhaseVoltage(&M1, 3, _3PI_2);
// 	HAL_Delay(500);
// 	M1_zero_elc_Angle = M1_electricAngle();
// 	SetPhaseVoltage(&M1, 0, _3PI_2);
	
// 	SetPhaseVoltage(&M2, 3, _3PI_2);
// 	HAL_Delay(500);
// 	M2_zero_elc_Angle = M2_electricAngle();
// 	SetPhaseVoltage(&M2, 0, _3PI_2);
// //	SetPwm(2,0,0,0);
	
// 	SetPhaseVoltage(&M3, 3, _3PI_2);
// 	HAL_Delay(500);
// 	M3_zero_elc_Angle = M3_electricAngle();
// 	SetPhaseVoltage(&M3, 0, _3PI_2);
// }

// void FOC_Init(float power)
// {
// 	voltage_power_supply = power;
// 	Motor_Init();
	
// 	CurrSense_Init(&Current_Sensor0);
// 	CurrSense_Init(&Current_Sensor1);
// 	CurrSense_Init(&Current_Sensor2);
// 	CurrSense_Init(&Current_Sensor3);
	
// 	Check_Sensor();
// }

// uint16_t T_Last;
// float Eleacteic_Angle;
// void Open_Speed(float Traget_V, float Uq)
// {
// 	double Ts = 0.0;
//    static uint16_t now_s1, last_s1;
	
//    now_s1 = __HAL_TIM_GetCounter(&htim6);

//    if (last_s1 > now_s1)
//        Ts = (htim6.Instance->ARR - last_s1 + now_s1) / 8.0f * 1e-6f;
//    else
//        Ts = (now_s1 - last_s1) / 8.0f * 1e-6f;

//    if (Ts < 0 || Ts >= 0.005f)
//        Ts = 0.001f;

//    Eleacteic_Angle = NormalizeAngle((Eleacteic_Angle + 11 * Traget_V * Ts) / PI * 180);

// 	SetPhaseVoltage(&M0, Uq, -Eleacteic_Angle);
// 	SetPhaseVoltage(&M1, Uq, Eleacteic_Angle);
// 	SetPhaseVoltage(&M2, Uq, Eleacteic_Angle);
// 	SetPhaseVoltage(&M3, Uq, -Eleacteic_Angle);
	
// //	SetPwm(2, M0.Ua, M0.Ub, M0.Uc);
	 
//    last_s1 = now_s1;
// }

// //double shaft_angle;
// ////double openloop_timestamp;
// //uint16_t openloop_timestamp;

// //float velocityopenloop(float target)
// //{
// //	float Uq = 0.0;
// //	double Ts = 0.0;

// //	uint16_t now_ts  = __HAL_TIM_GetCounter(&htim6);
// //	
// //	if(now_ts > openloop_timestamp)
// //	  Ts = (now_ts - openloop_timestamp)/8.0f*1e-6f;
// //	else 
// //		Ts = (htim6.Instance ->ARR - openloop_timestamp + now_ts)/8.0f*1e-6f;
// //	
// ////	uint32_t now_ts  = SysTick->VAL;
// ////	
// ////	if(now_ts < openloop_timestamp)
// ////	  Ts = (openloop_timestamp - now_ts)/9.0f*1e-6f;
// ////	else 
// ////		Ts = (0xFFFFFF - now_ts + openloop_timestamp)/9.0f*1e-6f;
// //	
// //	if(Ts < 0||Ts >= 0.005)  Ts = 0.001f;
// //		
// //	shaft_angle = normalizeAngle(shaft_angle + (M0_PP*target*Ts)/PI*180);
// //	
// //	Uq = voltage_limit;
// //	
// //	SetPhaseVoltage(&M0,Uq, shaft_angle);
// //	
// //	openloop_timestamp = now_ts;
// //	
// //	return Uq;
// //}

// void M0_Set_Velocity(float Target_rad)
// {	
// 	K_spe[I] = 0.00005;
//    K_spe[P] = 0;
//    K_spe[D] = 0;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor0);
//    float Real_rad = AS5048_GetSpeed_rad(shaft_angle);
// 	Real_rad = Lowpassfilter(0.0f, Real_rad);
//    float Uq = PID_Speed(Target_rad, Real_rad);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M0_zero_elc_Angle) * 11 * M0_DIR);
	
// 	SetPhaseVoltage(&M0, Uq, Electric_Angle);
	
// }

// void M0_Set_Angle(float Target_Position)
// {
// 	K_pos[P] = 0.1;
//    K_pos[D] = 0.0001;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor0);
//    float Uq = PID_Position(Target_Position, GetAngle(&Angle_Sensor0) * M0_DIR);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M0_zero_elc_Angle) * 11 * M0_DIR);
	
// 	SetPhaseVoltage(&M0, Uq, Electric_Angle);
// }

// float Real_Iq_0=0.0;
// float Iq_0=0.0;

// void M0_Set_Current(float Target_Current)
// {
// 	K_cur[P] = 1;
// 	K_cur[I] = 0;
// 	K_cur[D] = 0;
	
// 	float shaft_angle = GetAngle_NoTrack(&Angle_Sensor0);
// 	float Electric_Angle = NormalizeAngle((shaft_angle - M0_zero_elc_Angle) * 11* M0_DIR);
	
//    Real_Iq_0 = cal_Iq_Id(Current_Sensor0.I_a, Current_Sensor0.I_b, Electric_Angle);
// 	Real_Iq_0 = Lowpassfilter(0.01f, Real_Iq_0);
	
//    Iq_0 = PID_Current(Target_Current, Real_Iq_0);
	
// //	if(Iq > 5)
// //	{
// //		Iq = 5;
// //	}

//    SetPhaseVoltage(&M0, 5, Electric_Angle);
// }

// void M1_Set_Velocity(float Target_rad)
// {	
// 	K_spe[I] = 0.00005;
//    K_spe[P] = 0;
//    K_spe[D] = 0;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor1);
//    float Real_rad = AS5048_GetSpeed_rad(shaft_angle);
// 	Real_rad = Lowpassfilter(0.0f, Real_rad);
//    float Uq = PID_Speed(Target_rad, Real_rad);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M1_zero_elc_Angle) * 11 * M1_DIR);
	
// 	SetPhaseVoltage(&M1, Uq, Electric_Angle);
	
// }

// void M1_Set_Angle(float Target_Position)
// {
// 	K_pos[P] = 0.1;
//    K_pos[D] = 0.0001;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor1);
//    float Uq = PID_Position(Target_Position, GetAngle(&Angle_Sensor1) );

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M1_zero_elc_Angle) * 11 * M1_DIR);
	
// 	SetPhaseVoltage(&M1, Uq, Electric_Angle);
// }

// float Real_Iq_1=0.0;
// float Iq_1=0.0;

// void M1_Set_Current(float Target_Current)
// {
// 	K_cur[P] = 1;
// 	K_cur[I] = 0;
// 	K_cur[D] = 0;
	
// 	float shaft_angle = GetAngle_NoTrack(&Angle_Sensor1);
// 	float Electric_Angle = NormalizeAngle((shaft_angle - M1_zero_elc_Angle) * 11* M1_DIR);
	
//    Real_Iq_1 = cal_Iq_Id(Current_Sensor1.I_a, Current_Sensor1.I_b, Electric_Angle);
// 	Real_Iq_1 = Lowpassfilter(0.01f, Real_Iq_1);
	
//    Iq_1 = PID_Current(Target_Current, Real_Iq_1);
	
// //	if(Iq > 5)
// //	{
// //		Iq = 5;
// //	}

//    SetPhaseVoltage(&M1, 5, Electric_Angle);
// }

// void M2_Set_Velocity(float Target_rad)
// {	
// 	K_spe[I] = 0.00005;
//    K_spe[P] = 0;
//    K_spe[D] = 0;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor2);
//    float Real_rad = AS5048_GetSpeed_rad(shaft_angle);
// 	Real_rad = Lowpassfilter(0.0f, Real_rad);
//    float Uq = PID_Speed(Target_rad, Real_rad);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M2_zero_elc_Angle) * 11 * M2_DIR);
	
// 	SetPhaseVoltage(&M2, Uq, Electric_Angle);
	
// }

// void M2_Set_Angle(float Target_Position)
// {
// 	K_pos[P] = 0.1;
//    K_pos[D] = 0.0001;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor2);
//    float Uq = PID_Position(Target_Position, GetAngle(&Angle_Sensor2) * M2_DIR);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M2_zero_elc_Angle) * 11  * M2_DIR);
	
// 	SetPhaseVoltage(&M2, Uq, Electric_Angle);
// }

// float Real_Iq_2=0.0;
// float Iq_2=0.0;

// void M2_Set_Current(float Target_Current)
// {
// 	K_cur[P] = 1;
// 	K_cur[I] = 0;
// 	K_cur[D] = 0;
	
// 	float shaft_angle = GetAngle_NoTrack(&Angle_Sensor2);
// 	float Electric_Angle = NormalizeAngle((shaft_angle - M2_zero_elc_Angle) * 11 * M2_DIR);
	
//    Real_Iq_2 = cal_Iq_Id(Current_Sensor2.I_a, Current_Sensor2.I_b, Electric_Angle);
// 	Real_Iq_2 = Lowpassfilter(0.01f, Real_Iq_2);
	
//    Iq_2 = PID_Current(Target_Current, Real_Iq_2);
	
// //	if(Iq > 5)
// //	{
// //		Iq = 5;
// //	}

//    SetPhaseVoltage(&M2, 5, Electric_Angle);
// }

// void M3_Set_Velocity(float Target_rad)
// {	
// 	K_spe[I] = 0.00005;
//    K_spe[P] = 0;
//    K_spe[D] = 0;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor3);
//    float Real_rad = AS5048_GetSpeed_rad(shaft_angle);
// 	Real_rad = Lowpassfilter(0.0f, Real_rad);
//    float Uq = PID_Speed(Target_rad, Real_rad);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M3_zero_elc_Angle) * 11 * M3_DIR);
	
// 	SetPhaseVoltage(&M3, Uq, Electric_Angle);
	
// }

// void M3_Set_Angle(float Target_Position)
// {
// 	K_pos[P] = 0.1;
//    K_pos[D] = 0.00001;

//    float shaft_angle = GetAngle_NoTrack(&Angle_Sensor3);
//    float Uq = PID_Position(Target_Position, GetAngle(&Angle_Sensor3) * M3_DIR);

//    if (Uq > voltage_limit)
//        Uq = voltage_limit;
//    else if (Uq < -voltage_limit)
//        Uq = -voltage_limit;

//    float Electric_Angle = NormalizeAngle((shaft_angle - M3_zero_elc_Angle) * 11 * M3_DIR);
	
// 	SetPhaseVoltage(&M3, Uq, Electric_Angle);
// }

// float Real_Iq_3=0.0;
// float Iq_3=0.0;

// void M3_Set_Current(float Target_Current)
// {
// 	K_cur[P] = 1;
// 	K_cur[I] = 0;
// 	K_cur[D] = 0;
	
// 	float shaft_angle = GetAngle_NoTrack(&Angle_Sensor3);
// 	float Electric_Angle = NormalizeAngle((shaft_angle - M3_zero_elc_Angle) * 11* M3_DIR);
	
//    Real_Iq_3 = cal_Iq_Id(Current_Sensor3.I_a, Current_Sensor3.I_b, Electric_Angle);
// 	Real_Iq_3 = Lowpassfilter(0.01f, Real_Iq_3);
	
//    Iq_3 = PID_Current(Target_Current, Real_Iq_3);
	
// //	if(Iq > 5)
// //	{
// //		Iq = 5;
// //	}

//    SetPhaseVoltage(&M3, 5, Electric_Angle);
// }
