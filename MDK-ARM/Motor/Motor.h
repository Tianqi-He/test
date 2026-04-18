#ifndef MOTOR_H
#define MOTOR_H
#include "My_ADC.h"
#include "AS5048.h"
#include "PID_Control.h"
#include "Lowpass_Filter.h"
#include <stdint.h>

#define NUM_MOTORS 4 // 电机个数
#define MOTOR_PP 7//电机的极对数

//电机相关选择
typedef struct
{
    uint8_t num;//电机序号
    uint8_t mode;//电机控制模式
    int8_t dir;//电机编码器的方向
    int8_t sign_ia, sign_ib;//电流方向
    float ua, ub, uc;//电机的三相电压
    float u_alpha, u_beta;
    float shaft_angle;//电机机械角度
    float unlimited_shaft_angle;//不限范围的机械角度
    float electric_angle;//电机电角度
    float speed;//电机旋转速度(度/s)
    float zero_bias_angle;//机械角度和电角度的零点偏差
    uint32_t zero_bias_ia, zero_bias_ib;//零漂的A，B相ADC采样值
    uint16_t ccra, ccrb, ccrc;//ABC三相的占空比
    CURRENT_s current;
    AS5048_STATE_s as5048_status;
}MOTOR_s;

//mode模式选择
#define OPEN 7//开环
#define POS 0//位置
#define VEL 1//速度
#define CUR 2//电流
#define POS_VEL 3//位置外环，速度内环
#define POS_CUR 4//位置外环，电流内环
#define VEL_CUR 5//速度外环，电流内环
#define POS_VEL_CUR 6//位置外环，速度中间环，电流内环

//num电机序号选择
#define M0 0
#define M1 1
#define M2 2
#define M3 3

extern MOTOR_s motor[4];
extern PID_s iq_pid[NUM_MOTORS], id_pid[NUM_MOTORS]; // 电流环的PID结构体
extern PID_s speed_pid[NUM_MOTORS];                  // 速度环的PID结构体
extern PID_s position_pid[NUM_MOTORS];
extern CURRENT_s test_current;

void Motor_Init(void);
void Motor_PID_Init(void);
void Motor_Get_Electric_Angle(MOTOR_s *motor);
void Motor_Get_Speed(MOTOR_s *motor);
float Motor_Get_UnLimted_Angle(uint8_t num);
float Motor_Get_S_angle(uint8_t num);
float NormalizeAngle(float angle);
void Zero_Find(void);

void SVPWM_Open_Contorl(MOTOR_s *motor, float uq, float ud, float target_w);
void SVPWM_Current_Loop(MOTOR_s *motor, float target_iq, float target_id);
void SVPWM_Speed_Loop(MOTOR_s *motor, float target_rad);
void SVPWM_Position_Loop(MOTOR_s *motor, float target_position);
void SVPWM_Position_Speed_Loop(MOTOR_s *motor, float target_rad, float target_position);
void SVPWM_Speed_Current_Loop(MOTOR_s *motor, float target_rad, float target_iq);
void SVPWM_Position_Current_Loop(MOTOR_s *motor, float target_position, float target_iq);
void SVPWM_Position_Speed_Current_Loop(MOTOR_s *motor, float target_position, float target_rad, float target_iq);

#endif //MOTOR_H
