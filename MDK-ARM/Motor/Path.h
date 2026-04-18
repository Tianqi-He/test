#ifndef __PATH_H
#define __PATH_H

//运行函数的频率，在5khz中断中进行
#define PERIOD 0.0002f
//限制的最大速度（rad/s）
#define MAX_SPEED 150
// PI/180，度转化为弧度的系数
#define INV_PI 0.0174532925f

//X轴上一个轮子中心到整车中心的距离
#define R_X 0.09
//Y轴上一个轮子中心到整车中心的距离
#define R_Y 0.125

#define OK 1
#define NO 0

//梯形加减速相关结构体
typedef struct
{
    //初速度
    float v0;
    //当前的目标值
    float target_value_now;
    // 可达到的速度
    float v_available;
    //复位标志位
    uint8_t reset_flag;
} TRAPEZOIDAL_s;

extern PID_s straight_pid;
extern float test_data;

//void Trapezoidal_Acc_Dec(float delateT, float a, float current_v, float max_v, float current_s, float target_s, TRAPEZOIDAL_s *trapezoidal);
//void Path_PID_Init(void);
//void Car_Set_MotLeft1(float target_rad, float target_position);
//void Car_Set_MotLeft2(float target_rad, float target_position);
//void Car_Set_MotRight1(float target_rad, float target_position);
//void Car_Set_MotRight2(float target_rad, float target_position);
//uint8_t Car_Go_Straight(float speed, float a, float distance, float target_yaw);
//void Trapezoidal_Acc_Dec(float a, float v0, float max_v, float current_s, float target_s, TRAPEZOIDAL_s *trapezoidal);

#endif
