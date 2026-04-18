#ifndef __TRACKING_H
#define __TARCKING_H

//X轴云台初始角度（位置）
#define INIT_ANGLE_X 200
//Y轴云台初始角度（位置）
#define INIT_ANGLE_Y 210

// 画面·的中心x坐标
#define X_CENTER 640
// 画面的中心y坐标
#define Y_CENTER 360

//函数运行频率(10kHz)
#define FUN_PERIOD 0.0001f

#define GET 1
#define X 1
#define Y 0

#include "PID_Control.h"

extern float K_VFF_X;
extern float K_VFF_Y;
extern PID_s speed_x_pid, speed_y_pid;
extern PID_s position_x_pid, position_y_pid;

void PID_Tracking_Init(void);
uint8_t Gimbal_Position_Init(float pos_x, float pos_y);
int8_t Tracking_X(uint8_t *init_flag, float target_x, float max_speed, float max_iq);
float Tracking_Y(uint8_t *init_flag, float target_y, float max_speed, float max_iq);
void Look_For_Target(int8_t dir_x, float pos_y, uint8_t *init_dir, float max_left_angle, float max_right_angle, float taeget_speed, float target_iq);

#endif
