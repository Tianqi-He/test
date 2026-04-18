#ifndef __AS5048_H__
#define __AS5048_H__

#include "spi.h"
#include "math.h"
#include "tim.h"

#define Com_Ang     0xFFFF
#define _2PI       6.28318530718f
//#define PI       3.14159265359f

struct AS5048_Sensor{
	int Mot_num;
	float Angle;
	float velocity;
	float full_rotations;
	float Last_Angle;
	float Last_Vel_ts;
	float Vel_Last_Angle;
};

typedef struct
{
    float angle_last;  // ???????
    uint16_t s_last;   // ????????
    uint8_t init_flag; // ??????
} AS5048_STATE_s;

// uint16_t SPI_AS5048A_ReadData(void);
// void Set_Ang_Sensor(int Mot);
// float GetAngle(struct AS5048_Sensor *AS5048);
// float GetAngle_NoTrack(struct AS5048_Sensor *AS5048);
// float GetVelocity(struct AS5048_Sensor *AS5048_Vel);
// float AS5048_GetSpeed_rad(float Real_Angle);

//ÐÂ°æº¯Êý
float GetAngle_Limited(uint8_t num);
float GetAngle_StarZero(uint8_t num);

#endif
