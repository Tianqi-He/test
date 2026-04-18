#include "AS5048.h"

uint16_t command;

uint16_t SPI_AS5048A_ReadData(void)
{
  uint16_t angle_value;
  command = Com_Ang;
  __AS5048A2_CS_ENABLE();
  HAL_SPI_Transmit(&hspi1 ,(unsigned char *)&command ,1,100);
  __AS5048A2_CS_DISABLE();
  __AS5048A2_CS_ENABLE();
  HAL_SPI_TransmitReceive(&hspi1 ,(unsigned char *)&command ,(unsigned char *)&angle_value ,1 ,100 );
  __AS5048A2_CS_DISABLE();
  angle_value = angle_value & 0x3FFF;
  return angle_value;
}

float GetAngle_NoTrack(void) 
{
    uint16_t angle_value = SPI_AS5048A_ReadData(); // 读取原始值（0~0x3FFF)
    return (float)(angle_value) * (_2PI / 16383.0f); // 转换为弧度
}

float full_rotations = 0.0;
float Last_Angle = 0.0;
float GetAngle(void)
{
	float D_Angle = 0.0;
	float Angle = GetAngle_NoTrack();
	D_Angle = Angle - Last_Angle;
	
	if( fabs(D_Angle) > (0.8f*_2PI) )
	{
		full_rotations = full_rotations + ((D_Angle > 0) ? -1 :1);
	}
	
	Last_Angle = Angle;
	
	return (full_rotations * _2PI + Last_Angle);
}


