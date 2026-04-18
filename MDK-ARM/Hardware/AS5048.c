#include "AS5048.h"
#include "Motor.h"
#include "stm32f407xx.h"
#include "stm32f4xx_hal_gpio.h"

uint16_t command,CS_PIN;
GPIO_TypeDef * CS_GPIO;

uint16_t raw_angle[NUM_MOTORS];

void AS5048_Init(void)
{
}

void Set_Ang_Sensor(int Mot)
{
	if(Mot == 0)
	{
		CS_GPIO = GPIOD;
		CS_PIN = GPIO_PIN_6;
	}
	else if(Mot == 1)
	{
		CS_GPIO = GPIOD;
		CS_PIN = GPIO_PIN_7;
	}
	else if(Mot == 2)
	{
		CS_GPIO = GPIOC;
		CS_PIN = GPIO_PIN_5;
	}
	else if(Mot == 3)
	{
		CS_GPIO = GPIOC;
		CS_PIN = GPIO_PIN_4;
	}
}

uint16_t SPI_AS5048A_ReadData(void)
{
    uint16_t angle_value;
    command = Com_Ang;
    HAL_GPIO_WritePin(CS_GPIO, CS_PIN, GPIO_PIN_RESET);//ENABLE
    HAL_SPI_Transmit(&hspi1 ,(unsigned char *)&command ,1,100);
    // HAL_SPI_Transmit_DMA(&hspi1, (unsigned char *)&command, 1);
    HAL_GPIO_WritePin(CS_GPIO, CS_PIN, GPIO_PIN_SET);  // DISABLE
    HAL_GPIO_WritePin(CS_GPIO, CS_PIN, GPIO_PIN_RESET);//ENABLE
    HAL_SPI_TransmitReceive(&hspi1 ,(unsigned char *)&command ,(unsigned char *)&angle_value ,1 ,100 );
    // HAL_SPI_TransmitReceive_DMA(&hspi1, (unsigned char *)&command, (unsigned char *)&angle_value, 1);
    HAL_GPIO_WritePin(CS_GPIO, CS_PIN, GPIO_PIN_SET);//DISABLE
    angle_value = angle_value & 0x3FFF;
    return angle_value;
}

// float GetAngle_NoTrack(struct AS5048_Sensor *AS5048)
// {
// 	Set_Ang_Sensor(AS5048->Mot_num);
//     uint16_t angle_value = SPI_AS5048A_ReadData(); // ????????0~0x3FFF)
//     return (float)(angle_value) * (360 / 16383.0f); // ????????
// }

/**
 *@brief 获取0~360范围编码器的绝对角度
 *@param num 传感器编号
 *@return float 转换后的角度值（单位：度），范围[0.0, 360.0)
*/
float GetAngle_Limited(uint8_t num)
{
	Set_Ang_Sensor(num);
	uint16_t angle_value = SPI_AS5048A_ReadData();
	return (float)(angle_value) * (360 / 16383.0f); // 限制范围为0~360°
}

/**
 * @brief 函数功能：获取从0开始的编码器的相对角度，范围[0,360)
 * @param num [编码器序号]
 * @return angle 返回[180,180)的角度
 */
float GetAngle_StarZero(uint8_t num)
{
    float angle = GetAngle_Limited(num);
    angle -= motor[num].zero_bias_angle;
    // if(angle < 0)
    //     angle += 360;
    if(angle > 180)
        angle -= 360;
    else if(angle < -180)
        angle += 360;
    return angle;
}

// float GetAngle(struct AS5048_Sensor *AS5048)
// {
// //	float D_Angle = 0.0;
// 	AS5048->Angle = GetAngle_NoTrack(AS5048);
// 	float D_Angle = AS5048->Angle - AS5048->Last_Angle;

// 	if( fabs(D_Angle) > (0.8f*2*180) )
// 	{
// 		AS5048->full_rotations = AS5048->full_rotations + ((D_Angle > 0) ? -1 :1);
// 	}
	
// 	AS5048->Last_Angle = AS5048->Angle;
	
// 	AS5048->Angle = (AS5048->full_rotations * 360 + AS5048->Last_Angle);
	
// 	return AS5048->Angle;
// }
// float GetVelocity(struct AS5048_Sensor *AS5048_Vel)
// {
// 	float dt = 0.0;
// 	float Vel_ts = __HAL_TIM_GetCounter(&htim6);
// 	float Vel_Angle = GetAngle(AS5048_Vel);
		
// 	if(Vel_ts > AS5048_Vel->Last_Vel_ts) 
// 		dt = (Vel_ts - AS5048_Vel->Last_Vel_ts) / 8.0f * 1e-6f;
// 	else 
// 		dt = (htim6.Instance ->ARR - AS5048_Vel->Last_Vel_ts + Vel_ts)/ 8.0f * 1e-6f;
	
// 	if(dt < 0.0001f) 
// 		dt = 10000;
	
// 	AS5048_Vel->velocity = (Vel_Angle - AS5048_Vel->Vel_Last_Angle) / dt * PI /180;

// 	AS5048_Vel->Last_Vel_ts = Vel_ts;
//     AS5048_Vel->Vel_Last_Angle = Vel_Angle;
  
//     return AS5048_Vel->velocity;
// }


// uint8_t Flag = 0;
// float Angle_div, Angle_last;

// float AS5048_GetSpeed_rad(float Real_Angle)
// {
//     float T;
//     static uint16_t s_now, s_last;

//     if(Flag != 1)
//     {
//         Angle_last = Real_Angle; // ?????ε??????Angle_last?????
//         s_last = __HAL_TIM_GetCounter(&htim6);
//         Flag = 1;
//         return 0;
//     }
    
//     s_now = __HAL_TIM_GetCounter(&htim6);
    
//     if (s_last > s_now)
//         T = (htim6.Instance ->ARR - s_last + s_now) / 8.0f * 1e-6f;
//     else
//         T = (s_now - s_last) / 8.0f * 1e-6f;

//     if (T < 0.0001f)
//         T = 10000;

//     Angle_div = Real_Angle - Angle_last;
//     if (Angle_div > 180) // 0??360??????(?????)
//         Angle_div -= 360;
//     else if(Angle_div < -180)//360??0??????(????)
//         Angle_div += 360;

//     float Rad = Angle_div / T * PI / 180; // ??λ??rad/s
//     Angle_last = Real_Angle;
//     s_last = s_now;
//     return Rad;
// }
