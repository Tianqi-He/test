#include "tim.h"

/**
 * @brief 函数功能：声光相关传感器初始化
 */
void ShengGuang_Init(void)
{
	//LED,激光控制口
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

/**
 * @brief 函数功能：激光控制器
 * @param status [为1时激光亮，为0时激光灭]
 */
void Laser(uint8_t status)
{
	if(status == 1)
	{
		//3.3VPWM输出
		__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_4, 5544);
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,GPIO_PIN_SET);
	}
	else
	{
		__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_4, 0);
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,GPIO_PIN_RESET);
	}
}

void LED(uint8_t status)
{
    if(status == 1)
	{
		//3.3VPWM输出
		__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1, 5544);
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13,GPIO_PIN_SET);
	}
	else
	{
		__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1, 0);
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13,GPIO_PIN_RESET);
	}
}

void Buzzer(uint8_t status)
{
    if(status == 1)
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
}
