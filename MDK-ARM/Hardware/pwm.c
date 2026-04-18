#include "main.h"              
#include "tim.h"

void M0_PWM_A(float Compare)
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,Compare);
}

void M0_PWM_B(float Compare)
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,Compare);
}

void M0_PWM_C(float Compare)
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,Compare);
}
void M1_PWM_A(float Compare)
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,Compare);
}

void M1_PWM_B(float Compare)
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,Compare);
}

void M1_PWM_C(float Compare)
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,Compare);
}
//void M2_PWM_A(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_1,Compare);
//}

//void M2_PWM_B(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_2,Compare);
//}

//void M2_PWM_C(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_3,Compare);
//}
//void M3_PWM_A(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,Compare);
//}

//void M3_PWM_B(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_2,Compare);
//}

//void M3_PWM_C(float Compare)
//{
//	__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_3,Compare);
//}

void PWM_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

//    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
//    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
//    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);

//    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
//    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
//    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, GPIO_PIN_SET);
//    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
}
