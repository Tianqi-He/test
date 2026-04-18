#include "main.h"
#include "Delay.h"
#include "Lowpass_Filter.h"

#define _2PI       6.28318530718f

// float y = 0;
// float Lowpassfilter_sim(float x)
// {
// 	float out = 0.9*x + 0.1*y;
// 	y = x;
// 	return out;
// }


// float Lowpassfilter(float Tf, float x)
// {
// 	float Ts = 0.0f;
//     static float Last_y = 0.0;
//     static uint16_t last_s1 = 0;
	
//     uint16_t now_s1 = __HAL_TIM_GetCounter(&htim6);

//     if (last_s1 > now_s1)
//         Ts = (htim6.Instance->ARR - last_s1 + now_s1) / 8.0f * 1e-6f;
//     else
//         Ts = (now_s1 - last_s1) / 8.0f * 1e-6f;

//     if (Ts < 0 || Ts >= 0.005f)
//         Ts = 0.001f;

// 	if(Ts<0.0||Ts==0) Ts = 0.0015f;
// 	else if(Ts>0.005f)
// 	{
// 		Last_y = x;
// 		last_s1 = now_s1;
// 		return x;
// 	}
// 	float alpha = Tf / (Tf + Ts);
// 	float y = alpha * Last_y + (1.0f - alpha) * x;
	
// 	Last_y = y;
// 	last_s1 = now_s1;

// 	return y;
// }

// float Lowpassfilter_id(float Tf, float x)
// {
//     float Ts = 0.0f;
//     static float Last_y = 0.0;
//     static uint16_t last_s1 = 0;

//     uint16_t now_s1 = __HAL_TIM_GetCounter(&htim6);

//     if (last_s1 > now_s1)
//         Ts = (htim6.Instance->ARR - last_s1 + now_s1) / 8.0f * 1e-6f;
//     else
//         Ts = (now_s1 - last_s1) / 8.0f * 1e-6f;

//     if (Ts < 0.0f || Ts >= 0.005f)
//         Ts = 0.001f;

//     if (Ts <= 0.0f)
//         Ts = 0.0015f;
//     else if (Ts > 0.005f)
//     {
//         Last_y = x;
//         last_s1 = now_s1;
//         return x;
//     }
//     float alpha = Tf / (Tf + Ts);
//     float y = alpha * Last_y + (1.0f - alpha) * x;

//     Last_y = y;
//     last_s1 = now_s1;

//     return y;
// }

/**
 * @brief 函数功能：低通滤波
 * @param Tf [截止频率]
 * @param x [要滤波的对象]
 * @param lowpass [相关结构体]使用前要进行定义，为了多次调用时不互相干扰
 */
float Lowpassfilter(float Tf, float x, LOWPASS_s *lowpass)
{
    float Ts = 0.0f;
    uint16_t now_s1 = __HAL_TIM_GetCounter(&htim6);

    if (lowpass->last_s1 > now_s1)
        Ts = (htim6.Instance->ARR - lowpass->last_s1 + now_s1) / 8.0f * 1e-6f;
    else
        Ts = (now_s1 - lowpass->last_s1) / 8.0f * 1e-6f;

    if (Ts < 0.0f || Ts >= 0.005f)
        Ts = 0.001f;

    if (Ts <= 0.0f)
        Ts = 0.0015f;
    else if (Ts > 0.3f)//0.005f
    {
        lowpass->Last_y = x;
        lowpass->last_s1 = now_s1;
        return x;
    }
    float alpha = Tf / (Tf + Ts);
    float y = alpha * lowpass->Last_y + (1.0f - alpha) * x;

    lowpass->Last_y = y;
    lowpass->last_s1 = now_s1;

    return y;
}

// void Lowpassfilter(float tf, LOWPASS_s *lowpass)
// {
//     float Ts = 0.0f;

//     uint16_t now_s = __HAL_TIM_GetCounter(&htim6);

//     if (lowpass->last_s > now_s)
//         Ts = (htim6.Instance->ARR - lowpass->last_s + now_s) / 8.0f * 1e-6f;
//     else
//         Ts = (now_s - lowpass->last_s) / 8.0f * 1e-6f;

//     if (Ts < 0.0f || Ts >= 0.005f)
//         Ts = 0.001f;

//     if (Ts <= 0.0f)
//         Ts = 0.0015f;
//     else if (Ts > 0.005f)
//     {
//         lowpass->last_value = lowpass->input_value;
//         lowpass->last_s = now_s;
//         lowpass->value = lowpass->input_value;
//         return;
//     }
//     float alpha = tf / (tf + Ts);
//     lowpass->value = alpha * lowpass->last_value + (1.0f - alpha) * lowpass->input_value;

//     lowpass->last_value = lowpass->value;
//     lowpass->last_s = now_s;
// }

// void Lowpassfilter(float tf, LOWPASS_s *lowpass)
// {
//     float Ts = 0.0f;
//     const float MAX_VALID_TS = 0.005f; // 5ms threshold for valid timestep

//     uint16_t now_s = __HAL_TIM_GetCounter(&htim6);

//     // Calculate time difference (handles timer overflow)
//     if (lowpass->last_s > now_s)
//     {
//         Ts = (htim6.Instance->ARR - lowpass->last_s + now_s) / 8.0f * 1e-6f;
//     }
//     else
//     {
//         Ts = (now_s - lowpass->last_s) / 8.0f * 1e-6f;
//     }

//     // Handle invalid/negative time steps
//     if (Ts < 0.0f || Ts > MAX_VALID_TS)
//     {
//         // Reset filter state if time gap is too large
//         lowpass->value = lowpass->input_value;
//         lowpass->last_value = lowpass->input_value;
//         lowpass->last_s = now_s;
//         return; // Exit after reset
//     }

//     // Normal filter update
//     float alpha = tf / (tf + Ts);
//     lowpass->value = alpha * lowpass->last_value + (1.0f - alpha) * lowpass->input_value;

//     // Update state variables
//     lowpass->last_value = lowpass->value;
//     lowpass->last_s = now_s;
// }
