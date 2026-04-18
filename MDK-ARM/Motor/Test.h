#ifndef __TEST_H
#define __TEST_H

// 目标检测结构体
typedef struct
{
    uint16_t cx;       // 目标X坐标
    uint16_t cy;       // 目标Y坐标
    uint8_t valid;     // 目标有效性 (0-100)
    uint16_t width;    // 目标宽度
    uint16_t height;   // 目标高度
    uint32_t lastSeen; // 最后检测到的时间戳
} TargetDetection;

// 卡尔曼滤波器结构
typedef struct
{
    float q; // 过程噪声协方差
    float r; // 测量噪声协方差
    float x; // 状态估计
    float p; // 估计协方差
    float k; // 卡尔曼增益
} KalmanFilter;

// 云台状态定义
typedef enum
{
    STATE_INITIALIZING, // 初始化状态
    STATE_TRACKING,     // 目标追踪状态
    STATE_SEARCHING,    // 目标搜索状态
    STATE_LOST          // 目标丢失状态
} GimbalState;

// 全局状态变量
extern GimbalState gimbalState;

float MIN(float a, float b);
float MAX(float a, float b);
int8_t Enhanced_Tracking_X(uint8_t *init_flag, float target_x, float max_speed, float max_iq);
int8_t Enhanced_Tracking_Y(uint8_t *init_flag, float target_y, float max_speed, float max_iq);
void Search_Pattern(void);
void Adaptive_PID_Tuning(void);

#endif
