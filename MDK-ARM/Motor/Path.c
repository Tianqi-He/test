////#include "Motor.h"
////#include "Path.h"
////#include "AS5048.h"
////#include "Serial.h"
////#include "My_Foc.h"
////#include "PID_Control.h"

////float test_data;

////PID_s straight_pid; // 直走PID结构体
////PID_s translation_pid;//平移PID结构体
////PID_s rotate_pid;//旋转Pid结构体

/////**
//// * @brief 函数功能：运动路径PID各项参数初始化
//// */
////void Path_PID_Init(void)
////{
//////============以下为直走PID初始化================
////    straight_pid.kp = 5.0f;
////    straight_pid.ki = 0.0f;
////    straight_pid.kd = 0.0f;
////    straight_pid.integral_max = 1000;
////    straight_pid.integral_min = -1000;
//////============以上为直走PID初始化================

//////============以下为平移PID初始化================
////    translation_pid.kp = 0.0f;
////    translation_pid.ki = 0.0f;
////    translation_pid.kd = 0.0f;
////    translation_pid.integral_max = 1000;
////    translation_pid.integral_min = -1000;
//////============以上为平移PID初始化================


//////============以下为旋转PID初始化================
////    rotate_pid.kp = 0.0f;
////    rotate_pid.ki = 0.0f;
////    rotate_pid.kd = 0.0f;
////    rotate_pid.integral_max = 1000;
////    rotate_pid.integral_min = -1000;
//////============以上为旋转PID初始化================

////}

////void Car_Set_MotLeft1(float target_rad, float target_position)
////{
////    if (target_rad < 0)
////        target_rad = -target_rad;
////    SVPWM_Position_Speed_Loop(&motor[M0], target_rad, target_position);
////}
////void Car_Set_MotLeft2(float target_rad, float target_position)
////{
////    if (target_rad < 0)
////        target_rad = -target_rad;
////    SVPWM_Position_Speed_Loop(&motor[M1], target_rad, target_position);
////}
////void Car_Set_MotRight1(float target_rad, float target_position)
////{
////    // 对target_position进行取反
////    target_position = -target_position;
////    if (target_rad < 0)
////        target_rad = -target_rad;
////    SVPWM_Position_Speed_Loop(&motor[M2], target_rad, target_position);
////}
////void Car_Set_MotRight2(float target_rad, float target_position)
////{
////    // 对target_position进行取反
////    target_position = -target_position;
////    if (target_rad < 0)
////        target_rad = -target_rad;
////    SVPWM_Position_Speed_Loop(&motor[M3], target_rad, target_position);
////}

/////**
//// * @brief 函数功能：小车左边电机控制
//// * @param target_rad [目标速度，单位:rad/s]
//// * @param target_position [目标位置，单位：度]
//// */
////void Car_Set_LeftMotor(float target_rad, float target_position)
////{
////    SVPWM_Position_Speed_Loop(&motor[M0], target_rad, target_position);
////    SVPWM_Position_Speed_Loop(&motor[M1], target_rad, target_position);
////}

/////**
//// * @brief 函数功能：小车右边边电机控制
//// * @param target_rad [目标速度，单位:rad/s]
//// * @param target_position [目标位置，单位：度]
//// */
////void Car_Set_RightMotor(float target_rad, float target_position)
////{
////    SVPWM_Position_Speed_Loop(&motor[M2], target_rad, -target_position);
////    SVPWM_Position_Speed_Loop(&motor[M3], target_rad, -target_position);
////}

/////**
//// * @brief 函数功能：小车以指定速度，指定角度，直走指定距离
//// * @param speed [直走速度，可忽略正负号（与distance有关），单位：rad/s]
//// * @param a [加速度，可忽略正负号（与distance有关），单位：rad/s]
//// * @param distance [直走距离,单位：度]
//// * @param target_yaw [直走方向目标角度]
//// * @return status [当前操作是否完成的状态，若完成则返回OK，若没有完成则返回NO]
//// * @note 当直走到达目标后要对straight_pid.value和straight_pid.errori进行复位，以免影响下次直走操作
//// */
////uint8_t Car_Go_Straight(float speed, float a, float distance, float target_yaw)
////{
////    //将speed与distance取相同
////    if(distance > 0)
////    {
////        if(speed < 0)
////            speed = -speed;
////    }
////    else
////    {
////        if(speed > 0)
////            speed = -speed;
////    }
////    //获取偏航角Yaw
////    float yaw = WIT_DATA.Yaw;
////    //定义梯形加减速结构体并进行初始化
////    static TRAPEZOIDAL_s left_trape = {.reset_flag = 1};
////    static TRAPEZOIDAL_s right_trape = {.reset_flag = 1};

////    // 目标Yaw角进行PID调制
////    PID_Controller_Angle(&straight_pid, yaw, target_yaw);

////    //进行差速调整Yaw角
////    float speed_left = speed - straight_pid.value;
////    float speed_right = speed + straight_pid.value;

////    //定义初速度
////    static float v0_left = 0;
////    static float v0_right = 0;
////    if (left_trape.reset_flag == 1 && right_trape.reset_flag == 1)
////    {
////        Motor_Get_Speed(&motor[M0]);
////        Motor_Get_Speed(&motor[M1]);
////        Motor_Get_Speed(&motor[M2]);
////        Motor_Get_Speed(&motor[M3]);
////        //对初速度进行初始化
////        v0_left = (motor[M0].speed + motor[M1].speed) * 0.5f;
////        v0_right = -(motor[M2].speed + motor[M3].speed) * 0.5f;
////    }
////    //左电机路程（单位：rad）
////    float s_left = (motor[M0].unlimited_shaft_angle + motor[M1].unlimited_shaft_angle) * 0.5f * INV_PI;
////    //右电机路程（单位：rad）
////    float s_right = (motor[M2].unlimited_shaft_angle + motor[M3].unlimited_shaft_angle) * 0.5f * INV_PI;
////    //进行梯形加减速调制
////    Trapezoidal_Acc_Dec(a, v0_left, speed_left, s_left, distance, &left_trape);
////    Trapezoidal_Acc_Dec(a, v0_right, speed_right, s_right, distance, &right_trape);

////    //设置电机的目标速度和目标位置
////    Car_Set_MotLeft1(left_trape.target_value_now, distance);
////    Car_Set_MotLeft2(left_trape.target_value_now, distance);
////    Car_Set_MotRight1(right_trape.target_value_now, distance);
////    Car_Set_MotRight2(right_trape.target_value_now, distance);

////    // 通过判断到目标位置的误差是否为0，返回相关状态
////    float all_error = position_pid[M0].error + position_pid[M1].error - position_pid[M2].error - position_pid[M3].error;
////    if (all_error < 0.2f && all_error > -0.2f)
////    {
////        left_trape.reset_flag = 1;
////        right_trape.reset_flag = 1;
////        return OK;
////    }
////    else
////    {
////        left_trape.reset_flag = 0;
////        right_trape.reset_flag = 0;
////        return NO;
////    }
////}

/////**
//// * @brief 函数功能：小车以指定速度，指定角度，平移指定距离
//// * @param speed [直走速度，单位：rad/s]
//// * @param distance [直走距离：单位：度]
//// * @param target_yaw [直走方向目标角度]
//// */
////void Car_Go_Translation(float speed, float distance, float target_yaw)
////{
////    // 获取偏航角Yaw
////    float yaw = WIT_DATA.Yaw;

////    // 目标Yaw角进行PID调制
////    PID_Controller_Angle(&straight_pid, yaw, target_yaw);

////    // 进行差速调整Yaw角
////    float speed_left = speed - straight_pid.value;
////    float speed_right = speed + straight_pid.value;

////    // 麦克纳姆轮平移运动学解算
////    Car_Set_MotLeft1(-speed_right, distance);
////    Car_Set_MotLeft2(speed_left, distance);
////    Car_Set_MotRight1(speed_right, distance);
////    Car_Set_MotRight2(-speed_left, distance);
////}

/////**
//// * @brief 函数功能：小车以指定速度旋转指定角度
//// * @param speed [旋转速度，单位：rad/s]
//// * @param target_yaw [目标角度,范围[-180,180]]
//// */
////void Car_Rotate(float speed, float target_yaw)
////{
////    // 获取偏航角Yaw
////    float yaw = WIT_DATA.Yaw;

////    // 目标Yaw角进行PID调制
////    PID_Controller_Angle(&rotate_pid, yaw, target_yaw);

////    //将PID输出值限幅在目标速度范围内
////    rotate_pid.value = Limit(-speed, speed, rotate_pid.value);

////    //设置左右电机正反转以进行旋转
////    float speed_left = -rotate_pid.value;
////    float speed_right = rotate_pid.value;

////    //左电机
////    SVPWM_Speed_Loop(&motor[M0], speed_left);
////    SVPWM_Speed_Loop(&motor[M1], speed_left);
////    //右电机
////    SVPWM_Speed_Loop(&motor[M2], speed_right);
////    SVPWM_Speed_Loop(&motor[M3], speed_right);
////}

/////**
//// * @brief 函数功能：小车全向控制
//// * @param max_speed [单位：rad/s]
//// * @param target_distance [目标距离，单位：度]
//// * @param target_yaw [目标运动角度，单位：度]
//// * @param w [旋转速度，单位：rad/s]
//// */
////void Car_All_Direction_Contorl(float max_speed, float target_distance, float target_yaw, float w)
////{
//////    //轮子转速
//////    float v_w[NUM_MOTORS];
//////    float v_tx = max_speed * sinf(target_yaw);//x轴方向分速度
//////    float v_ty = max_speed * cosf(target_yaw);//y轴方向分速度

//////    //左前
//////    v_w[M0] = v_tx - v_ty - w * (R_X + R_Y);
//////    //右前
//////    v_w[M2] = v_tx + v_ty + w * (R_X + R_Y);
//////    //左后
//////    v_w[M1] = v_tx + v_ty - w * (R_X + R_Y);
//////    //右后
//////    v_w[M3] = v_tx - v_ty + w * (R_X + R_Y);
////}

///**
// * @brief 函数功能：梯形加减速算法
// * @param a [加速度,可忽略正负号，单位：rad/s]
// * @param current_v [当前速度，单位：rad/s]
// * @param max_v [最终速度，要注意正负号，单位：rad/s]
// * @param current_s [当前位置,可忽略正负号,单位：rad]
// * @param target_s [目标位置,可忽略正负号,单位：度]
// * @param trapezoidal [梯形加减速相关结构体指针]
// * @param [输出：最终得到的当前目标速度] trapezoidal->target_value_now
// * @note trapezoidal结构体需定义为静态变量或全局变量，并将其reset_flag赋值1(1为复位)，仅在到达目标位置操作后进行复位,复位后会自动变0
// */
//void Trapezoidal_Acc_Dec(float delateT, float a, float current_v, float max_v, float current_s, float target_s, TRAPEZOIDAL_s *trapezoidal)
//{
//   // 将梯形图分为三段s1,s2,s3
//   float s1, s3;
//   static float last_s = 0;

//   // 将加速度都取正
//   if (a < 0)
//       a = -a;

//   // 将度转化为弧度
//   target_s *= INV_PI;

//   // 进行路径规划
//    if (trapezoidal->reset_flag == 1 || target_s != last_s)
//    {
//        last_s = target_s;
//        // 将目标位置化为正，以进行开方计算
//        if (target_s < 0)
//            target_s = -target_s;
//            //获取初速度
//        trapezoidal->v0 = current_v;
//        // 将当前目标速度初始化为初速度
//        trapezoidal->target_value_now = current_v;
//        // 计算可达到的速度
//        trapezoidal->v_available = sqrtf(0.5f * trapezoidal->v0 * trapezoidal->v0 + a * target_s);
//        trapezoidal->reset_flag = 0;
//    }

//   // ========================目标速度大于0========================
//   if (max_v > 0)
//   {
//       // 当目标速度速度为正，则目标位置和当前位置也为正
//       if (target_s < 0)
//           target_s = -target_s;
//       if(current_s < 0)
//           current_s = -current_s;

//       // 当初速度小于等于目标速度
//       if (trapezoidal->v0 <= max_v)
//       {
//           // 若可到达的速度小于目标速度，则vt图整体上为三角形
//           if (trapezoidal->v_available <= max_v)
//           {
//               s1 = (trapezoidal->v_available * trapezoidal->v_available - trapezoidal->v0 * trapezoidal->v0) * 0.5f / a; // 加速距离
//               if (current_s <= s1)
//                   trapezoidal->target_value_now += a * delateT; // 加速
//               else
//                   trapezoidal->target_value_now -= a * delateT; // 减速

//               test_data = trapezoidal->target_value_now;
//               // 对速度进行限幅
//               trapezoidal->target_value_now = Limit(0, trapezoidal->v_available, trapezoidal->target_value_now);
//           }
//           // 若可到达的速度大于目标速度，则vt图整体上为梯形
//           else
//           {
//               s1 = (max_v * max_v - trapezoidal->v0 * trapezoidal->v0) * 0.5f / a; // 加速距离
//               s3 = (max_v * max_v) * 0.5f / a;             // 减速距离
//               if (current_s < s1)
//                   trapezoidal->target_value_now += a * delateT; // 加速
//               else if (current_s > (target_s - s3))
//                   trapezoidal->target_value_now -= a * delateT; // 减速
//               // 对速度进行限幅
//               trapezoidal->target_value_now = Limit(0, max_v, trapezoidal->target_value_now);
//           }
//       }
//       // 当初速度大于目标速度
//       else
//       {
//           s1 = (trapezoidal->v0 * trapezoidal->v0 - max_v * max_v) * 0.5f / a; // 减速距离
//           s3 = (max_v * max_v) * 0.5f / a;           // 减速距离
//           // 若两段减速距离距离超过了目标距离,则全程匀减速
//           if ((s1 + s3) > target_s)
//           {
//               // 重新规划加速度a
//               a = trapezoidal->v0 * trapezoidal->v0 * 0.5f / target_s;
//               trapezoidal->target_value_now -= a * delateT;

//               // 进行限幅
//               if (trapezoidal->target_value_now < 0)
//                   trapezoidal->target_value_now = 0;
//           }
//           // 若到达目标距离可按目标加速度进行
//           else
//           {
//               // 一次减速段
//               if (current_s < s1)
//               {
//                   trapezoidal->target_value_now -= a * delateT;
//                   // 可能会减过头
//                   if (trapezoidal->target_value_now < max_v)
//                       trapezoidal->target_value_now = max_v;
//               }
//               // 二次减速段
//               else if (current_s > (target_s - s3))
//               {
//                   trapezoidal->target_value_now -= a * delateT;
//                   // 进行限幅
//                   if (trapezoidal->target_value_now < 0)
//                       trapezoidal->target_value_now = 0;
//               }
//           }
//       }
//   }
//   // ========================目标速度小于0========================
//   else
//   {
//       // 取目标位置和当前位置的绝对值
//       if (target_s < 0)
//           target_s = -target_s;
//       if (current_s < 0)
//           current_s = -current_s;

//       //当初速度大于目标速度（初始速度绝对值小）
//       if (trapezoidal->v0 >= max_v)
//       {
//           // 若可到达的速度小于目标速度的绝对值，则vt图整体上为三角形
//           if (trapezoidal->v_available <= -max_v)
//           {
//               s1 = (trapezoidal->v_available * trapezoidal->v_available - trapezoidal->v0 * trapezoidal->v0) * 0.5f / a; // 加速距离
//               if (current_s <= s1)
//                   trapezoidal->target_value_now -= a * delateT; // 反向加速
//               else
//                   trapezoidal->target_value_now += a * delateT; // 反向减速

//               // 对速度进行限幅
//               trapezoidal->target_value_now = Limit(-trapezoidal->v_available, 0, trapezoidal->target_value_now);
//           }
//           // 若可到达的速度大于目标速度，则vt图整体上为梯形
//           else
//           {
//               s1 = (max_v * max_v - trapezoidal->v0 * trapezoidal->v0) * 0.5f / a; // 加速距离
//               s3 = (max_v * max_v) * 0.5f / a;           // 减速距离
//               if (current_s < s1)
//                   trapezoidal->target_value_now -= a * delateT; // 反向加速
//               else if (current_s > (target_s - s3))
//                   trapezoidal->target_value_now += a * delateT; // 反向减速
//               // 对速度进行限幅
//               trapezoidal->target_value_now = Limit(max_v, 0, trapezoidal->target_value_now);
//           }
//       }
//       // 当初速度小于目标速度（初始速度绝对值大）
//       else
//       {
//           s1 = (trapezoidal->v0 * trapezoidal->v0 - max_v * max_v) * 0.5f / a; // 减速距离
//           s3 = (max_v * max_v) * 0.5f / a;           // 减速距离
//           // 若两段减速距离距离超过了目标距离,则全程反向匀减速
//           if ((s1 + s3) > target_s)
//           {
//               // 重新规划加速度a
//               a = trapezoidal->v0 * trapezoidal->v0 * 0.5f / target_s;
//               trapezoidal->target_value_now += a * delateT;

//               // 进行限幅
//               if (trapezoidal->target_value_now > 0)
//                   trapezoidal->target_value_now = 0;
//           }
//           // 若到达目标距离可按目标加速度进行
//           else
//           {
//               // 一次反向减速段
//               if (current_s < s1)
//               {
//                   trapezoidal->target_value_now += a * delateT;
//                   // 可能会减过头
//                   if (trapezoidal->target_value_now > max_v)
//                       trapezoidal->target_value_now = max_v;
//               }
//               // 二次减速段
//               else if (current_s > (target_s - s3))
//               {
//                   trapezoidal->target_value_now += a * delateT;
//                   // 进行限幅
//                   if (trapezoidal->target_value_now > 0)
//                       trapezoidal->target_value_now = 0;
//               }
//           }
//       }
//   }
//}
