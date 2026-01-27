#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include "referee_task.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <stdbool.h>  // 添加这个头文件以使用bool类型
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

// 静态变量用于跟踪时间
static float start_time = 0.0f;  // 上电开始时间
static bool initialized = false; // 是否已经初始化

/**
 * @brief 重写的底盘任务，用于测试缓慢向前移动
 * 
 */
void TestForwardTask()
{
    // 获取当前时间戳
    float current_time = DWT_GetTimeline_s();
    
    // 如果是第一次运行，记录开始时间
    if (!initialized) {
        start_time = current_time;
        initialized = true;
        
        // 使能所有电机
        extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 计算运行时间
    float elapsed_time = current_time - start_time;
    
    // 设定缓慢移动的持续时间（秒）
    // const float move_duration = 5.0f; // 持续5秒向前移动，现在移除时间限制
    
    // 根据运行时间决定运动状态
    // 移除时间限制，一直向前移动
    // if (elapsed_time < move_duration) {
        // 持续向前移动
        float speed_factor = 0.9f; // 增加速度因子，从0.3提高到0.6
        
        // 计算向前的速度
        float forward_speed = 4000.0f * speed_factor; // 提高速度，从1000提高到2000
        
        // 直接设置电机速度，实现向前移动
        extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
        DJIMotorSetRef(motor_lf, forward_speed);  // 左前轮
        DJIMotorSetRef(motor_rf, forward_speed);  // 右前轮
        DJIMotorSetRef(motor_lb, -forward_speed); // 左后轮（方向相反）
        DJIMotorSetRef(motor_rb, -forward_speed); // 右后轮（方向相反）
    // } else {
    //     // 时间结束后停止所有电机
    //     extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
    //     DJIMotorSetRef(motor_lf, 0.0f);
    //     DJIMotorSetRef(motor_rf, 0.0f);
    //     DJIMotorSetRef(motor_lb, 0.0f);
    //     DJIMotorSetRef(motor_rb, 0.0f);
    // }
}