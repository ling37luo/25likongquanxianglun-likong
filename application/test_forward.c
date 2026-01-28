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
#include "remote_control.h"  // 添加遥控器控制头文件

// 静态变量用于跟踪时间
static float start_time = 0.0f;  // 上电开始时间
static bool initialized = false; // 是否已经初始化

/**
 * @brief 调试函数：打印遥控器数据
 * 
 */
void DebugRCTask()
{
    // 获取遥控器控制数据 - 从全局变量获取
    extern RC_ctrl_t *rc_data;
    
    if(rc_data != NULL) {
        // 打印遥控器摇杆数据，用于调试
        printf("RC Data - L(%.2f, %.2f), R(%.2f, %.2f), Dial(%.2f)\r\n",
               (float)rc_data[TEMP].rc.rocker_l_, 
               (float)rc_data[TEMP].rc.rocker_l1,
               (float)rc_data[TEMP].rc.rocker_r_, 
               (float)rc_data[TEMP].rc.rocker_r1,
               (float)rc_data[TEMP].rc.dial);
        
        // 打印开关状态
        printf("Switch - Left(%d), Right(%d)\r\n", 
               rc_data[TEMP].rc.switch_left, 
               rc_data[TEMP].rc.switch_right);
        
        // 打印鼠标数据
        printf("Mouse - X:%d, Y:%d, L:%d, R:%d\r\n",
               rc_data[TEMP].mouse.x,
               rc_data[TEMP].mouse.y,
               rc_data[TEMP].mouse.press_l,
               rc_data[TEMP].mouse.press_r);
        
        // 打印键盘数据
        printf("Keys - W:%d, S:%d, A:%d, D:%d\r\n",
               rc_data[TEMP].key[KEY_PRESS].w,
               rc_data[TEMP].key[KEY_PRESS].s,
               rc_data[TEMP].key[KEY_PRESS].a,
               rc_data[TEMP].key[KEY_PRESS].d);
    } else {
        printf("RC Data is NULL!\r\n");
    }
    
    // 延时一段时间，避免打印过多数据
    DWT_Delay(1000000); // 延时约1秒
}

/**
 * @brief 检查遥控器是否在线
 * 
 */
void CheckRCOnlineStatus()
{
    if (RemoteControlIsOnline()) {
        printf("Remote Control: ONLINE\r\n");
    } else {
        printf("Remote Control: OFFLINE\r\n");
    }
}

/**
 * @brief 重写的底盘任务，用于测试缓慢向前移动
 * 
 */
void TestForwardTask()
{
    // 检查遥控器是否在线
    if (!RemoteControlIsOnline()) {
        // 遥控器不在线，可能需要某种提示
        // 这里可以选择继续默认行为或采取其他措施
    }
    
    // 获取遥控器控制数据 - 从全局变量获取
    extern RC_ctrl_t *rc_data;
    
    // 检查遥控器是否有有效输入
    if(rc_data != NULL) {
        // 如果遥控器有输入（非零），优先执行遥控器指令
        if(fabs(rc_data[TEMP].rc.rocker_l1) > 10 || fabs(rc_data[TEMP].rc.rocker_r_) > 10 || fabs(rc_data[TEMP].rc.rocker_r1) > 10) {
            // 遥控器有输入，按正常方式控制底盘
            
            // 使能所有电机
            extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
            DJIMotorEnable(motor_lf);
            DJIMotorEnable(motor_rf);
            DJIMotorEnable(motor_lb);
            DJIMotorEnable(motor_rb);
            
            // 将遥控器的输入转换为底盘运动
            float vx = rc_data[TEMP].rc.rocker_r1;  // 前后方向 (右摇杆垂直)
            float vy = rc_data[TEMP].rc.rocker_r_;  // 左右方向 (右摇杆水平)
            float wz = rc_data[TEMP].rc.rocker_l_;  // 旋转方向 (左摇杆水平)
            
            // 应用遥控器输入
            extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
            DJIMotorSetRef(motor_lf, vx - vy - wz);  // 左前轮
            DJIMotorSetRef(motor_rf, vx + vy + wz);  // 右前轮
            DJIMotorSetRef(motor_lb, -vx - vy - wz); // 左后轮
            DJIMotorSetRef(motor_rb, -vx + vy + wz); // 右后轮
            return;
        }
    }
    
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

    // 持续向前移动
    float speed_factor = 0.6f; // 增加速度因子，从0.3提高到0.6
    
    // 计算向前的速度
    float forward_speed = 2000.0f * speed_factor; // 提高速度，从1000提高到2000
    
    // 直接设置电机速度，实现向前移动
    extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
    DJIMotorSetRef(motor_lf, forward_speed);  // 左前轮
    DJIMotorSetRef(motor_rf, forward_speed);  // 右前轮
    DJIMotorSetRef(motor_lb, -forward_speed); // 左后轮（方向相反）
    DJIMotorSetRef(motor_rb, -forward_speed); // 右后轮（方向相反）
}