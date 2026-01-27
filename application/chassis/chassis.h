#ifndef CHASSIS_H
#define CHASSIS_H

#include "dji_motor.h"  // 添加对电机类型的引用

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 * 
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 * 
 */
void ChassisTask();

// 声明电机实例，供测试程序使用
extern DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;

#endif // CHASSIS_H