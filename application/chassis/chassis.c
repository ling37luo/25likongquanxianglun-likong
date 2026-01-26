/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
static PIDInstance chassis_pid_x, chassis_pid_y, chassis_pid_wz;
static referee_info_t* referee_data; // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

static float dt = 0;
/* 用于自旋变速策略的时间变量 */
static float t=0.3;
static float target_power1=40;
/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static  float Now_chassis_vx , Now_chassis_vy , Now_chassis_wz,chassis_vx_ref, chassis_vy_ref;
static float chassis_vx, chassis_vy,chassis_wz;     // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅

void ChassisInit()
{
    PID_Init_Config_s chassis_vx_pid_config = {
        .Kp = 0.5, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 45000,
        .MaxOut = 50000,
    };
    PID_Init_Config_s chassis_vy_pid_config = {
        .Kp = 0.5, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 45000,
        .MaxOut = 50000,
    };
    PID_Init_Config_s chassis_vz_pid_config = {
        .Kp = 0.15, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 45000,
        .MaxOut = 50000,
    };
    PIDInit(&chassis_pid_x, &chassis_vx_pid_config);
    PIDInit(&chassis_pid_y, &chassis_vy_pid_config);
    PIDInit(&chassis_pid_wz, &chassis_vz_pid_config);
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 7, // 4.5
                .Ki = 0.5,  // 0
                .Kd = 0,  // 0
                .IntegralLimit = 45000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 50000,
            },
            .current_PID = {
                .Kp = 0.5, // 0.4
                .Ki = 0.1,   // 0
                .Kd = 0,
                .IntegralLimit = 45000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 50000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);
    
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */

static void MecanumCalculate()
{
    if(chassis_vx==0 && chassis_vy==0 && chassis_cmd_recv.wz==0)
    {
        vt_lf=0,vt_rf=0,vt_lb=0,vt_rb=0;
    }
    else
    {
        vt_lf = -chassis_vx - chassis_vy + chassis_wz * LF_CENTER;
        vt_rf = +chassis_vx - chassis_vy + chassis_wz * RF_CENTER;
        vt_lb = -chassis_vx + chassis_vy + chassis_wz * LB_CENTER;
        vt_rb = +chassis_vx + chassis_vy + chassis_wz * RB_CENTER;
    }
}
/**
 * @brief 底盘运动学正解
 *
 */
static void ChassisSelfCalculate()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    Now_chassis_vx = 0;
    Now_chassis_vy = 0;
    Now_chassis_wz = 0;
    Now_chassis_vx += ( + motor_rf->measure.speed_aps - motor_lf->measure.speed_aps)/4;
    Now_chassis_vx += ( + motor_rb->measure.speed_aps - motor_lb->measure.speed_aps)/4;
    Now_chassis_vy += ( - motor_rf->measure.speed_aps - motor_lf->measure.speed_aps)/4;
    Now_chassis_vy += ( + motor_rb->measure.speed_aps + motor_lb->measure.speed_aps)/4;
    Now_chassis_wz =  (motor_lb->measure.speed_aps + motor_rb->measure.speed_aps+motor_rf->measure.speed_aps+motor_lf->measure.speed_aps)/4;
}
static float MotorPowerCalculate(DJIMotorInstance *motor)
{
    float power=0;
    power=0.6641993412640775f+0.006444284468539646f*motor->motor_controller.pid_ref*0.001220703125f+0.0001423857226262331f*motor->measure.speed_aps*DEGREE_2_RAD+
          0.017644430204543864f*motor->measure.speed_aps*DEGREE_2_RAD*motor->motor_controller.pid_ref*0.001220703125f+0.1650143850678086f*motor->motor_controller.pid_ref*0.001220703125f*motor->motor_controller.pid_ref*0.001220703125f+
          3.096721772539512e-05f*motor->measure.speed_aps*DEGREE_2_RAD*motor->measure.speed_aps*DEGREE_2_RAD;
    return power;
}
#include <math.h>

float solve_eta_quadratic(float target_power) {
    // 初始化总系数
    float total_a = 0, total_b = 0, total_c = 0;

    // 遍历四个电机，累加系数
    DJIMotorInstance *motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    for (int i = 0; i < 4; i++) {
        DJIMotorInstance *motor = motors[i];
        float pid_ref = motor->motor_controller.pid_ref;
        float speed_aps_rad = motor->measure.speed_aps * DEGREE_2_RAD;

        // 计算单个电机的系数
        float a = 0.1650143850678086f * pid_ref * 0.001220703125f * pid_ref * 0.001220703125f;
        float b = 0.006444284468539646f * pid_ref * 0.001220703125f +
                  0.017644430204543864f * speed_aps_rad * pid_ref * 0.001220703125f;
        float c = 0.6641993412640775f + 0.0001423857226262331f * speed_aps_rad +
                  3.096721772539512e-05f * speed_aps_rad * speed_aps_rad;

        // 累加到总系数
        total_a += a;
        total_b += b;
        total_c += c;
    }

    // 调整总 c 值为目标功率
    total_c -= target_power;

    // 计算判别式
    float discriminant = total_b * total_b - 4 * total_a * total_c;
    if (discriminant < 0) {
        // 无实数解
        return 0.0f; // 返回错误值
    }

    // 计算两个解
    float sqrt_discriminant = sqrt(discriminant);
    float eta1 = (-total_b + sqrt_discriminant) / (2 * total_a);
    float eta2 = (-total_b - sqrt_discriminant) / (2 * total_a);

    // 筛选解
    float valid_eta = 0.0f; // 默认值为0.0f
    int valid_count = 0;

    if (eta1 >= 0 && eta1 <= 1) {
        valid_eta = eta1;
        valid_count++;
    }
    if (eta2 >= 0 && eta2 <= 1) {
        valid_eta = (valid_count == 0) ? eta2 : fmax(valid_eta, eta2);
        valid_count++;
    }

    // 如果没有有效解，返回0.0f
    return (valid_count > 0) ? valid_eta : 0.0f;
}
// @todo: 正弦浮动小陀螺
static float wz=0;
static int get()
{
    float i=DWT_GetTimeline_s();
    wz =5000.0f+500*arm_sin_f32(2*PI*1*i);

    return wz;
}
static float total_power=0;
static float limit_power=0;
static float eta_raw=0;
static float eta = 0;
//滤波参数
static float eta_filtered = 1.0f;        // 滤波后的 eta
static const float ETA_ALPHA = 0.02f;    // 滤波系数，越小越平滑（建议 0.02~0.10）

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *@todo 后续加个形参，根据等级改变限幅
 */

static void LimitChassisOutput()
{
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;


    // total_power=MotorPowerCalculate(motor_lf,vt_lf)+MotorPowerCalculate(motor_rf,vt_rf)+MotorPowerCalculate(motor_lb,vt_lb)+MotorPowerCalculate(motor_rb,vt_rb);
    // limit_power=MotorPowerCalculate(motor_lf,vt_lf)+MotorPowerCalculate(motor_rf,vt_rf)+MotorPowerCalculate(motor_lb,vt_lb)+MotorPowerCalculate(motor_rb,vt_rb);
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);
    // total_power=MotorPowerCalculate(motor_lf)+MotorPowerCalculate(motor_rf)+MotorPowerCalculate(motor_lb)+MotorPowerCalculate(motor_rb);
    //  // 判断是否超出功率限制
    // if (fabs(total_power) > chassis_cmd_recv.max_power) {
    //     float target_power = (total_power > 0) ? chassis_cmd_recv.max_power : -chassis_cmd_recv.max_power; // 根据功率符号设置目标功率

    //     // 调用 solve_eta_quadratic
    //     eta_raw = solve_eta_quadratic(target_power);

        
    // }
    // else
    // {
    //     // 功率没超限，允许 eta 慢慢恢复到 1
    //     eta_raw = 1.0f;
    // }
    
    // // 渐变滤波（核心缓冲）
    // eta_filtered = eta_filtered * (1.0f - ETA_ALPHA) + eta_raw * ETA_ALPHA;
    // eta = (eta_filtered < 1.0) ? eta_filtered : 1.0;

    // motor_lb->motor_controller.pid_ref *= eta;
    // motor_rb->motor_controller.pid_ref *= eta;
    // motor_lf->motor_controller.pid_ref *= eta;
    // motor_rf->motor_controller.pid_ref *= eta;
    // limit_power=MotorPowerCalculate(motor_lf)+MotorPowerCalculate(motor_rf)+MotorPowerCalculate(motor_lb)+MotorPowerCalculate(motor_rb);

}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}
static float x;
/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
        ui_data.chassis_mode = CHASSIS_ZERO_FORCE;
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        chassis_cmd_recv.wz = 0;
        ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
        // wz=0;

        //chassis_cmd_recv.wz = 0.1*(float)rc_data[LAST].rc.rocker_r_;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
        //chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        chassis_cmd_recv.wz = 5.0f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        if(chassis_cmd_recv.wz>=2500)chassis_cmd_recv.wz=2500;
        if(chassis_cmd_recv.wz<=-2500)chassis_cmd_recv.wz=-2500;
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // wz=0;
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
        //chassis_cmd_recv.wz = 3500;
        int get_wz =get();
        chassis_cmd_recv.wz = 5000;
        ui_data.chassis_mode = CHASSIS_ROTATE;
        if(x==0)
        x=(motor_lb->measure.real_current+motor_rb->measure.real_current+motor_lf->measure.real_current+motor_rf->measure.real_current)/4;
        else
        x=(motor_lb->measure.real_current+motor_rb->measure.real_current+motor_lf->measure.real_current+motor_rf->measure.real_current)/4*0.1+x*0.9;

        break;
    default:
        break;
    }

    
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 云台相对于底盘顺时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx_ref = +chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
    chassis_vy_ref = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
    chassis_vx=PIDCalculate(&chassis_pid_x,Now_chassis_vx, chassis_vx_ref);
    chassis_vy=PIDCalculate(&chassis_pid_y,Now_chassis_vy, chassis_vy_ref);
    chassis_wz=PIDCalculate(&chassis_pid_wz,Now_chassis_wz, chassis_cmd_recv.wz);
    // 根据控制模式进行正运动学解算,计算底盘输出
    MecanumCalculate();
    ChassisSelfCalculate();
    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
