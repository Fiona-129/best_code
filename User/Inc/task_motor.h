#ifndef __TASK_MOTOR_H
#define __TASK_MOTOR_H

#include "main.h"
#include "can_receive.h"
#include "pid.h"
#include <stdint.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

#ifndef GIMBAL_TASK_CONTROL_TIME
#define GIMBAL_TASK_CONTROL_TIME 1
#endif

#ifndef FULL_RANGE
#define FULL_RANGE 8192
#define HALF_RANGE 4096  
#define Motor_Ecd_to_Rad (2.0f * PI / FULL_RANGE)
#endif



typedef struct {
    // 电机测量数据指针s
    const motor_ecd_measure_t *motor_measure_ecd;
    
    // 反馈数据（从电机编码器计算得到）
    float relative_ecd;      // 相对角度（弧度）
    float absolute_ecd;      // 绝对角度（通过积分得到）
    float velocity;           // 速度（rad/s）
    
    // 设定值
    float angle_set;          // 角度目标
    float velocity_set;       // 速度目标

    // PID控制器
    PID_Regulator_t angle_pid; // 角度环PID
    PID_Regulator_t speed_pid; // 速度环PID
    
    // 校准参数
    uint16_t offset_ecd;      // 编码器零位
    
} Gimbal_Motor_t;
typedef struct {
    // 电机1 (ID1)
    Gimbal_Motor_t motor1;
    
    // 电机2 (ID2)  
    Gimbal_Motor_t motor2;
    
} Gimbal_Control_t;


extern Gimbal_Control_t gimbal_control;
void Gimbal_Init(Gimbal_Control_t *gimbal_init);
void Gimbal_Feedback_Update(Gimbal_Control_t *gimbal_feedback);
void Motor1_Position_Control(float target_angle);
void Motor2_Position_Control(float target_angle);

#endif
