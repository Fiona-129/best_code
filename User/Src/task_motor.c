#include "task_motor.h"

Gimbal_Control_t gimbal_control;
float Motor_ecd_to_angle_Change(uint16_t ecd, uint16_t offset_ecd) 
{
    int32_t relative_ecd = ecd - offset_ecd;
    
    if (relative_ecd > HALF_RANGE) {
        relative_ecd -= FULL_RANGE;
    } else if (relative_ecd < -HALF_RANGE) {
        relative_ecd += FULL_RANGE;
    }
    
    return relative_ecd * Motor_Ecd_to_Rad;
}
// 返回在弧度单位下的，相对初始上电时，旋转的角度
void Gimbal_Init(Gimbal_Control_t *gimbal_init)
{
    // 直接指向CAN接收的电机数据
    gimbal_init->motor1.motor_measure_ecd = get_Can1_Motor1_ecd_Measure_Point();  // ID1
    gimbal_init->motor2.motor_measure_ecd = get_Can1_Motor2_ecd_Measure_Point();  // ID2
    
    // 电机1 PID初始化
    PID_Init(&gimbal_init->motor1.speed_pid, PID_POSITION, 10000, 5000, 10.0f, 0.5f, 0.1f);
    PID_Init(&gimbal_init->motor1.angle_pid, PID_POSITION, 500.0f, 200.0f, -5.0f, 0.1f, 1.2f);
    
    // 电机2 PID初始化  
    PID_Init(&gimbal_init->motor2.speed_pid, PID_POSITION, 10000, 5000, 10.0f, 0.5f, 0.1f);
    PID_Init(&gimbal_init->motor2.angle_pid, PID_POSITION, 500.0f, 200.0f, 15.0f, 0.1f, 1.2f);

}
// 只在初始化时被调用一次，motor_measure存储了motor_id1的内存地址，可持续访问；motor1.offset_ecd上电初始位置只被赋值一次
void Gimbal_Feedback_Update(Gimbal_Control_t *gimbal_feedback)
{
    if (gimbal_feedback == NULL) return;
    


    // 电机1数据更新
    gimbal_feedback->motor1.relative_ecd = gimbal_feedback->motor1.motor_measure_ecd->EcdPosition;
    
    gimbal_feedback->motor1.velocity = (gimbal_feedback->motor1.motor_measure_ecd->motor_measure.speed_rpm * 2 * PI) / 60.0f;
    
    // 电机2数据更新
    gimbal_feedback->motor2.relative_ecd = gimbal_feedback->motor2.motor_measure_ecd->EcdPosition;
    
    gimbal_feedback->motor2.velocity = (gimbal_feedback->motor2.motor_measure_ecd->motor_measure.speed_rpm * 2 * PI) / 60.0f;
    
}


// 电机1位置控制
void Motor1_Position_Control(float target_angle_rad)
{
    Gimbal_Control_t *gimbal = &gimbal_control;
    float target_ecd = target_angle_rad / Motor_Ecd_to_Rad;
    // 位置环计算
    PID_Calculate(&gimbal->motor1.angle_pid,
                  gimbal->motor1.motor_measure_ecd->EcdPosition,
                  target_ecd);
    
    // 限制位置环输出的最大速度（实现匀速）
    float limited_velocity = gimbal->motor1.angle_pid.out;
    // 速度环控制
    PID_Calculate(&gimbal->motor1.speed_pid,
                  gimbal->motor1.velocity,
                  limited_velocity);
    CAN1_CMD_ID1((int16_t)gimbal->motor1.speed_pid.out);
}

void Motor2_Position_Control(float target_angle_rad)
{
    Gimbal_Control_t *gimbal = &gimbal_control;
    float target_ecd = target_angle_rad / Motor_Ecd_to_Rad;
    // 位置环计算
    PID_Calculate(&gimbal->motor2.angle_pid,
                  gimbal->motor2.motor_measure_ecd->EcdPosition,
                  target_ecd);
    
    // 限制位置环输出的最大速度（实现匀速）
    float limited_velocity = gimbal->motor2.angle_pid.out;
    // 速度环控制
    PID_Calculate(&gimbal->motor2.speed_pid,
                  gimbal->motor2.velocity,
                  limited_velocity);
    CAN1_CMD_ID2((int16_t)gimbal->motor2.speed_pid.out);
}
