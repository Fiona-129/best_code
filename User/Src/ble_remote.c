#include "ble_remote.h"
#include <math.h>
remote_t remote;


uint8_t uart_to_remote(uint8_t *buff)
{
	if(buff[0]!=BLE_REMOTE_HEAD||buff[BLE_REMOTE_LENGTH-1]!=BLE_REMOTE_TAIL)
	{
		return REMOTE_ERROR;
	}
	if(uart_to_rocker(&buff[1],&(remote.rocker[0]))==REMOTE_ERROR||uart_to_rocker(&buff[5],&(remote.rocker[1])))
	{
		return REMOTE_ERROR;
	}
	remote.Button[0]=(buff[9]&0x80)>>7;
	remote.Button[1]=(buff[9]&0x40)>>6;
	remote.Button[2]=(buff[9]&0x20)>>5;
	remote.Button[3]=(buff[9]&0x10)>>4;
	remote.Switch[0]=(buff[9]&0x08)>>3;
	remote.Switch[1]=(buff[9]&0x04)>>2;
	remote.Switch[2]=(buff[9]&0x02)>>1;
	remote.Switch[3]=buff[9]&0x01;
	return REMOTE_OK;
}
float degree_to_rad(int16_t degree)
{
	return PI*degree/180;
}

uint8_t uart_to_rocker(uint8_t *buff, rocker_t *rocker)
{
	rocker->angle=(uint16_t)buff[3]<<8|buff[2];
	rocker->distance=(uint16_t)buff[1]<<8|buff[0];
	if(rocker->distance<ROCKER_DISTANCE_MIN||rocker->distance>ROCKER_DISTANCE_MAX)
	{
		return REMOTE_ERROR;
	}
	else if(rocker->distance==ROCKER_DISTANCE_MIN)
	{
		if(rocker->angle==-1)
		{
			rocker->angle=0;
			rocker->x_position=rocker->y_position=0;
			return REMOTE_OK;
		}
		else
		{
			return REMOTE_ERROR;
		}
	}
	else if(rocker->angle<ROCKER_DISTANCE_MIN||rocker->angle>ROCKER_DISTANCE_MAX)
	{
		return REMOTE_ERROR;
	}
	float rad = degree_to_rad(rocker->angle);
	rocker->x_position=(float)rocker->distance*cos(rad);
	rocker->y_position=(float)rocker->distance*sin(rad);
	return REMOTE_OK;	
}

const remote_t *get_remote_control_point(void)
{
	return &remote;
}

void Bluetooth_Motor_Control(void)
{
    uint8_t uart_buffer[BLE_REMOTE_LENGTH];
    
    // 1. 从串口接收蓝牙数据
    if(HAL_UART_Receive(&huart1, uart_buffer, BLE_REMOTE_LENGTH, 10) == HAL_OK)
    {
        // 2. 解析蓝牙数据是否正确
        if(uart_to_remote(uart_buffer) == REMOTE_OK)
        {
            // 3. 获取解析后的遥控器数据
            const remote_t *remote_data = get_remote_control_point();
            
            // 4. 根据摇杆控制电机位置
            control_motor_position_by_rocker(remote_data);
        }
    }
}

// 摇杆控制电机位置
void control_motor_position_by_rocker(const remote_t *remote)
{
    // 左摇杆控制电机1（Y轴）
    if(remote->rocker[0].distance > 50)  // 设置死区，避免微小抖动
    {
        // 将摇杆Y轴位置映射到角度范围 (-π 到 +π)
        motor1_target_angle = map_rocker_to_angle(remote->rocker[0].y_position);
    }
    
    // 右摇杆控制电机2（X轴）
    if(remote->rocker[1].distance > 50)
    {
        motor2_target_angle = map_rocker_to_angle(remote->rocker[1].x_position);
    }
    
    // 按钮控制：预设位置
    if(remote->Button[0])  // 按钮1：回到零位
    {
        motor1_target_angle = 0.0f;
        motor2_target_angle = 0.0f;
    }
    if(remote->Button[1])  // 按钮2：预设位置1
    {
        motor1_target_angle = PI/4;   // 45度
        motor2_target_angle = -PI/4;  // -45度
    }
    if(remote->Button[2])  // 按钮3：预设位置2
    {
        motor1_target_angle = PI/2;   // 90度
        motor2_target_angle = -PI/2;  // -90度
    }
}

// 摇杆位置映射到角度
float map_rocker_to_angle(float rocker_position)
{
    // 将摇杆位置(-500~500)映射到角度范围(-π~π)
    return (rocker_position / ROCKER_DISTANCE_MAX) * PI;
}