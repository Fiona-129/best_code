#include "can_receive.h"
//#include "detect_task.h"
#include "string.h"
//声明电机变量
static motor_measure_t motor_id1,motor_id2;
// 声明结构体类型变量，储存反馈数据

motor_ecd_measure_t motor_ecd_id1,motor_ecd_id2;

CAN_RxHeaderTypeDef  Rx1Message;
CAN_TxHeaderTypeDef  Tx1Message;


uint32_t pTxMailbox;

void CAN1_Init()						
{
	CAN_FilterTypeDef canfilter;

	canfilter.FilterMode = CAN_FILTERMODE_IDMASK;
	canfilter.FilterScale = CAN_FILTERSCALE_32BIT;
	
	//filtrate any ID you want here
	canfilter.FilterIdHigh = 0x0000;
	canfilter.FilterIdLow = 0x0000;
	canfilter.FilterMaskIdHigh = 0x0000;
	canfilter.FilterMaskIdLow = 0x0000;
  
	canfilter.FilterFIFOAssignment = CAN_FilterFIFO0;
	canfilter.FilterActivation = ENABLE;
	canfilter.SlaveStartFilterBank = 14;
	//use different filter for can1&can2
	canfilter.FilterBank=0;

	HAL_CAN_ConfigFilter(&hcan1,&canfilter);
	
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);

	HAL_CAN_Start(&hcan1);
}


//返回motor_id1电机变量地址，通过指针方式获得原始数据
const motor_ecd_measure_t *get_Can1_Motor1_ecd_Measure_Point(void)
{
    return &motor_ecd_id1;
}
//返回pitch电机变量地址，通过指针方式获得原始数据
const motor_ecd_measure_t *get_Can1_Motor2_ecd_Measure_Point(void)
{
    return &motor_ecd_id2;
}

static void ecd_value_calculate(motor_ecd_measure_t *motor)
{
	int16_t Ecd_Dvalue = motor->motor_measure.ecd - motor->motor_measure.last_ecd;
	
	if (Ecd_Dvalue > ECDDVALE_MAX)
	{
		Ecd_Dvalue = -FULLECD + Ecd_Dvalue;
	}
	else if (Ecd_Dvalue < -ECDDVALE_MAX)
	{
		Ecd_Dvalue = Ecd_Dvalue + FULLECD; 
	}
	
	motor->EcdPosition += ROLLINGDIRECTION * Ecd_Dvalue;
	
	if (motor->EcdPosition >= 0x7FFFFFFFFFF00000) 
	{
		motor->EcdPosition -= 0x7FFFFFFFFFF00000;
	}
	else if (motor->EcdPosition <= -0x7FFFFFFFFFF00000)
	{
		motor->EcdPosition -= 0x7FFFFFFFFFF00000;
	}
}


//统一处理can中断函数，解包
void CAN1_Getdata(CAN_RxHeaderTypeDef *pHeader,uint8_t aData[])
{
	switch (pHeader->StdId)
	{
		case CAN1_MOTOR_ID1:
		{
			//处理云台电机数据		
			get_motor_measure(&motor_ecd_id1, aData);
			ecd_value_calculate(&motor_ecd_id1);
			
		}break;
		case CAN1_MOTOR_ID2:
		{
			//处理云台电机数据		
			get_motor_measure(&motor_ecd_id2, aData);
			ecd_value_calculate(&motor_ecd_id2);
			
		}break;
		
	}
}

// 解包反馈数据
void get_motor_measure(motor_ecd_measure_t *motor,uint8_t aData[])
{
	motor->motor_measure.last_ecd = motor->motor_measure.ecd;
	motor->motor_measure.ecd = aData[0]<<8|aData[1];
	motor->motor_measure.speed_rpm = aData[2]<<8|aData[3];
	motor->motor_measure.given_current = aData[4]<<8|aData[5];
	motor->motor_measure.temperate = aData[6];	
}


void CAN1_CMD_ID1(int16_t yaw)
{
	static uint8_t TxData[8];
	Tx1Message.StdId = 0x1ff;
	Tx1Message.IDE = CAN_ID_STD;
	Tx1Message.RTR = CAN_RTR_DATA;
	Tx1Message.DLC = 0x08;
	
	TxData[0] = yaw >> 8;
	TxData[1] = yaw;

	HAL_CAN_AddTxMessage(&hcan1, &Tx1Message,  TxData, &pTxMailbox);
}

void CAN1_CMD_ID2(int16_t pitch)
{
	static uint8_t TxData[8];
	Tx1Message.StdId = 0x1ff;
	Tx1Message.IDE = CAN_ID_STD;
	Tx1Message.RTR = CAN_RTR_DATA;
	Tx1Message.DLC = 0x08;
	
	TxData[2] = pitch >> 8;
	TxData[3] = pitch;


	HAL_CAN_AddTxMessage(&hcan1, &Tx1Message,  TxData, &pTxMailbox);
}


