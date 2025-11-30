#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "can.h"


#define FULLECD 				8192
#define ECDDVALE_MAX 			FULLECD/2					//在1000Hz的采样频率下 转角度不可能超过0.5圈
#define ROLLINGDIRECTION		CLOCKWISE

enum eDIRECTION {ANTICLOCKWISE = +1,CLOCKWISE = -1};


/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN1_MOTOR_ID2 = 0x206,
    CAN1_MOTOR_ID1 = 0x205,
    
} can_msg_id_e;


//rm电机统一数据结构体
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
} motor_measure_t;

typedef struct
{
	
	motor_measure_t motor_measure;
	int64_t EcdPosition;
	
}motor_ecd_measure_t;

static uint8_t aData[8];

extern CAN_RxHeaderTypeDef  Rx1Message;
extern CAN_TxHeaderTypeDef  Tx1Message;

extern motor_ecd_measure_t motor_ecd_id1,motor_ecd_id2;

void CAN1_Init(void);
void get_motor_measure(motor_ecd_measure_t *motor,uint8_t aData[]);
void CAN1_Getdata(CAN_RxHeaderTypeDef *pHeader,uint8_t aData[]);

//通过指针方式获取原始数据
const extern motor_ecd_measure_t *get_Can1_Motor1_ecd_Measure_Point(void);
const  motor_ecd_measure_t *get_Can1_Motor2_ecd_Measure_Point(void);

extern void CAN1_CMD_ID1(int16_t yaw);
extern void CAN1_CMD_ID2(int16_t pitch);

#endif

