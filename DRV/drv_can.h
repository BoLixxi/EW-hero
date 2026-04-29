#ifndef __DRV_CAN_H_
#define __DRV_CAN_H_

#include "mydefine.h"

#define chassis_can hcan1
#define gimbal_can hcan2

typedef struct
{
  uint16_t angle;                
  int16_t  speed;                
  int16_t  torque_current;       
  uint8_t  temp;                 
	uint16_t last_angle;          
	uint32_t flag;								 
	uint32_t pre_flag;	
}motor_measure_t;

extern motor_measure_t motor_Status[9];

typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,
	
    CAN_YAW_MOTOR_ID_MAX = 0x209,
//    CAN_YAW_MOTOR_ID_MIN = 0x206,	
    CAN_PIT_MOTOR_ID = 0x206,
	
   
//    CAN_TRIGGER_MOTOR_ID = 0x207,
    CAN_GIMBAL_ALL_ID = 0x2FE,
		
		CAN_3508_LUNCH_1 = 0X201,
		CAN_3508_LUNCH_2 = 0X202,
		CAN_3508_SUPPLY = 0X203,
		CAN_SHOOT_ALL_ID = 0X200,

} can_msg_id_e;

void CAN_Filter_Mask_Config_Improved(CAN_HandleTypeDef *hcan, uint32_t Base_ID, uint32_t Mask, uint32_t filterfifox);
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID,uint8_t *Data,uint8_t Length);
void can_init(CAN_HandleTypeDef *hcan);
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t rew, int16_t rev);
void CAN_cmd_shoot(int16_t shoot_1, int16_t shoot_2, int16_t supply);

#endif

