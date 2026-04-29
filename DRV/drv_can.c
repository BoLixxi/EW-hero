#include "drv_can.h"

motor_measure_t motor_Status[9];//0-3 底盘电机 4 yaw 5 pitch 6-7 3508发射摩擦轮
uint8_t rx_buf[8];
//uint16_t test;
/* 解析电机传回来的数据宏 */
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_angle = (ptr)->angle;                               \
        (ptr)->angle = (uint16_t)((data)[0] << 8 | (data)[1]);          \
        (ptr)->speed = (uint16_t)((data)[2] << 8 | (data)[3]);          \
        (ptr)->torque_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
        (ptr)->temp = (data)[6];                                        \
    }
	
		
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];					
    
    // ================= CAN1 专区 (下半身 5个电机) =================
    if(hcan->Instance == CAN1)		
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
        switch (rx_header.StdId)
        {
            case CAN_3508_M1_ID:
            case CAN_3508_M2_ID:
            case CAN_3508_M3_ID:
            case CAN_3508_M4_ID:
            {           
                uint8_t index = rx_header.StdId - CAN_3508_M1_ID; // 存入 [0]~[3]
                get_motor_measure(&motor_Status[index], rx_data);
                motor_Status[index].flag++;
                break;
            }
            case CAN_YAW_MOTOR_ID_MAX: // 大 Yaw
            {	
                get_motor_measure(&motor_Status[4], rx_data); // 存入 [4]
                motor_Status[4].flag++;
                break;
            }
        }
        __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
    
    // ================= CAN2 专区 (上半身云台 2个电机) =================
    else if(hcan->Instance == CAN2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
        switch (rx_header.StdId)
        {
//            case CAN_YAW_MOTOR_ID_MIN: // 小 Yaw
//            {
//                get_motor_measure(&motor_Status[5], rx_data); // 存入 [5]
//                motor_Status[5].flag++;
//                break;
//            }
            case CAN_PIT_MOTOR_ID: // Pitch
            {
                get_motor_measure(&motor_Status[5], rx_data); // 存入 [6]
                motor_Status[5].flag++;
                break;
            }
        }
        __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];					
    
    // 由于只有 CAN2 的发射机构被导向了 FIFO1，直接处理即可
    if(hcan->Instance == CAN2)		
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data);
        
        switch (rx_header.StdId)
        {
            case CAN_3508_LUNCH_1:
            case CAN_3508_LUNCH_2:
            case CAN_3508_SUPPLY:
            {
                // 计算索引：0x201对应[7], 0x202对应[8], 0x203对应[9]
                uint8_t index = (rx_header.StdId - CAN_3508_LUNCH_1) + 6; 
                get_motor_measure(&motor_Status[index], rx_data);
                motor_Status[index].flag++;
                break;
            }
        }
        __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
    }	
}

/**
 * @brief 配置CAN的过滤器 掩码模式
 *
 * @param hcan CAN编号
 * @param Base_ID 基础ID
 * @param Mask 掩码 
 * @param filterfifox fifo0或者fifo1 fifo队列
 * @param ID CAN ID
 */
void CAN_Filter_Mask_Config_Improved(CAN_HandleTypeDef *hcan, uint32_t Base_ID, uint32_t Mask, uint32_t filterfifox)
{
    CAN_FilterTypeDef CAN_Filter_Init = {0};
    
    // 32位模式下，标准帧ID和掩码必须放在高16位寄存器，并左移5位
    CAN_Filter_Init.FilterIdHigh = Base_ID << 5;
    CAN_Filter_Init.FilterIdLow = 0x0000;          // 低16位通常用来放扩展帧ID或IDE/RTR位，标准帧填0即可
    
    CAN_Filter_Init.FilterMaskIdHigh = Mask << 5;
    CAN_Filter_Init.FilterMaskIdLow = 0x0000;
    
    // 根据CAN实例选择滤波器组 (CAN1: 0~13, CAN2: 14~27)
    if(hcan->Instance == CAN1) {
        CAN_Filter_Init.FilterBank = 0;  
    } else if(hcan->Instance == CAN2) {
        CAN_Filter_Init.FilterBank = 14; 
    }
    
    CAN_Filter_Init.SlaveStartFilterBank = 14;
    CAN_Filter_Init.FilterFIFOAssignment = filterfifox; // CAN_RX_FIFO0 或 CAN_RX_FIFO1
    CAN_Filter_Init.FilterActivation = ENABLE;
    CAN_Filter_Init.FilterMode = CAN_FILTERMODE_IDMASK; // 掩码模式
    CAN_Filter_Init.FilterScale = CAN_FILTERSCALE_32BIT;// 32位宽
    
    HAL_CAN_ConfigFilter(hcan, &CAN_Filter_Init);
}

/**
 * @brief 配置CAN的过滤器 列表模式
 *
 * @param hcan CAN编号
 * @param ID1 ID2 ID3 ID4 电机ID
 * @param filterx 过滤器编号
 * @param filterfifox fifo0或者fifo1 fifo队列
 * @param ID CAN ID
 */
void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan,uint32_t ID1,uint32_t ID2,uint32_t ID3,uint32_t ID4,uint8_t filterx,uint8_t filterfifox)
{
	 CAN_FilterTypeDef CAN_Filter_Init;

    CAN_Filter_Init.FilterIdHigh      = ID1<<5;
    CAN_Filter_Init.FilterIdLow       = ID2<<5;
    CAN_Filter_Init.FilterMaskIdHigh  = ID3<<5;
    CAN_Filter_Init.FilterMaskIdLow   = ID4<<5;
	
      	
    CAN_Filter_Init.SlaveStartFilterBank = 14;	  
   
    CAN_Filter_Init.FilterBank =  filterx ;

    CAN_Filter_Init.FilterFIFOAssignment = filterfifox;
   
    CAN_Filter_Init.FilterActivation = ENABLE; 

    CAN_Filter_Init.FilterMode = CAN_FILTERMODE_IDLIST;

    CAN_Filter_Init.FilterScale = CAN_FILTERSCALE_16BIT;
   			
    HAL_CAN_ConfigFilter(hcan, &CAN_Filter_Init);
}


void can_init(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_Start(hcan);
    
    // 把两个邮箱的中断都打开
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
    
    if(hcan == &hcan1)
    {		
        // 【CAN1 下半身 (4底盘 + 大Yaw)】：总线纯净，不需要分邮箱
        // 0x200~0x207 全部放行进 FIFO0 即可
        CAN_Filter_Mask_Config_Improved(hcan, 0x200, 0x7F0, CAN_FILTER_FIFO0);
    }
    else if(hcan == &hcan2)
    {		
        // 【CAN2 上半身 (云台 + 发射)】：必须动用列表模式精准分发！
        
        // 1. 云台电机 (小Yaw 0x206, Pitch 0x207) -> 进 FIFO0
        // 占用第 14 号过滤器。不够4个参数就拿 CAN_PIT_MOTOR_ID 填满
        CAN_Filter_Mask_Config(hcan,CAN_PIT_MOTOR_ID, CAN_PIT_MOTOR_ID, CAN_PIT_MOTOR_ID, CAN_PIT_MOTOR_ID, 14, CAN_FILTER_FIFO0);
        
        // 2. 发射机构 (摩擦轮 0x201, 0x202, 拨弹 0x203) -> 进 FIFO1
        // 占用第 15 号过滤器 (绝对不能也是14！)。不够的用 CAN_3508_SUPPLY 填满
        CAN_Filter_Mask_Config(hcan, CAN_3508_LUNCH_1, CAN_3508_LUNCH_2, CAN_3508_SUPPLY, CAN_3508_SUPPLY, 15, CAN_FILTER_FIFO1);
    }
}


static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];

static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];

void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;

    HAL_CAN_AddTxMessage(&chassis_can, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t rew, int16_t rev)
{
    uint32_t send_mail_box;
    CAN_TxHeaderTypeDef gimbal_tx_message;
    uint8_t gimbal_can_send_data[8];

    // 1. 配置“寄件信封”
    gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;  // 使用 0x1FE（电流控制模式）
    gimbal_tx_message.IDE = CAN_ID_STD;           // 标准帧
    gimbal_tx_message.RTR = CAN_RTR_DATA;         // 数据帧
    gimbal_tx_message.DLC = 0x08;                 // 严格定死为 8 个字节

    // 2. 塞入控制数据（将 16 位的电流拆成高低 8 位发出去）
    
    // 对应拨码 ID=1，接收反馈 ID 为 0x205 的电机（大 Yaw）
    gimbal_can_send_data[0] = yaw >> 8;
    gimbal_can_send_data[1] = yaw;
    
    // 对应拨码 ID=2，接收反馈 ID 为 0x206 的电机（小 Yaw）
    gimbal_can_send_data[2] = pitch >> 8;
    gimbal_can_send_data[3] = pitch;
    
    // 对应拨码 ID=3，接收反馈 ID 为 0x207 的电机（Pitch）
    gimbal_can_send_data[4] = rew >> 8;
    gimbal_can_send_data[5] = rew;
    
    // 对应拨码 ID=4，目前你没有第4个电机，直接把 rev 填入或直接写 0
    gimbal_can_send_data[6] = rev >> 8;
    gimbal_can_send_data[7] = rev;

    // 3. 扔进 CAN2 的硬件发送邮箱
    // 注意：这里必须传 &gimbal_can (即 &hcan2)，千万别传错发到底盘去了
    HAL_CAN_AddTxMessage(&chassis_can, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}


