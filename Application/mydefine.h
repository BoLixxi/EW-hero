#ifndef __MYDEFINE_H__
#define __MYDEFINE_H__

/* ========hal库生成头文件========== */
#include "main.h"
#include "gpio.h"
#include "can.h"
#include "usart.h"


/* ========标准库头文件========== */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

/* ========组件库components========== */
#include "pid.h"

/* ========驱动层头文件包含========== */
#include "drv_rc.h"
#include "drv_can.h"
//#include "drv_uart.h"
//#include "dm_motor_drv.h"
//#include "dm_motor_ctrl.h"
#include "drv_serial.h"
/* ========应用层头文件========== */
#include "app_chassis.h"
#include "app_gimbal.h"
#include "ins_task.h"
//#include "app_shoot.h"


/* =========全局变量========= */
//extern TIM_HandleTypeDef htim6;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern TIM_HandleTypeDef htim1;
extern uint8_t chassis_flag;

#endif

