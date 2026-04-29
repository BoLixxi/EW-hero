#ifndef __DRV_SERIAL_H_
#define __DRV_SERIAL_H_

#include "mydefine.h"
extern char Serial_RxPacket[];
extern uint8_t Serial_RxCompleteFlag;
void Serial_ParseCommand(void);
void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);
uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);
uint32_t Serial_Pow(uint32_t base, uint32_t exp);
extern uint8_t Serial_RxData;		

#endif

