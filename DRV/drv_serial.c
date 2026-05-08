#include "drv_serial.h"

uint8_t Serial_RxData;		//定义串口接收的数据变量
uint8_t Serial_RxFlag;		//定义串口接收的标志位变量

// --- 新增的字符串接收缓冲区变量 ---
char Serial_RxPacket[100];  // 存放接收到的一串字符
uint8_t Serial_RxIndex = 0; // 字符存放索引
uint8_t Serial_RxCompleteFlag = 0; // 完整数据包接收完成标志位
/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	   HAL_UART_Transmit(&huart1, &Byte, 1, 100);
}

/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
	{
		Serial_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：次方函数（内部使用）
  * 返 回 值：返回值等于X的Y次方
  */
/**
  * 函    数：次方函数（内部使用）
  * 返 回 值：返回值等于 base 的 exp 次方
  */
uint32_t Serial_Pow(uint32_t base, uint32_t exp)
{
	uint32_t Result = 1;	//设置结果初值为1
	while (exp --)			//执行exp次
	{
		Result *= base;		//将base累乘到结果
	}
	return Result;
}

/**
  * 函    数：串口发送数字
  * 参    数：Number 要发送的数字，范围：0~4294967295
  * 参    数：Length 要发送数字的长度，范围：0~10
  * 返 回 值：无
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)		//根据数字长度遍历数字的每一位
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');	//依次调用Serial_SendByte发送每位数字
	}
}

/**
  * 函    数：使用printf需要重定向的底层函数
  * 参    数：保持原始格式即可，无需变动
  * 返 回 值：保持原始格式即可，无需变动
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);			//将printf的底层重定向到自己的发送字节函数
	return ch;
}

/**
  * 函    数：自己封装的prinf函数
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  */
void Serial_Printf(char *format, ...)
{
	char String[100];				//定义字符数组
	va_list arg;					//定义可变参数列表数据类型的变量arg
	va_start(arg, format);			//从format开始，接收参数列表到arg变量
	vsprintf(String, format, arg);	//使用vsprintf打印格式化字符串和参数列表到字符数组中
	va_end(arg);					//结束变量arg
	Serial_SendString(String);		//串口发送字符数组（字符串）
}

/**
  * 函    数：获取串口接收标志位
  * 参    数：无
  * 返 回 值：串口接收标志位，范围：0~1，接收到数据后，标志位置1，读取后标志位自动清零
  */
uint8_t Serial_GetRxFlag(void)
{
	if (Serial_RxFlag == 1)			//如果标志位为1
	{
		Serial_RxFlag = 0;
		return 1;					//则返回1，并自动清零标志位
	}
	return 0;						//如果标志位为0，则返回0
}

/**
  * 函    数：获取串口接收的数据
  * 参    数：无
  * 返 回 值：接收的数据，范围：0~255
  */
uint8_t Serial_GetRxData(void)
{
	return Serial_RxData;			//返回接收的数据变量
}

/**
  * 函    数：串口中断回调函数 (HAL库自动调用)
  * 功能说明：将接收到的单字节拼接成完整的字符串，以 '\n' 结尾
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1) // 假设你使用的是 USART1
	{
		if (Serial_RxCompleteFlag == 0) // 如果上一包数据已经被处理完了
		{
			// 如果收到回车 '\r' 或换行 '\n'，说明一句话说完了
			if (Serial_RxData == '\n' || Serial_RxData == '\r') 
			{
				Serial_RxPacket[Serial_RxIndex] = '\0'; // 加上字符串结束符
				Serial_RxCompleteFlag = 1;              // 标记接收完成
				Serial_RxIndex = 0;                     // 索引清零，准备收下一句
			}
			else
			{
				Serial_RxPacket[Serial_RxIndex] = Serial_RxData; // 存入字符
				Serial_RxIndex++;
				if (Serial_RxIndex >= 100) Serial_RxIndex = 0;   // 防止数组越界溢出
			}
		}
		// 重新开启中断接收（这句非常重要，不加只能收一次）
		HAL_UART_Receive_IT(&huart1, &Serial_RxData, 1);
	}
}

/**
  * 函    数：解析上位机发送的指令
  * 功能说明：配合上位机软件，发送 "kp=1.5\n" 即可修改变量
  */
void Serial_ParseCommand(void)
{
	if (Serial_RxCompleteFlag == 1) // 如果收到了一句完整的话
	{
		float temp_val = 0;

		// 格式1：判断是否收到 "kp=数字" 格式的指令
		if (sscanf(Serial_RxPacket, "kp=%f", &temp_val) == 1)
		{
			gimbal.pid_yaw_speed.kp = temp_val; // 把解析出来的数字赋给你的底层变量
			Serial_Printf("Success! Kp is set to: %.3f\r\n", pid_params_yaw.kp);
		}
		// 格式2：判断是否收到 "ki=数字" 格式的指令
		else if (sscanf(Serial_RxPacket, "ki=%f", &temp_val) == 1)
		{
			gimbal.pid_yaw_speed.ki = temp_val;
			Serial_Printf("Success! Ki is set to: %.3f\r\n", pid_params_yaw.ki);
		}
		// 可以无限往下加 else if 来匹配更多的参数名称...
		else if (sscanf(Serial_RxPacket, "kd=%f", &temp_val) == 1)
		{
			gimbal.pid_yaw_speed.kd = temp_val;
			Serial_Printf("Success! Kd is set to: %.3f\r\n", pid_params_yaw.kd);
		}
			else if (sscanf(Serial_RxPacket, "angel_kp=%f", &temp_val) == 1)
		{
			gimbal.pid_yaw_angle.kp = temp_val;
			Serial_Printf("Success! angel_Kp is set to: %.3f\r\n", pid_params_yaw.kd);
		}
		else if (sscanf(Serial_RxPacket, "angel_kd=%f", &temp_val) == 1)
		{
			gimbal.pid_yaw_angle.kd = temp_val;
			Serial_Printf("Success! angel_Kd is set to: %.3f\r\n", pid_params_yaw.kd);
		}
		else 
		{
			Serial_Printf("Unknown Command: %s\r\n", Serial_RxPacket);
		}

		// 处理完毕后，必须清零标志位，允许串口接收下一句指令
		Serial_RxCompleteFlag = 0; 
	}
}