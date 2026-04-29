#include "drv_rc.h"

RC_ctrl_t rc_ctrl;

uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

void RC_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num) 
{ 
 //enable the DMA transfer for the receiver request 
 //使能 DMA 串口接收 
   SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR); 
 
 //enalbe idle interrupt 
 //使能空闲中断 
   __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE); 
 
 //disable DMA 
 //失效 DMA 
   __HAL_DMA_DISABLE(&hdma_usart3_rx); 
   while(hdma_usart3_rx.Instance->CR & DMA_SxCR_EN) 
   { 
   __HAL_DMA_DISABLE(&hdma_usart3_rx); 
   }  
 
   hdma_usart3_rx.Instance->PAR = (uint32_t) & (USART3->DR); 
 //memory buffer 1 
 //内存缓冲区 1 
   hdma_usart3_rx.Instance->M0AR = (uint32_t)(rx1_buf); 
 //memory buffer 2 
 //内存缓冲区 2 
   hdma_usart3_rx.Instance->M1AR = (uint32_t)(rx2_buf); 
 //data length 
 //数据长度 
   hdma_usart3_rx.Instance->NDTR = dma_buf_num; 
 //enable double memory buffer 
 //使能双缓冲区 
  SET_BIT(hdma_usart3_rx.Instance->CR, DMA_SxCR_DBM); 
 
 //enable DMA 
 //使能 DMA 
   __HAL_DMA_ENABLE(&hdma_usart3_rx); 
 
}  
 
/* 遥控器数据解析函数 */
void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          //!< Channel 2
                         (sbus_buf[4] << 10)) &0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;                       //!< Switch right
    rc_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
    rc_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    rc_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
    rc_ctrl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left Is Press ?
    rc_ctrl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press ?
    rc_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 //NULL
	
    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;

}

