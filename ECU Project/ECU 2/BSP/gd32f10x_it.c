/*!
    \file    gd32f10x_it.c
    \brief   interrupt service routines

    \version 2026-02-12, V2.7.0, firmware for GD32F10x
*/

/*
    Copyright (c) 2026, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/
#include "gd32f10x_it.h"
#include "main.h"
#include "systick.h"
#include "FreeRTOS.h"
#include "can.h"
extern void xPortSysTickHandler( void );
/*!
    \brief      this function handles NMI exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void NMI_Handler(void)
{
    /* if NMI exception occurs, go to infinite loop */
    while(1){
    }
}

/*!
    \brief      this function handles HardFault exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void HardFault_Handler(void)
{
    /* if Hard Fault exception occurs, go to infinite loop */
    while(1){
    }
}

/*!
    \brief      this function handles MemManage exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void MemManage_Handler(void)
{
    /* if Memory Manage exception occurs, go to infinite loop */
    while(1){
    }
}

/*!
    \brief      this function handles BusFault exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void BusFault_Handler(void)
{
    /* if Bus Fault exception occurs, go to infinite loop */
    while(1){
    }
}

/*!
    \brief      this function handles UsageFault exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void UsageFault_Handler(void)
{
    /* if Usage Fault exception occurs, go to infinite loop */
    while(1){
    }
}

/*!
    \brief      this function handles SVC exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
/*
void SVC_Handler(void)
{
    
    while(1){
    }
}
*/
    can_receive_message_struct can_rx_struct1;
    can_struct_para_init(CAN_RX_MESSAGE_STRUCT, &can_rx_struct1);
    can_message_receive(CAN0, CAN_FIFO1, &can_rx_struct1);

    // 使用前清空共享结构体（由 can.c 中实现）
    CAN_Shared_Clear();

    // 拷贝接收的数据到共享结构体（限8字节）
    can_shared.rx_msg.id = can_rx_struct1.rx_sfid;
    can_shared.rx_msg.data_len = can_rx_struct1.rx_dlen;
    for (uint8_t i = 0; i < can_rx_struct1.rx_dlen && i < 8; i++) {
        can_shared.rx_msg.data[i] = can_rx_struct1.rx_data[i];
    }
    can_shared.flags |= CAN_FLAG_RECEIVED;

    // 释放 FIFO
    can_fifo_release(CAN0, CAN_FIFO1);

    // 从 ISR 释放信号量，通知任务处理（线程安全）
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (can_semaphore != NULL) {
        xSemaphoreGiveFromISR(can_semaphore, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }

    can_flag_clear(CAN0, CAN_FLAG_RFF1);
}

/*!
    \brief      this function handles PendSV exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
/*
void PendSV_Handler(void)
{
    
    while(1){
    }
}
*/
/*!
    \brief      this function handles SysTick exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void SysTick_Handler(void)
{
    //开启Freertos的系统节拍定时器中断，调用FreeRTOS的系统节拍处理函数
    xPortSysTickHandler();
    delay_decrement();
}
void CAN0_RX1_IRQHandler(void){
			
			can_receive_message_struct can_rx_struct1;
			can_struct_para_init(CAN_RX_MESSAGE_STRUCT,&can_rx_struct1);
			can_message_receive(CAN0,CAN_FIFO1,&can_rx_struct1);
			//printf("receive sfid:%d  ff:%d\r\n",can_rx_struct1.rx_sfid ,can_rx_struct1.rx_ff);
			can_fifo_release(CAN0, CAN_FIFO1);
			if(can_rx_struct1.rx_sfid == 0x321 && can_rx_struct1.rx_ff == CAN_FF_STANDARD)
			{
						
						wjj = 1;
						
			}
			can_fifo_release(CAN0,CAN_FIFO1);
			can_flag_clear(CAN0, CAN_FLAG_RFF1);
			

}