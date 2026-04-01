
#include "gd32f10x.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "FreeRTOS.h"
#include "gd32f10x_gpio.h"
#include "task.h"     
#include "can.h"
volatile uint8_t wjj = 0; 
static can_msg_t can_msg_buf; //CAN 发送消息静态结构体
static can_msg_t* can_msg = &can_msg_buf;
void delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for(i = 0; i < ms; i++)        // 毫秒循环
        for(j = 0; j < 27000; j++); // 108M主频下 = 1ms（不用改）
}
int main(void)
{
	
		 SCB->VTOR = 0x08002100; // 重映射中断向量表 
	
    // 初始化系统时钟（GD32标准初始化，FreeRTOS依赖正确的系统时钟）
	  rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);//AHB主频是1分频
    SystemInit();
		systick_config();
		CAN_Init();
		UART0_Init();
		//rtos_task_init();
		
    // 启动FreeRTOS调度器（开始任务调度，从此main函数不再执行后续代码）
    //vTaskStartScheduler();

    // 如果调度器启动失败（比如栈不足），会走到这里，卡死
    while(1){
			
	
			
			//can_send_msg(can_msg);
			
			if(wjj == 1){
					printf("yes\r\n");
				
			}
			else{
					printf("no\r\n");
			}
			/*
			printf("receive\r\n");
			printf("ID:%d\r\n",can_msg->id);
			printf("%d,%d,%d,%d\r\n",can_msg->data[0],can_msg->data[1],can_msg->data[2],can_msg->data[3]);
			*/
			delay_ms(1000);
    }
}
