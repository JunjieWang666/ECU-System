
#include "gd32f10x.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"  
#include "gd32f10x_gpio.h"
#include "uart.h"
#include "can.h"
#include "Ultrasonic.h"
#include "dht11.h"
#include "OLED.h"
#include "pwm.h"
volatile uint8_t wjj = 0; 

static can_msg_t can_msg_buf; //CAN 发送消息静态结构体
static can_msg_t* can_msg = &can_msg_buf;

static DHT11_Data_t dht11_data_buf; // 静态结构体（全局/静态局部，内存持久有效）
static DHT11_Data_t* dht11_data = &dht11_data_buf; // 指针指向该静态结构体

void delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for(i = 0; i < ms; i++)        // 毫秒循环
        for(j = 0; j < 27000; j++); // 108M主频下 = 1ms（不用改）
}
int main(void)
{
	
    // 初始化系统时钟（GD32标准初始化，FreeRTOS依赖正确的系统时钟）
		//rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);//AHB主频是1分频
    SystemInit();
		systick_config();
		UART0_Init();
		//CAN_Init();
		//Ultrasonic_Init();

		//OLED屏幕初始化
		MyI2C_Init();
		OLED_Init();
		OLED_Clear();

		//PWM初始化 PA2输出
		PWM_Init();
		//PWM_SetCompare(50); // 设置占空比为50%

		//rtos_task_init();
  	  	// 启动FreeRTOS调度器（开始任务调度，从此main函数不再执行后续代码）
  		 // vTaskStartScheduler();
    // 如果调度器启动失败（比如栈不足），会走到这里，卡死
		 OLED_ShowChar(0,0,'a',8);
		OLED_ShowString(2,1,"wjj666",8);
    while(1){
			//CAN发报文测试
			/*
			// 采集温湿度
			float temp = 25.5;
			float humi = 60.3;

			// 放大10倍
			int16_t temp_int = temp * 10; // 255
			int16_t humi_int = humi * 10; // 603

			// 拆分
			can_msg->data[0] = (temp_int >> 8) & 0xFF;  // 0
			can_msg->data[1] = temp_int & 0xFF;         // 255
			can_msg->data[2] = (humi_int >> 8) & 0xFF;  // 2
			can_msg->data[3] = humi_int & 0xFF;         // 91
			can_msg->data[4] = (temp_int >> 8) & 0xFF;  // 0
			can_msg->data[5] = (temp_int >> 8) & 0xFF;  // 0
			can_msg->data[6] = (temp_int >> 8) & 0xFF;  // 0
			can_msg->data[7] = (temp_int >> 8) & 0xFF;  // 0
			
			can_msg->data_len = 8;
			can_msg->id =0x123;
					
			printf("send\r\n");
			
			can_send_msg(can_msg);
			*/
			//超声波测试
			/*
			float dis = Ultrasonic_GetDistance();
			printf("dis : %f\r\n",dis);
			if(dis <= 5){
					gpio_bit_set(ULTRA_Periph,GPIO_PIN_12);
			}
			else{
					gpio_bit_reset(ULTRA_Periph,GPIO_PIN_12);
			}
			*/
			/*
			printf("start\r\n");
			if(DHT11_Receive_And_Parse(dht11_data) == 1  ) 
			{
				printf("Temp: %.2f\r\n",dht11_data->temperature);
				printf("Humi: %.2f\r\n",dht11_data->humidity);
			
			}
			else{
					printf("error\r\n");
				
			}
			*/
			delay_ms(1000);
		
    }
}
