
#include "rtos.h"
#include "gd32f10x_gpio.h"
#include "can.h"
#include "uart.h"
#include "string.h"

static can_msg_t can_msg_buf; //CAN 发送消息静态结构体
static can_msg_t* can_msg = &can_msg_buf;

void rtos_task_init(void){
	
	
		 // 创建LED闪烁任务（优先级设为1，栈大小设为128）
    xTaskCreate(
        led_blink_task,   // 任务函数
        "LED_Blink",      // 任务名称（仅调试用）
        128,              // 任务栈大小（单位：字，GD32是32位，128字=512字节）
        NULL,             // 任务参数
        1,                // 任务优先级（数值越大优先级越高，不要超过configMAX_PRIORITIES）
        NULL              // 任务句柄（不需要则设为NULL）
    );
		
		xTaskCreate(
			can_receive_task,
			"CAN_Receive",
			128,
			NULL,
			2,
			NULL
		);
		
}


// LED闪烁任务函数（FreeRTOS中所有逻辑要放在任务里）
void led_blink_task(void *pvParameters)
{
    // 初始化GPIOA_PIN_1
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_1);

    // 任务死循环
    while(1){
        gpio_bit_set(GPIOA, GPIO_PIN_1);    // LED亮
        //vTaskDelay(1000);                   // FreeRTOS延时1000个tick（1秒，基于configTICK_RATE_HZ=1000）
        //gpio_bit_reset(GPIOA, GPIO_PIN_1);  // LED灭
        vTaskDelay(1000);                   // 延时1秒
    }
}
void can_receive_task(void *pvParameters){
			
			memset(&can_msg, 0, sizeof(can_msg)); 
	
			while(1){
			// 测试使用
			if(wjj == 1)
			{
					printf("yes\r\n");
			}
			else{
					printf("no\r\n");
			
			}
			//接收数据
			can_msg_receive(can_msg);
			/*
			printf("receive\r\n");
			printf("ID:%d\r\n",can_msg->id);
			printf("%d,%d,%d,%d\r\n",can_msg->data[0],can_msg->data[1],can_msg->data[2],can_msg->data[3]);
				*/
			// 拼接
			int16_t temp_h = (int16_t)can_msg->data[0];  // 高字节强转
			int16_t temp_l = (int16_t)can_msg->data[1];  // 低字节强转

			// 第二步：安全拼接
			int16_t temp_int = (temp_h << 8) | temp_l;
				
			//int16_t temp_int = (can_msg->data[0] << 8) | can_msg->data[1]; // 255
			int16_t humi_int = (can_msg->data[2] << 8) | can_msg->data[3]; // 603
			// 还原
			float real_temp = temp_int / 10.0f; // 25.5℃
			float real_humi = humi_int / 10.0f; // 60.3%RH
			
			    // 3. 修复：C语言无string，用char数组 + sprintf
				char temp_str[20];
				char humi_str[20];
				sprintf(temp_str, "%.1f", real_temp);
				sprintf(humi_str, "%.1f", real_humi);
	
				//usart_send_string_it(temp_str);
				//usart_send_string_it(humi_str);
				vTaskDelay(1000);
			}
			
			
}

	
