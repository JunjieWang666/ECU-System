
#include "rtos.h"
#include "gd32f10x_gpio.h"
#include "dht11.h"
#include "can.h"
#include "Ultrasonic.h"
#include <string.h>
static DHT11_Data_t dht11_data_buf; // 静态结构体（全局/静态局部，内存持久有效）
static DHT11_Data_t* dht11_data = &dht11_data_buf; // 指针指向该静态结构体

static can_msg_t can_msg_buf; //CAN 发送消息静态结构体
static can_msg_t* can_msg = &can_msg_buf;

/*
CAN报文接收规定 ： ID = 0x001 测算距离报文 data[0]~data[3]距离值（单位：mm，4字节浮点数）
ID = 0x002 温湿度报文 data[0]为温度整数部分，data[1]为温度小数部分*100，data[2]为湿度整数部分，data[3]为湿度小数部分*100
*/


void rtos_task_init(void){
	
	
	// 创建等待信号量操作任务（优先级设为1，栈大小设为128）
    xTaskCreate(
        Semaphore_wait_task,   // 任务函数
        "Semaphore_Wait",      // 任务名称（仅调试用）
        128,              // 任务栈大小（单位：字，GD32是32位，128字=512字节）
        NULL,             // 任务参数
        1,                // 任务优先级（数值越大优先级越高，不要超过configMAX_PRIORITIES）
        NULL              // 任务句柄（不需要则设为NULL）
    );
		
	xTaskCreate(	
		dht11_send_task,
		"DHT11_SEND",
		128,
		NULL,
		3,
		NULL
		);
	
	xTaskCreate(	
		ultra_send_task,
		"ULTRA_SEND",
		128,
		NULL,
		2,
		NULL
	);
	
		
}



void Semaphore_wait_task(void *pvParameters)
{

	// 任务死循环：等待CAN中断释放的信号量并调用占位处理函数
	for(;;){
		if(can_semaphore != NULL){
			if(xSemaphoreTake(can_semaphore, portMAX_DELAY) == pdTRUE){
				// 收到ISR通知，处理接收到的CAN报文（处理函数留空）
				void Received_Message_Handler(can_msg_t* msg);
				Received_Message_Handler(&can_shared.rx_msg);
				// 使用完成后清空共享结构，避免重复处理
				CAN_Shared_Clear();
			}
		} else {
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
	}
}
//超声波测距 发送CAN距离报文 
// 超声波测距 发送CAN距离报文
void ultra_send_task(void *pvParameters){

	for(;;){
		float distance_cm = Ultrasonic_GetDistance();
		float distance_mm = distance_cm * 10.0f; // Ultrasonic 返回单位为 cm，转换为 mm

		// 存入共享结构体
		can_shared.distance_mm = distance_mm;
		can_shared.flags |= CAN_FLAG_DISTANCE;

		// 打包为 4 字节浮点（data[0]~data[3]）
		can_shared.tx_msg.id = CAN_ID_DISTANCE;
		can_shared.tx_msg.data_len = 4;
		memcpy(can_shared.tx_msg.data, &distance_mm, sizeof(float));

		// 发送CAN报文
		can_send_msg(&can_shared.tx_msg);

		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}

	
void dht11_send_task(void *pvParameters){

	DHT11_Data_t local;
	for(;;){
		if(DHT11_Receive_And_Parse(&local) == 1){
			// 存入共享结构体
			can_shared.dht11 = local;
			can_shared.dht11.is_valid = 1;
			can_shared.flags |= CAN_FLAG_DHT11;

			// 按约定打包：data[0]=温度整数, data[1]=温度小数*100, data[2]=湿度整数, data[3]=湿度小数*100
			can_shared.tx_msg.id = CAN_ID_DHT11;
			can_shared.tx_msg.data_len = 4;
			int16_t t_whole = (int16_t)local.temperature;
			int16_t t_frac = (int16_t)((local.temperature - t_whole) * 100);
			int16_t h_whole = (int16_t)local.humidity;
			int16_t h_frac = (int16_t)((local.humidity - h_whole) * 100);

			can_shared.tx_msg.data[0] = (uint8_t)(t_whole & 0xFF);
			can_shared.tx_msg.data[1] = (uint8_t)(t_frac & 0xFF);
			can_shared.tx_msg.data[2] = (uint8_t)(h_whole & 0xFF);
			can_shared.tx_msg.data[3] = (uint8_t)(h_frac & 0xFF);

			// 发送CAN报文
			can_send_msg(&can_shared.tx_msg);
		}

		vTaskDelay(pdMS_TO_TICKS(1000));
	}

}

// 接收到CAN报文后的处理占位函数，由用户实现具体逻辑
void Received_Message_Handler(can_msg_t* msg)
{
	(void)msg; // 占位：暂不处理，用户可在此添加逻辑
}

