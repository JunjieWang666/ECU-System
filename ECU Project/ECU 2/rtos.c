
#include "rtos.h"
#include "gd32f10x_gpio.h"
#include "gd32f10x_rcu.h"
#include "dht11.h"
#include "can.h"
#include "Ultrasonic.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "pwm.h"

static DHT11_Data_t dht11_data_buf; // 静态结构体（全局/静态局部，内存持久有效）
static DHT11_Data_t* dht11_data = &dht11_data_buf; // 指针指向该静态结构体

static can_msg_t can_msg_buf; //CAN 发送消息静态结构体
static can_msg_t* can_msg = &can_msg_buf;

// 系统状态：0=安全，1=靠近，2=危险（由 CAN 报文 data[0] 指定）
static volatile uint8_t system_status = 0;

// 状态控制任务与初始化
static void status_gpio_init(void);

/*
CAN报文发送规定 ： ID = 0x001 测算距离报文 data[0]~data[3]距离值（单位：mm，4字节浮点数）
ID = 0x002 温湿度报文 data[0]为温度整数部分，data[1]为温度小数部分*100，data[2]为湿度整数部分，data[3]为湿度小数部分*100
ID = 0x003 ECU1发送过来的ECU2需要进入的状态，data[0]为需要进入的状态模式 （0=安全模式，1=警告模式，2=危险模式）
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

	// 初始化状态 GPIO（PB12/PB13/PB14 LED，PB15 蜂鸣器；PA8 用于 PWM 舵机）
	status_gpio_init();

}



void Semaphore_wait_task(void *pvParameters)
{
	const TickType_t loop_ticks = pdMS_TO_TICKS(20);
	const uint32_t loop_ms = 20;  //循环周期（ms），用于定时执行控制逻辑和更新 LED/蜂鸣器状态
	const uint8_t seq_targets[] = {0, 45, 90};
	uint8_t seq_idx = 0;// 舵机状态序列索引
	uint8_t cur_angle = 0; // 当前舵机角度（0..180）
	uint8_t last_state = 0xFF;

	uint32_t led_elapsed = 0;
	uint32_t buzzer_elapsed = 0;

	for(;;){
		/* 等待 CAN 信号量（最多等待 loop_ms），以便定期执行控制逻辑 */
		if(can_semaphore != NULL){
			if(xSemaphoreTake(can_semaphore, loop_ticks) == pdTRUE){
				/* 处理接收到的 CAN 报文（约定 ID 0x003 为状态切换） */
				can_msg_t *msg = &can_shared.rx_msg;
				if((msg->data_len > 0) && (msg->id == CAN_ID_STATE)){
					uint8_t new_state = msg->data[0];
					if(new_state <= 2) system_status = new_state;
				}
				CAN_Shared_Clear();
			}
		} else {
			vTaskDelay(loop_ticks);
		}

		/* 周期性控制逻辑（放到 switch-case 分支内完成所有操作） */
		uint8_t state = system_status;
		if(state != last_state){
			last_state = state; 
			led_elapsed = 0; // 重置 LED/蜂鸣器计时
			buzzer_elapsed = 0; 
			seq_idx = 0;  // 状态切换时重置舵机序列
			cur_angle = (state == 2) ? 180 : 0; // 最大角度 180
			gpio_bit_reset(GPIOB, GPIO_PIN_12);
			gpio_bit_reset(GPIOB, GPIO_PIN_13);
			gpio_bit_reset(GPIOB, GPIO_PIN_14);
			gpio_bit_reset(GPIOB, GPIO_PIN_15);
		}

		uint32_t led_toggle_period_ms = 500;  //Led默认闪烁周期（安全模式）
		uint32_t buzzer_period_ms = 1500; // 蜂鸣器默认周期（安全模式）

		switch(state){
			case 0: /* 安全：PB12 慢闪，蜂鸣器 1.5s 周期，舵机 0° */
				led_toggle_period_ms = 500;
				buzzer_period_ms = 1500;
				if(cur_angle > 0) cur_angle = (cur_angle > 2) ? cur_angle - 2 : 0; // 渐变回 0°，避免突然转动
				break;
			case 1: /* 靠近：PB13 快闪，蜂鸣器 0.5s，舵机 0->45->90° 渐变 */
				led_toggle_period_ms = 100;
				buzzer_period_ms = 500;
				{
					uint8_t target = seq_targets[seq_idx];
					if(cur_angle < target) cur_angle += 2;
					else if(cur_angle > target) cur_angle -= 2;
					else seq_idx = (seq_idx + 1) % 3;
				}
				break;
			case 2: /* 危险：PB14 极速闪，蜂鸣器 0.25s，舵机最大角度 180° */
				led_toggle_period_ms = 50; 
				buzzer_period_ms = 250;
				cur_angle = 180;
				break;
			default:
				led_toggle_period_ms = 500;
				buzzer_period_ms = 1500;
				break;
		}

		/* 将角度映射到 PWM 占空比（5%..10% 对应 1ms..2ms）并设置硬件 PWM（PA8） */
		uint16_t duty_percent = 5 + (cur_angle * 5) / 180; // 0..180 -> 5..10
		PWM_SetCompare(duty_percent);

		/* 更新 LED/蜂鸣器 */
		led_elapsed += loop_ms; // 累计时间
		buzzer_elapsed += loop_ms; // 累计时间

		uint32_t led_pin = GPIO_PIN_12;
		if(state == 1) led_pin = GPIO_PIN_13;
		else if(state == 2) led_pin = GPIO_PIN_14;

		if(led_elapsed >= led_toggle_period_ms){  
			if(gpio_output_bit_get(GPIOB, led_pin) == SET) gpio_bit_reset(GPIOB, led_pin);
			else gpio_bit_set(GPIOB, led_pin);
			led_elapsed = 0;
		}

		uint32_t buzzer_on_ms = buzzer_period_ms / 2; 
		if(buzzer_elapsed >= buzzer_period_ms) buzzer_elapsed = 0;
		if(buzzer_elapsed < buzzer_on_ms) gpio_bit_set(GPIOB, GPIO_PIN_15);
		else gpio_bit_reset(GPIOB, GPIO_PIN_15);
		
		vTaskDelay(pdMS_TO_TICKS(20));// 每 20ms 执行一次循环，确保控制响应及时且 LED/蜂鸣器状态更新平滑
	}
}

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

		vTaskDelay(pdMS_TO_TICKS(100));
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



