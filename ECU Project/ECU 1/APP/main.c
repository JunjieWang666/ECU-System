
#include "gd32f10x.h"
#include "systick.h"
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "gd32f10x_gpio.h"    
#include "can.h"
volatile uint8_t wjj = 0; 
void delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for(i = 0; i < ms; i++)        // 毫秒循环
        for(j = 0; j < 27000; j++); // 108M主频下 = 1ms（不用改）
}
/*
CAN报文发送规定 ： ID = 0x001 测算距离报文 data[0]~data[3]距离值（单位：mm，4字节浮点数）
ID = 0x002 温湿度报文 data[0]为温度整数部分，data[1]为温度小数部分*100，data[2]为湿度整数部分，data[3]为湿度小数部分*100
ID = 0x003 ECU1发送过来的ECU2需要进入的状态，data[0]为需要进入的状态模式 （0=安全模式，1=警告模式，2=危险模式）
ID = 0x004 ECU1发送温湿度报警的状态，data[0]为温度报警状态（0=正常，1=过高，2=过低），data[1]为湿度报警状态（0=正常，1=过高，2=过低）

对于ID=0x003 ID=1的报文 如果距离大于100mm->2 50-100mm->1 <50mm->0 
对于ID=0x004的报文 温度在20-30度为正常（0），大于30度为过高（1），小于20度为过低（2） 湿度在30%-60%为正常（0），大于60%为过高（1），小于30%为过低（2）
*/
int main(void)
{
	
		 SCB->VTOR = 0x08002100; // 重映射中断向量表 
	
    // 初始化系统时钟（GD32标准初始化，FreeRTOS依赖正确的系统时钟）
	  rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);//AHB主频是1分频
   		SystemInit();
		systick_config();
		CAN_Init();
		UART0_Init();

	    while(1){

		    /* 当中断写入全局 can_msg_buf 并设置 wjj 时处理 */
		    if(wjj){
			    __disable_irq();
			    can_msg_t msg = can_msg_buf; /* 复制一份，降低并发风险 */
			    wjj = 0;
			    __enable_irq();

			    /* 解析并应答：严格按注释中报文规则 */
			    if(msg.id == 0x001){
				    /* 距离报文（4 字节浮点，单位 mm） */
				    if(msg.data_len >= 4){
					    float distance_mm = 0.0f;
					    memcpy(&distance_mm, msg.data, 4);
					    uint8_t state;
					    if(distance_mm > 100.0f) state = 2;
					    else if(distance_mm >= 50.0f) state = 1;
					    else state = 0;
					    can_msg_t resp;
					    resp.id = 0x003;
					    resp.data_len = 1;
					    resp.data[0] = state;
					    can_send_msg(&resp);
					    printf("RX ID=0x001 dist=%.2fmm -> state=%d\r\n", distance_mm, state);
				    } else {
					    printf("RX ID=0x001 length too short\r\n");
				    }
			    } else if(msg.id == 0x002){
				    /* 温湿度报文 */
				    if(msg.data_len >= 4){
					    float temp = msg.data[0] + (msg.data[1] / 100.0f);
					    float hum = msg.data[2] + (msg.data[3] / 100.0f);
					    uint8_t temp_alarm, hum_alarm;
					    if(temp > 30.0f) temp_alarm = 1;
					    else if(temp < 20.0f) temp_alarm = 2;
					    else temp_alarm = 0;
					    if(hum > 60.0f) hum_alarm = 1;
					    else if(hum < 30.0f) hum_alarm = 2;
					    else hum_alarm = 0;
					    can_msg_t resp;
					    resp.id = 0x004;
					    resp.data_len = 2;
					    resp.data[0] = temp_alarm;
					    resp.data[1] = hum_alarm;
					    can_send_msg(&resp);
					    printf("RX ID=0x002 T=%.2f H=%.2f -> t_alarm=%d h_alarm=%d\r\n", temp, hum, temp_alarm, hum_alarm);
				    } else {
					    printf("RX ID=0x002 length too short\r\n");
				    }
			    } else {
				    printf("RX ID=0x%lX ignored\r\n", msg.id);
			    }
		    }
		    delay_ms(1000);
	    }
}
