#include "gd32f10x_gpio.h"
#include "gd32f10x_rcu.h"
#include "Ultrasonic.h"
#include "systick.h"
#include "uart.h"

static void delay_us(uint32_t us){
    uint32_t temp;
    // 108MHz = 108个时钟周期 = 1微秒
    SysTick->LOAD = (uint32_t)us * 108; 
    SysTick->VAL = 0x00;        // 清空计数器
    SysTick->CTRL = 0x00000005; // 使能SysTick，时钟源 = 系统时钟(HCLK)
    
    do
    {
        temp = SysTick->CTRL;
    } while((temp & 0x01) && !(temp & SysTick_CTRL_COUNTFLAG_Msk)); // 等待计时完成
    
    SysTick->CTRL = 0x00;       // 关闭SysTick
    SysTick->VAL = 0x00;        // 清空计数器
}
void Delay_us(uint32_t us)
{
    uint32_t i;
    for(; us>0; us--)
        for(i=0; i<27; i++);
}
static void Ultrasonic_GPIO_Init(void ){
			//使能时钟
			rcu_periph_clock_enable(RCU_GPIOB);
			
			//TRI引脚配置推挽输出
			gpio_init(ULTRA_Periph,GPIO_MODE_OUT_PP,GPIO_OSPEED_50MHZ,TRI_PORT);
			//ECHO引脚配置浮空输入
			gpio_init(ULTRA_Periph,GPIO_MODE_IN_FLOATING,GPIO_OSPEED_50MHZ,ECHO_PORT);
			
			gpio_init(ULTRA_Periph,GPIO_MODE_OUT_PP,GPIO_OSPEED_50MHZ,GPIO_PIN_12);//测试灯泡使用
	
			gpio_bit_reset(ULTRA_Periph,GPIO_PIN_12);
			//初始化低电平
			gpio_bit_reset(ULTRA_Periph,TRI_PORT);
}

static void TIM2_Init(void){
			//使能定时器 （APB1 ）
			rcu_periph_clock_enable(RCU_TIMER2);
	
			timer_parameter_struct timer_struct;
	
			timer_struct_para_init(&timer_struct);
			timer_struct.prescaler = 54-1;
			timer_struct.period= 65535;
			timer_struct.alignedmode       = TIMER_COUNTER_EDGE;
			timer_struct.counterdirection  = TIMER_COUNTER_UP;
			timer_struct.clockdivision     = TIMER_CKDIV_DIV1;
			
			timer_init(TIMER2,&timer_struct);
}

static void Tri_Send(void){
		//拉高电平>10us 标识触发信号
		gpio_bit_set(ULTRA_Periph,TRI_PORT);
		Delay_us(20);
		gpio_bit_reset(ULTRA_Periph,TRI_PORT);
		
	
}
static void Open_TIM(void){
		//将counter设置为0
		timer_counter_value_config(Timer_Periph,0);
		//使能
		timer_enable(Timer_Periph);
		
}
static void Close_TIM(void){
		timer_disable(Timer_Periph);
}
static uint32_t GetTime(void){
		uint32_t time = 0 ;//存放定时器计数值
		time = timer_counter_read(Timer_Periph);
		return time;
}
void Ultrasonic_Init(void){
		Ultrasonic_GPIO_Init();
		TIM2_Init();
	//初始化延时
		delay_1ms(50);
}
float Ultrasonic_GetDistance(void){
	
		int i = 5; //计数
		uint32_t time = 0 ;//存放定时器计数值
		float sum = 0.0; //存放求和值
		float distance = 0.0;
		//循环采集五次
		while(i--){
				time = 0;
				//printf("capture \r\n");
				//触发信号
				Tri_Send();
				//printf("Tri send \r\n");
				//等待ECHO变为高电平
				while(gpio_input_bit_get(GPIOB,ECHO_PORT) == RESET);
				//printf("go to open tim\r\n");
				//启动定时器
				Open_TIM();
				//printf("open tim\r\n");
				//等待变为低电平
				while(gpio_input_bit_get(GPIOB,ECHO_PORT) == SET);
				//关闭定时器 并且取出时间
				Close_TIM(); time = GetTime();
				printf("time: %d\r\n",time);
				float temp_distance = (time*340) / (2*10000);//计算距离 单位：cm
			
				sum += temp_distance;
				delay_1ms(100); 
			
		}
		distance = sum / 5 ;//平均5次的结果 
		return distance;
}
