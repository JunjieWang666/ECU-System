#include "dht11.h"
#include "gd32f10x_gpio.h"
static void Delay_us_dht11(uint32_t us){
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

static void delay_ms_dht11(uint32_t ms){
			Delay_us_dht11(1000*ms);
}

static void Dht11_GPIO_Output(void){
			rcu_periph_clock_enable(RCU_GPIOA);
			//推挽输出
			gpio_init(DHT11_Periph, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, DHT11_GPIO_PIN);

}

static void Dht11_GPIO_Input(void){
			gpio_init(DHT11_Periph,GPIO_MODE_IPU,GPIO_OSPEED_50MHZ,DHT11_GPIO_PIN);
}

static void DHT11_Send_Start_Signal(void){
			//切换到输出模式
			Dht11_GPIO_Output();
			gpio_bit_set(DHT11_Periph,DHT11_GPIO_PIN);  
			delay_ms_dht11(1000);
			//先拉低总线18ms 
			gpio_bit_reset(DHT11_Periph,DHT11_GPIO_PIN);  
			delay_ms_dht11(20);
			// 再拉高总线 持续20-40us
			gpio_bit_set(DHT11_Periph,DHT11_GPIO_PIN);
			Delay_us_dht11(30);
			//切换回输入模式
			Dht11_GPIO_Input();
}
static uint8_t DHT11_Receive_One_Bit(void){
			uint8_t bit ;//接收的字节
			
			//刚开始会拉低总线50ms
			while(  gpio_input_bit_get(DHT11_Periph,DHT11_GPIO_PIN) == RESET );
			//延时跳过30us
			Delay_us_dht11(30);
			//判断此时的电平
			if(gpio_input_bit_get(DHT11_Periph,DHT11_GPIO_PIN) == SET)
			{
				bit = 1;//高电平
			}
			else {
				bit = 0;//低电平
			}
			//等待高电平结束
			while(  gpio_input_bit_get(DHT11_Periph,DHT11_GPIO_PIN) == SET );
			return bit;
}
//接收完整的一次数据 40位 5个字节 
static uint8_t DHT11_Receive_40bits(uint8_t data_buf[5]){
			uint8_t bit_data ;// 每一次接收的
			
			//先发送起始信号
			DHT11_Send_Start_Signal();
			//等待高电平
			while(  gpio_input_bit_get(DHT11_Periph,DHT11_GPIO_PIN) == RESET );
			//等待高电平结束
			while(  gpio_input_bit_get(DHT11_Periph,DHT11_GPIO_PIN) == SET );
			//printf("wait success\r\n");
			//循环接收
				for(int i=0;i<5;i++){
				data_buf[i] = 0;
				for(int j=0;j<8;j++){
					bit_data = DHT11_Receive_One_Bit();
					if(bit_data == 0xFF)return 0;
					// 左移一位 然后赋值
					data_buf[i] <<= 1 ;
					data_buf[i] |= bit_data ;//按位或运算 赋值到最低位
					}
				}
				return 1;
}	

uint8_t DHT11_Receive_And_Parse(DHT11_Data_t *dht11_data){
		uint8_t data_buf[5] = 0;
		uint16_t check_sum; // 校验和计算结果
		
		//初始化结构体数据
		dht11_data->humidity = 0.0f;
		dht11_data->temperature = 0.0f;
		dht11_data->is_valid = 0;
	
		if(DHT11_Receive_40bits(data_buf) == 0)
		{
			printf("receive 40bit error\r\n");
			return 0;//接收失败
		}
			
		//check校验
		check_sum = data_buf[0] + data_buf[1] + data_buf[2] + data_buf[3];
		//取低八位校验
		/*
		if((uint8_t)check_sum != data_buf[4]){
			printf("check error!\r\n");
			printf("%d,%d,%d,%d,%d\r\n",data_buf[0],data_buf[1],data_buf[2],data_buf[3],data_buf[4]);
			return 0;
		}
		*/
		
		//赋值
		dht11_data->humidity = (float)data_buf[0] + (float)data_buf[1]/100.0f  ;
		dht11_data->temperature = (float)data_buf[2] + (float)data_buf[3] / 100.0f;
		
		dht11_data->is_valid = 1;
		return 1;
}
 