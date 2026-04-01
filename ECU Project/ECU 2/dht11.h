#ifndef DHT11_H
#define DHT11_H
#include "gd32f10x.h"
//引脚宏定义
#define DHT11_Periph GPIOA
#define DHT11_GPIO_PIN GPIO_PIN_7
typedef struct
{
    float humidity;  // 湿度值（%RH）
    float temperature; // 温度值（℃）
    uint8_t is_valid;  // 数据有效性标志：1=有效，0=无效
} DHT11_Data_t;
//函数申明
static void Delay_us_dht11(uint32_t us);
static void delay_ms_dht11(uint32_t ms);
static void Dht11_GPIO_Output(void);
static void Dht11_GPIO_Input(void);
static void DHT11_Send_Start_Signal(void);
static uint8_t DHT11_Receive_One_Bit(void);
static uint8_t DHT11_Receive_40bits(uint8_t data_buf[5]);
uint8_t DHT11_Receive_And_Parse(DHT11_Data_t *dht11_data);



#endif
