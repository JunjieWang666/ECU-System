#include "gd32f10x_i2c.h"
#include "gd32f10x_rcu.h"
#include "OLED.h"
#define address 0x78
uint8_t i2c_buf[2];
void MyI2C_Init()
{
	rcu_periph_clock_enable(RCU_GPIOB);
    gpio_init(GPIOB,GPIO_MODE_AF_OD,GPIO_OSPEED_50MHZ,GPIO_PIN_6|GPIO_PIN_7);

    rcu_periph_clock_enable(RCU_I2C0);
    i2c_clock_config(I2C0,100000,I2C_DTCY_2);
    i2c_mode_addr_config(I2C0,I2C_I2CMODE_ENABLE,I2C_ADDFORMAT_7BITS,address);
    i2c_enable(I2C0);
    i2c_ack_config(I2C0,I2C_ACK_ENABLE);
}
void My_I2C_WriteData(uint8_t num,uint8_t *pData)
{
    uint8_t i;
    FlagStatus Flag;
    while(i2c_flag_get(I2C0,I2C_FLAG_I2CBSY)==SET);  //busy flag  忙标志位
    i2c_start_on_bus(I2C0);
    while(i2c_flag_get(I2C0,I2C_FLAG_SBSEND)==RESET);//主模式下已发送起始条件
    i2c_master_addressing(I2C0,address,I2C_TRANSMITTER);
    while(i2c_flag_get(I2C0,I2C_FLAG_ADDSEND)==RESET); //地址已发
    i2c_flag_clear(I2C0,I2C_FLAG_ADDSEND);
    while(i2c_flag_get(I2C0,I2C_FLAG_TBE)==RESET); //I2C_DATA数据空 
    for(i=0;i<num;i++)
    {
        i2c_data_transmit(I2C0,*(pData+i));
        while(i2c_flag_get(I2C0,I2C_FLAG_TBE)==RESET);
    }
    i2c_stop_on_bus(I2C0);
    while(I2C_CTL0(I2C0) & 0x0200);
}
void OLED_WriteData(uint8_t Data)
{
    i2c_buf[0]=0x40;
    i2c_buf[1]=Data;
    My_I2C_WriteData(2,i2c_buf);
}
void OLED_WriteCommand(uint8_t Command)
{
    i2c_buf[0]=0x00;
    i2c_buf[1]=Command;
    My_I2C_WriteData(2,i2c_buf);
}
void OLED_Init()
{
    
	OLED_WriteCommand(0xAE);	
	
	OLED_WriteCommand(0xD5);
	OLED_WriteCommand(0x80);	
	
	OLED_WriteCommand(0xA8);	
	OLED_WriteCommand(0x3F);	
	
	OLED_WriteCommand(0xD3);	
	OLED_WriteCommand(0x00);	
	
	OLED_WriteCommand(0x40);	
	
	OLED_WriteCommand(0xA1);	
	
	OLED_WriteCommand(0xC8);	

	OLED_WriteCommand(0xDA);	
	OLED_WriteCommand(0x12);
	
	OLED_WriteCommand(0x81);
	OLED_WriteCommand(0xCF);	

	OLED_WriteCommand(0xD9);	
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB);	
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4);	

	OLED_WriteCommand(0xA6);	

	OLED_WriteCommand(0x8D);	
	OLED_WriteCommand(0x14);

	OLED_WriteCommand(0xAF);	
}
void OLED_SetCursor(uint8_t page,uint8_t x)
{
	OLED_WriteCommand(0xB0 | page);					
	OLED_WriteCommand(0x10 | ((x & 0xF0) >> 4));	
	OLED_WriteCommand(0x00 | (x & 0x0F));			
}
void OLED_Clear()
{
	uint8_t i,j;
	for(i=0;i<8;i++)
	{
		for(j=0;j<128;j++)
		{
			OLED_SetCursor(i,j);
			OLED_WriteData(0x00);
		}
	}
}
uint32_t OLED_Pow(uint8_t m,uint8_t n)
{
	uint32_t result=1;
	while(n--)result*=m;
	return result;
}
void OLED_ShowNum(uint8_t X,uint8_t Y,uint32_t Number,uint8_t Length,uint8_t FontSize)
{
	uint8_t i, SingleNumber;
	for (i = 0; i < Length; i++)		
	{
		SingleNumber = Number / OLED_Pow(10, Length - i - 1) % 10;
		OLED_ShowChar(X + i * FontSize, Y, SingleNumber + '0', FontSize);
	}
}
void OLED_ShowHexNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
	uint8_t i, SingleNumber;
	for (i = 0; i < Length; i++)		
	{
		SingleNumber = Number / OLED_Pow(16, Length - i - 1) % 16;
		if (SingleNumber < 10)			
		{
			OLED_ShowChar(X + i * FontSize, Y, SingleNumber + '0', FontSize);
		}
		else
		{			
			OLED_ShowChar(X + i * FontSize, Y, SingleNumber - 10 + 'A', FontSize);
		}
	}
}
void OLED_ShowChar(uint8_t x,uint8_t page,char Char,uint8_t FontSize)
{
	uint8_t i;
	if(FontSize==6)
	{
		OLED_SetCursor(page,x);
		for(i=0;i<6;i++)
		{
			OLED_WriteData(OLED_F6x8[Char-' '][i]);
		}
	}
	if(FontSize==8)
	{
		OLED_SetCursor(page,x);
		for(i=0;i<8;i++)
		{
			OLED_WriteData(OLED_F8x16[Char-' '][i]);
		}
		OLED_SetCursor(page+1,x);
		for(i=0;i<8;i++)
		{
			OLED_WriteData(OLED_F8x16[Char-' '][i+8]);
		}
	}
}
void OLED_ShowString(uint8_t x,uint8_t page,char *String,uint8_t FontSize)
{
	for(uint8_t i=0;String[i]!='\0';i++)
	{
		OLED_ShowChar(page+i*FontSize,x,String[i],FontSize);
		
	}
}