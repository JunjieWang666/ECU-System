#ifndef __OLED_H__
#define __OLED_H__

#include "OLED_Data.h"
#define OLED_8X16				8
#define OLED_6X8				6

void MyI2C_Init();
void OLED_Init(void);
void OLED_SetCursor(uint8_t page,uint8_t x);
void OLED_show(uint8_t x,uint8_t y);
void OLED_Clear();
void OLED_ShowChar(uint8_t x,uint8_t page,char Char,uint8_t FontSize);
void OLED_ShowString(uint8_t x,uint8_t page,char *String,uint8_t FontSize);
void OLED_ShowHexNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowNum(uint8_t X,uint8_t Y,uint32_t Number,uint8_t Length,uint8_t FontSize);

#endif