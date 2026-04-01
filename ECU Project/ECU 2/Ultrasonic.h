#ifndef __ULTRASONIC_H__
#define __ULTRASONIC_H__
#include "gd32f10x_timer.h"
//超声波模块使用引脚宏替换
#define ULTRA_Periph GPIOB
#define TRI_PORT GPIO_PIN_0
#define ECHO_PORT GPIO_PIN_1

//定时器宏替换
#define Timer_Periph TIMER2

//函数定义
void Ultrasonic_Init(void);
float Ultrasonic_GetDistance(void);
static uint32_t GetTime(void);
static void Close_TIM(void);
static void Open_TIM(void);
static void Tri_Send(void);
static void TIM2_Init(void);
static void Ultrasonic_GPIO_Init(void );
static void delay_us(uint32_t us);
void Delay_us(uint32_t us);
#endif
