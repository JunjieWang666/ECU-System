#ifndef UART_H
#define UART_H
#include "gd32f10x_usart.h"
#include "gd32f10x_rcu.h"
#include "gd32f10x_gpio.h"
//GPIO宏
#define Usart_GPIO GPIOA
#define USART_GPIO_TX GPIO_PIN_9
#define USART_GPIO_RX GPIO_PIN_10
//USART0
#define Usart_Periph1 USART0
#define UART_Baud1 115200U
#define UART_Parity USART_PM_NONE
#define UART_Stop USART_STB_1BIT
#define UART_Word USART_WL_8BIT
// ===================== 串口缓冲区配置 =====================
#define USART0_RX_BUF_SIZE 64
#define USART0_TX_BUF_SIZE 64

extern uint8_t usart0_rx_buf[USART0_RX_BUF_SIZE];  // 接收缓冲区
extern uint8_t usart0_tx_buf[USART0_TX_BUF_SIZE];  // 发送缓冲区
extern volatile uint16_t usart0_rx_len;        // 接收数据长度
extern volatile uint16_t usart0_tx_len;        // 发送数据长度
extern uint8_t recv_finish;       // 1=一段话接收完成
extern uint16_t tx_index;
//函数申明
void USART0_IRQHandler(void);
void UART0_Init(void);
void usart_send_string_it(char *str);
void usart_send_char(uint8_t ch);
void usart_send_string(char *str);

//USART2
#define Usart_Periph2 USART2

#endif
