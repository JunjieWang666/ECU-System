#include "uart.h"
#include "stdio.h"

uint8_t usart0_rx_buf[USART0_RX_BUF_SIZE] = {0};  // 接收缓冲区
uint8_t usart0_tx_buf[USART0_TX_BUF_SIZE] = {0};  // 发送缓冲区
volatile uint16_t usart0_rx_len = 0;        // 接收数据长度
volatile uint16_t usart0_tx_len = 0;        // 发送数据长度
uint8_t recv_finish = 0;       // 1=一段话接收完成
uint16_t tx_index = 0; 
void UART0_Init(void){
		//使能时钟
		rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);  // 这里是USART0！
		rcu_periph_clock_enable(RCU_AF);    // 复用时钟
		//配置GPIO
		//PA9:TX PA10:RX
		gpio_init(Usart_GPIO,GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, USART_GPIO_TX);
		gpio_init(Usart_GPIO,GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, USART_GPIO_RX);
	
		//gpio_init(Usart_GPIO,GPIO_MODE_OUT_PP , GPIO_OSPEED_50MHZ, GPIO_PIN_11);
	
		//配置USART	
		usart_deinit(Usart_Periph1);
		usart_baudrate_set(Usart_Periph1,UART_Baud1);
		usart_word_length_set(Usart_Periph1,UART_Word);
		usart_parity_config(Usart_Periph1,UART_Parity);
		usart_stop_bit_set(Usart_Periph1,UART_Stop);
		//使能收发
    usart_transmit_config(Usart_Periph1, USART_TRANSMIT_ENABLE);
		usart_receive_config(Usart_Periph1, USART_RECEIVE_ENABLE);
	

		//关闭流控（普通串口必关）
    usart_hardware_flow_rts_config(Usart_Periph1, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(Usart_Periph1, USART_CTS_DISABLE);
    
		//使能USART
		usart_enable(Usart_Periph1);
		
		//使能NVIC 
		nvic_irq_enable(USART0_IRQn ,0,0);
		
}

void USART0_IRQHandler(void){
		//处理中断接收
		if(usart_interrupt_flag_get(Usart_Periph1,USART_INT_FLAG_RBNE) != RESET){
				uint16_t ch ;
				ch = usart_data_receive(Usart_Periph1);
				//存入到缓冲区
				if(usart0_rx_len < USART0_RX_BUF_SIZE-1 && recv_finish == 0){
							usart0_rx_buf[usart0_rx_len++] = ch ;
				}
				if(ch == '\0'){
					usart0_rx_buf[usart0_rx_len] = '\0' ;
					recv_finish = 1; 
				}
		}
		//处理中断发送
		if(usart_interrupt_flag_get(Usart_Periph1,USART_INT_FLAG_TBE) != RESET){
				if(tx_index < usart0_tx_len)
        {
            // 直接按索引发送，不用移位！
            usart_data_transmit(USART0, usart0_tx_buf[tx_index++]);
        }
				else
				{
						//usart_interrupt_flag_clear(Usart_Periph1,USART_INT_FLAG_TBE);
						// 发送完成，关闭中断
						usart_interrupt_disable(Usart_Periph1, USART_INT_TBE);
						usart0_tx_len = 0;
						tx_index = 0;
						memset(usart0_tx_buf,0,sizeof(usart0_tx_buf));
				}
		}
}
//中断发送字符串
void usart_send_string_it(char *str)
{
		//等待上一次中断发送完 要不然会覆盖
			while(usart0_tx_len > 0); 

		 // 拷贝数据到缓冲区
    strcpy((char*)usart0_tx_buf, str);
    usart0_tx_len = strlen(str);
    tx_index = 0;  // 索引归零
    // 开启发送空中断 → 自动发送
    usart_interrupt_enable(Usart_Periph1,USART_INT_TBE);
			
}

// 阻塞发送
void usart_send_char(uint8_t ch)
{
    usart_data_transmit(Usart_Periph1, ch);
    while(usart_flag_get(Usart_Periph1, USART_FLAG_TBE) == RESET);
}
void usart_send_string(char *str)
{
    while(*str) usart_send_char(*str++);
}

int fputc(int ch, FILE *f)
{
    usart_data_transmit(Usart_Periph1,(uint8_t) ch);
    while(RESET == usart_flag_get(Usart_Periph1, USART_FLAG_TBE)); // 等待发送数据缓冲区标志置位
    return ch;
}
