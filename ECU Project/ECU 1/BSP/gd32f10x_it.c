/*!
    \file    gd32f10x_it.c
    \brief   interrupt service routines

    \version 2026-02-12, V2.7.0, firmware for GD32F10x
*/

/*
    Copyright (c) 2026, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice,
       this list of conditions and the following disclaimer in the documentation
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors
       may be used to endorse or promote products derived from this software without
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.
*/
#include "gd32f10x_it.h"
#include "main.h"
#include "systick.h"
#include "can.h"
#include "gd32f10x_gpio.h"
#include <stdio.h>

extern void xPortSysTickHandler( void );

/*
 * ======================== 异常处理与故障恢复 ========================
 *
 * 【修复说明 - 原代码严重缺陷】
 * 原所有异常Handler均为 while(1){} 死循环。任何异常触发后MCU永久卡死，
 * 无法通过复位以外的方式恢复，导致设备变砖。
 *
 * 修复方案：
 *   1. 通过USART0输出故障类型和关键SCB寄存器值
 *   2. 通过LED(PA4)输出故障码（快闪次数 = 异常类型）
 *   3. 延时确保串口数据发送完成后，触发NVIC系统复位
 *   4. 复位后Bootloader重新运行，根据boot_attempts决定回滚或继续
 *
 * 故障码定义（LED快闪次数）：
 *   1次 = NMI    2次 = HardFault    3次 = MemManage
 *   4次 = BusFault    5次 = UsageFault
 */

/* 异常Handler专用UART发送（不依赖中断状态，直接操作寄存器） */
static void fault_uart_putc(char c) {
    USART_CTL0(USART0) |= USART_CTL0_TEN;
    while ((USART_STAT(USART0) & USART_STAT_TBE) == 0);
    USART_DATA(USART0) = (uint32_t)c;
}
static void fault_uart_puts(const char *s) {
    while (*s) fault_uart_putc(*s++);
}

/* 故障LED闪烁（异常Handler专用，软件延时） */
static void fault_led_blink(uint32_t count) {
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_4);
    for (uint32_t i = 0; i < count; i++) {
        gpio_bit_set(GPIOA, GPIO_PIN_4);
        for (volatile uint32_t d = 0; d < 100000; d++) __NOP();
        gpio_bit_reset(GPIOA, GPIO_PIN_4);
        for (volatile uint32_t d = 0; d < 100000; d++) __NOP();
    }
    for (volatile uint32_t d = 0; d < 500000; d++) __NOP();
}

void NMI_Handler(void)
{
    fault_uart_puts("\r\n[FAIL] ECU1 NMI triggered! Resetting...\r\n");
    fault_led_blink(1);
    for (volatile uint32_t d = 0; d < 1000000; d++) __NOP();
    NVIC_SystemReset();
    while(1) __WFI();
}

void HardFault_Handler(void)
{
    char buf[80];
    fault_uart_puts("\r\n[FAIL] ===== ECU1 HardFault! =====\r\n");
    snprintf(buf, sizeof(buf), "CFSR=0x%08lX HFSR=0x%08lX\r\n",
             (unsigned long)SCB->CFSR, (unsigned long)SCB->HFSR);
    fault_uart_puts(buf);
    snprintf(buf, sizeof(buf), "MMFAR=0x%08lX BFAR=0x%08lX\r\n",
             (unsigned long)SCB->MMFAR, (unsigned long)SCB->BFAR);
    fault_uart_puts(buf);
    fault_uart_puts("Resetting...\r\n");
    fault_led_blink(2);
    for (volatile uint32_t d = 0; d < 1000000; d++) __NOP();
    NVIC_SystemReset();
    while(1) __WFI();
}

void MemManage_Handler(void)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "\r\n[FAIL] ECU1 MemManage! MMFAR=0x%08lX\r\n",
             (unsigned long)SCB->MMFAR);
    fault_uart_puts(buf);
    fault_led_blink(3);
    for (volatile uint32_t d = 0; d < 1000000; d++) __NOP();
    NVIC_SystemReset();
    while(1) __WFI();
}

void BusFault_Handler(void)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "\r\n[FAIL] ECU1 BusFault! BFAR=0x%08lX\r\n",
             (unsigned long)SCB->BFAR);
    fault_uart_puts(buf);
    fault_led_blink(4);
    for (volatile uint32_t d = 0; d < 1000000; d++) __NOP();
    NVIC_SystemReset();
    while(1) __WFI();
}

void UsageFault_Handler(void)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "\r\n[FAIL] ECU1 UsageFault! CFSR=0x%08lX\r\n",
             (unsigned long)SCB->CFSR);
    fault_uart_puts(buf);
    fault_led_blink(5);
    for (volatile uint32_t d = 0; d < 1000000; d++) __NOP();
    NVIC_SystemReset();
    while(1) __WFI();
}

void SVC_Handler(void)
{
    while(1) __WFI();
}

void DebugMon_Handler(void)
{
    while(1) __WFI();
}

void PendSV_Handler(void)
{
    while(1) __WFI();
}

void SysTick_Handler(void)
{
    delay_decrement();
}

/*
 * CAN0 RX1中断服务程序
 * 功能：从CAN FIFO1接收CAN报文 → 复制到全局缓冲区 → 通知主循环处理
 */
void CAN0_RX1_IRQHandler(void){
    can_receive_message_struct can_rx_struct1;
    can_struct_para_init(CAN_RX_MESSAGE_STRUCT, &can_rx_struct1);
    can_message_receive(CAN0, CAN_FIFO1, &can_rx_struct1);
    can_fifo_release(CAN0, CAN_FIFO1);

    can_msg_buf.data_len = can_rx_struct1.rx_dlen;
    can_msg_buf.id = can_rx_struct1.rx_sfid;
    for (uint8_t i = 0; i < can_rx_struct1.rx_dlen && i < 8; i++) {
        can_msg_buf.data[i] = can_rx_struct1.rx_data[i];
    }

    wjj = 1;
    can_flag_clear(CAN0, CAN_FLAG_RFF1);
}
