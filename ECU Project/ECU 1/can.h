#ifndef CAN_H__
#define CAN_H__
#include "gd32f10x_rcu.h"
#include "gd32f10x_gpio.h"
#include "gd32f10x_can.h"
typedef struct {
    uint32_t id;         // CAN ID（标准ID：0~0x7FF）
    uint8_t data_len;    // 数据长度（0~8）
    uint8_t data[8];     // 数据内容
} can_msg_t;

//宏定义

#define CAN_RX GPIO_PIN_8
#define CAN_TX GPIO_PIN_9

//函数申明
static void CAN_GPIO_Init(void);
static void CAN_Struct_Init(void);
void CAN_Init(void);
uint8_t can_send_msg(can_msg_t* msg);
uint8_t can_msg_receive(can_msg_t* msg);

extern volatile uint8_t wjj;  
// 全局接收缓冲（由中断写入，主循环读取）
extern volatile can_msg_t can_msg_buf;

#endif 
