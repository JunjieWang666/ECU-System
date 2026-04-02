#ifndef CAN_H__
#define CAN_H__
#include "gd32f10x_rcu.h"
#include "gd32f10x_gpio.h"
#include "gd32f10x_can.h"
#include <stdint.h>
#include <string.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "dht11.h"

typedef struct {
    uint32_t id;         // CAN ID（标准ID：0~0x7FF）
    uint8_t data_len;    // 数据长度（0~8）
    uint8_t data[8];     // 数据内容
} can_msg_t;

// 引脚宏
#define CAN_RX GPIO_PIN_8
#define CAN_TX GPIO_PIN_9

// 预定义CAN ID（任务间约定）
#define CAN_ID_DISTANCE 0x001
#define CAN_ID_DHT11    0x002
// ECU 状态切换报文 ID
#define CAN_ID_STATE    0x003

// 共享结构标志位
#define CAN_FLAG_DISTANCE (1U<<0)
#define CAN_FLAG_DHT11    (1U<<1)
#define CAN_FLAG_RECEIVED (1U<<2)

// 共享数据结构：任务、ISR 共用一个结构体，使用前调用 CAN_Shared_Clear()
typedef struct {
    float distance_mm;      // 超声波测距（单位：mm，任务1填写）
    DHT11_Data_t dht11;     // 温湿度数据（任务2填写）
    can_msg_t rx_msg;       // 接收时拷贝的原始CAN报文
    can_msg_t tx_msg;       // 打包发送用缓冲
    uint8_t flags;          // 有效标志位（参考 CAN_FLAG_*）
} can_shared_t;

// 全局共享结构体（在 can.c 中定义）
extern can_shared_t can_shared;
// CAN 接收中断与任务同步用信号量（在 can.c 中定义）
extern SemaphoreHandle_t can_semaphore;

// 清空共享结构体（使用前须调用）
void CAN_Shared_Clear(void);

//函数申明
static void CAN_GPIO_Init(void);
static void CAN_Struct_Init(void);
void CAN_Init(void);
uint8_t can_send_msg(can_msg_t* msg);
uint8_t can_msg_receive(can_msg_t* msg);

extern volatile uint8_t wjj;

#endif
