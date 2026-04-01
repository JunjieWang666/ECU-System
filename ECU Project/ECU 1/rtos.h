#ifndef RTOS_H
#define RTOS_H
#include "FreeRTOS.h"
#include "task.h" 


void led_blink_task(void *pvParameters);
void can_receive_task(void *pvParameters);
void rtos_task_init(void);



#endif
