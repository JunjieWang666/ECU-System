#ifndef RTOS_H
#define RTOS_H
#include "FreeRTOS.h"
#include "task.h" 


void led_blink_task(void *pvParameters);
void Ultra_task(void *pvParameters);
void rtos_task_init(void);
void can_send_task(void *pvParameters);


#endif
