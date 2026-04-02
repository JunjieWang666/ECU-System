#ifndef RTOS_H
#define RTOS_H
#include "FreeRTOS.h"
#include "task.h" 



void rtos_task_init(void);


void Semaphore_wait_task(void *arg);
void dht11_send_task(void *arg);
void ultra_send_task(void *arg);
void dht11_send_task(void *arg);
void ultra_send_task(void *arg);

#endif
