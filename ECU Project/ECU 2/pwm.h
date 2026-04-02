#ifndef __PWM_H
#define __PWM_H
#include "gd32f10x_timer.h"
#include <stdint.h>

void PWM_Init(void);
void PWM_SetCompare(uint16_t compare);

#endif /* __PWM_H */