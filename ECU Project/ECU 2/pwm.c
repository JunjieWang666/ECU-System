#include "pwm.h"
//初始化PWM
void PWM_Init(void)
{
    
    rcu_periph_clock_enable(RCU_TIMER0);//使能TIMER0定时器
    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_8);//PA8 / TIMER0 CH0

    timer_parameter_struct timer_init_struct;//定义初始化结构体
    
    timer_deinit(TIMER0);    //复位
    timer_init_struct.prescaler      = 999;//设置分频系数
    timer_init_struct.period         = 2159;//自动重装载值  (108 104/54MHz=20ms)
    timer_init_struct.alignedmode    = TIMER_COUNTER_EDGE;//对齐方式
    timer_init_struct.clockdivision  = TIMER_CKDIV_DIV1;//时钟分频因子
    timer_init_struct.counterdirection = TIMER_COUNTER_UP;//向上计数
    timer_init(TIMER0,&timer_init_struct);

    timer_oc_parameter_struct timer_oc_init_struct; //定义输出结构体 PWM
    timer_oc_init_struct.outputstate = TIMER_CCX_ENABLE;//比较输出使能
    timer_oc_init_struct.ocpolarity   = TIMER_OC_POLARITY_HIGH; // 高电平有效
    timer_oc_init_struct.ocidlestate  = TIMER_OC_IDLE_STATE_LOW;// 空闲低电平
    
    timer_channel_output_config(TIMER0,TIMER_CH_0,&timer_oc_init_struct);//外设TIMER0的通道输出配置
    timer_channel_output_mode_config(TIMER0,TIMER_CH_0,TIMER_OC_MODE_PWM0);//通道0输出PWM比较模式


     timer_primary_output_config(TIMER0, ENABLE);

    timer_enable(TIMER0);//使能TIMER0

}
//设置占空比
void PWM_SetCompare(uint16_t compare)
{
    uint16_t pulse1 = 2159 * compare / 100.0;
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, pulse1);//设置比较值

}