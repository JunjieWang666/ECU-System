
/*
 * ECU1 主程序 (GD32F103C8T6)
 * 功能：CAN报文解析 + 状态/报警决策 + 串口日志
 * 分区地址：0x08003100 (Bootloader 12KB + OTA_Flag 256B之后)
 */

#include "gd32f10x.h"
#include "systick.h"
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "can.h"

volatile uint8_t wjj = 0;

void delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for(i = 0; i < ms; i++)
        for(j = 0; j < 27000; j++);
}

/*
 * CAN报文规定：
 *   ID=0x001 距离报文 data[0-3]=距离mm(浮点)
 *   ID=0x002 温湿度报文 data[0]=温度整数,data[1]=温度小数*100,data[2]=湿度整数,data[3]=湿度小数*100
 *   ID=0x003 ECU1发给ECU2的状态 data[0]=0安全/1警告/2危险
 *   ID=0x004 ECU1发给ECU2的报警 data[0]=温度报警,data[1]=湿度报警
 *
 * 判定：距离>100mm→2, 50-100→1, <50→0
 *       温度20-30→0(正常),>30→1(过高),<20→2(过低)
 *       湿度30-60→0,>60→1,<30→2
 */
int main(void)
{
    SCB->VTOR = 0x08009000;

    rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);
    SystemInit();
    __enable_irq();  // Bootloader跳转前关了全局中断，必须重新打开
    systick_config();
    UART0_Init();    // 必须先初始化UART0！！！否则printf会死等TBE标志卡死

    printf("[INFO] ===== ECU1 Update Start =====\r\n");
    printf("[INFO] System clock: 108MHz\r\n");

    CAN_Init();
    printf("[OK] CAN0 initialized, 500kbps, PB8/RX PB9/TX\r\n");
    printf("[OK] UART0 initialized, 115200bps\r\n");

    /* LED: PA4 推挽输出，初始灭 */
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_4);
    gpio_bit_reset(GPIOA, GPIO_PIN_4);

    printf("[INFO] ECU1 Update ready, LED=PA4, waiting for CAN messages...\r\n");

    uint32_t led_tick = 0;
    while(1){
        /* PA4 200ms快闪 */
        if(++led_tick >= 2) { led_tick = 0;
            gpio_bit_write(GPIOA, GPIO_PIN_4,
                gpio_output_bit_get(GPIOA, GPIO_PIN_4) ? RESET : SET);
        }
 
        if(wjj){
            __disable_irq();
            can_msg_t msg = can_msg_buf;
            wjj = 0;
            __enable_irq();

            if(msg.id == 0x001){
                if(msg.data_len >= 4){
                    float distance_mm = 0.0f;
                    memcpy(&distance_mm, msg.data, 4);
                    uint8_t state;
                    if(distance_mm > 100.0f) state = 2;
                    else if(distance_mm >= 50.0f) state = 1;
                    else state = 0;
                    can_msg_t resp;
                    resp.id = 0x003;
                    resp.data_len = 1;
                    resp.data[0] = state;
                    if(can_send_msg(&resp) == 0){
                        printf("[OK] Distance=%.2fmm -> State=%d (sent ID=0x003)\r\n", distance_mm, state);
                    } else {
                        printf("[FAIL] CAN send failed for state response!\r\n");
                    }
                } else {
                    printf("[WARN] ID=0x001 data_len=%d too short\r\n", msg.data_len);
                }
            } else if(msg.id == 0x002){
                if(msg.data_len >= 4){
                    float temp = msg.data[0] + (msg.data[1] / 100.0f);
                    float hum = msg.data[2] + (msg.data[3] / 100.0f);
                    uint8_t temp_alarm, hum_alarm;
                    if(temp > 30.0f) temp_alarm = 1;
                    else if(temp < 20.0f) temp_alarm = 2;
                    else temp_alarm = 0;
                    if(hum > 60.0f) hum_alarm = 1;
                    else if(hum < 30.0f) hum_alarm = 2;
                    else hum_alarm = 0;
                    can_msg_t resp;
                    resp.id = 0x004;
                    resp.data_len = 2;
                    resp.data[0] = temp_alarm;
                    resp.data[1] = hum_alarm;
                    if(can_send_msg(&resp) == 0){
                        printf("[OK] T=%.2fC H=%.2f%% -> Alarm(T=%d,H=%d) (sent ID=0x004)\r\n",
                               temp, hum, temp_alarm, hum_alarm);
                    } else {
                        printf("[FAIL] CAN send failed for alarm response!\r\n");
                    }
                } else {
                    printf("[WARN] ID=0x002 data_len=%d too short\r\n", msg.data_len);
                }
            } else {
                printf("[INFO] Unknown CAN ID=0x%03lX ignored\r\n", (unsigned long)msg.id);
            }
        }
        delay_ms(100);
    }
}
