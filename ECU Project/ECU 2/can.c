#include "can.h"

// 全局共享数据与信号量（在 can.h 中声明）
can_shared_t can_shared;
SemaphoreHandle_t can_semaphore = NULL;

static void CAN_GPIO_Init(void){
		//使能时钟
		rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_CAN0);  // CAN0
		rcu_periph_clock_enable(RCU_AF);    // 复用时钟
		//配置GPIO PA8:RX PA9:TX 
		
		gpio_init(GPIOB,GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, CAN_TX);
		gpio_init(GPIOB,GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, CAN_RX);
		gpio_pin_remap_config(GPIO_CAN_PARTIAL_REMAP,ENABLE);
}

//控制器初始化
static void CAN_Struct_Init(void){
			can_flag_clear(CAN0, CAN_FLAG_ERRIF);   // 清除错误中断
			can_flag_clear(CAN0, CAN_FLAG_WERR);    // 清除警告
			can_flag_clear(CAN0, CAN_FLAG_PERR);    // 清除校验错
			can_flag_clear(CAN0, CAN_FLAG_BOERR);   // 清除总线关闭
			can_flag_clear(CAN0, CAN_FLAG_RFF1);    // 强制清锁死的FIFO满标志
			can_flag_clear(CAN0,CAN_FLAG_SLPIF);		//清除睡眠模式
	
			can_parameter_struct can_init_struct;
			can_filter_parameter_struct can_filter_init_struct;
			//复位CAN0 初始化配置结构体
			can_deinit(CAN0);
			can_struct_para_init(CAN_INIT_STRUCT,&can_init_struct);
			//核心配置
			can_init_struct.working_mode = CAN_NORMAL_MODE;      // 正常模式（硬件通讯）
			 //can_init_struct.working_mode = CAN_LOOPBACK_MODE; // 回环模式（自测用）

			can_init_struct.prescaler = 24;           // 预分频
			can_init_struct.resync_jump_width = CAN_BT_SJW_1TQ;   // SJW=1
			can_init_struct.time_segment_1 = CAN_BT_BS1_5TQ ;      // BS1=8
			can_init_struct.time_segment_2 = CAN_BT_BS1_3TQ ;      // BS2=3 → 500kbps

			// 自动功能 重传
			can_init_struct.auto_bus_off_recovery = ENABLE;
			can_init_struct.auto_retrans = ENABLE;

			// 其他功能
			can_init_struct.time_triggered = DISABLE;
			can_init_struct.auto_wake_up = ENABLE;
			can_init_struct.rec_fifo_overwrite = DISABLE;
			can_init_struct.trans_fifo_order = DISABLE;
			
			//初始化CAN
			uint8_t state = can_init(CAN0,&can_init_struct);
			if(state == 0 ){
						printf("init error!\r\n");
					
			}
			else{
					printf("init success!\r\n");
			}
			
			//初始化过滤器结构体
			can_struct_para_init(CAN_FILTER_STRUCT,&can_filter_init_struct);
			// 核心：掩码全0 → 所有ID都放行
			can_filter_init_struct.filter_list_high = 0x0000;
			can_filter_init_struct.filter_list_low  = 0x0000  ;//过滤器ID 即目标ID
			can_filter_init_struct.filter_mask_high = 0x0000;
			can_filter_init_struct.filter_mask_low  = 0x0000 ;// 掩码 该位为1必须一样 该位为0 则不管

			// 固定配置
			can_filter_init_struct.filter_fifo_number = CAN_FIFO1;
			can_filter_init_struct.filter_number = 0;
			can_filter_init_struct.filter_mode = CAN_FILTERMODE_MASK;   // 掩码模式
			can_filter_init_struct.filter_bits = CAN_FILTERBITS_32BIT; // 32位
			can_filter_init_struct.filter_enable = ENABLE;

			can_filter_init(&can_filter_init_struct);
			
			can_interrupt_enable(CAN0, CAN_INT_RFNE1);
			nvic_irq_enable(CAN0_RX1_IRQn,0, 0); 
			 
}

void CAN_Init(void){
	CAN_GPIO_Init();
	CAN_Struct_Init();

	// 创建用于ISR与任务同步的二值信号量（若尚未创建）
	if(NULL == can_semaphore){
		can_semaphore = xSemaphoreCreateBinary();
		if(NULL == can_semaphore){
			printf("create can semaphore failed\r\n");
		}
	}

	// 清空共享结构体，确保使用前为初始状态
	CAN_Shared_Clear();
}

void CAN_Shared_Clear(void)
{
	memset(&can_shared, 0, sizeof(can_shared));
	// 标记DHT11数据为无效
	can_shared.dht11.is_valid = 0;
}

uint8_t can_send_msg(can_msg_t* msg){
	
		  
		//获取CAN错误状态
		can_error_enum err = can_error_get(CAN0);
		if(err != CAN_ERROR_NONE){
				printf("CAN ERROR!\r\n");
				printf("%d\r\n",err);
				return 1;
		}


		uint8_t mail;
		can_trasnmit_message_struct can_msg_struct;
		//初始化默认结构体
		can_struct_para_init(CAN_TX_MESSAGE_STRUCT,&can_msg_struct);
		//核心配置
		can_msg_struct.tx_dlen = msg->data_len;  //数据长度
		can_msg_struct.tx_sfid = msg->id ; // ID
		can_msg_struct.tx_ff =(uint8_t)CAN_FF_STANDARD;   // 强制标准帧
		can_msg_struct.tx_ft =(uint8_t)CAN_FT_DATA;  // 强制数据帧
		for(uint8_t i=0;i<msg->data_len;i++){
				can_msg_struct.tx_data[i] = msg->data[i];
		}

		//发送数据
		printf("Before transmit: tx_ff=%d, tx_sfid=0x%lX, tx_dlen=%d, data=",
        can_msg_struct.tx_ff,  can_msg_struct.tx_sfid,  can_msg_struct.tx_dlen);
		printf("%d,%d,%d,%d\r\n",can_msg_struct.tx_data[0],can_msg_struct.tx_data[1],can_msg_struct.tx_data[2],can_msg_struct.tx_data[3]);
		
		mail = can_message_transmit(CAN0,&can_msg_struct);
	
		if (mail != CAN_MAILBOX0 && mail != CAN_MAILBOX1 && mail != CAN_MAILBOX2) {
    printf("Transmit request failed\n");
		} 
		else {
			
    /* 等待发送完成并检查硬件寄存器 */
    while (can_flag_get(CAN0, CAN_FLAG_MTF0 + mail) == RESET);

    /* 清除标志 */
    can_flag_clear(CAN0, (can_flag_enum)(CAN_FLAG_MTF1));
			

		}
		//printf("%d\r\n",can_msg_struct.tx_ff);
		//等待发送邮箱0完成发送
		//while(can_flag_get(CAN0, CAN_FLAG_MTF0) == RESET);
		// 发送完成后，清除标志
		//can_flag_clear(CAN0, CAN_FLAG_MTF0);

		printf("SEND FINISH!!!\r\n");
		//等待发送完成
		//while(can_transmit_states(CAN0, tx_mailbox) != CAN_TRANSMIT_OK );
		
		return 0;
}

uint8_t can_msg_receive(can_msg_t* msg){
		
		//获取CAN错误状态
		can_error_enum err = can_error_get(CAN0);
		if(err != CAN_ERROR_NONE){
				printf("CAN ERROR!\r\n");
				return 1;
		}
		can_receive_message_struct can_rx_struct;
		//初始化
		can_struct_para_init(CAN_RX_MESSAGE_STRUCT,&can_rx_struct);
		if(can_flag_get(CAN0, CAN_FLAG_RFF1) == SET){
			//接收数据 
			can_message_receive(CAN0,CAN_FIFO1,&can_rx_struct);
			//将数据给定义的结构体
			msg->data_len = can_rx_struct.rx_dlen ;
			msg->id = can_rx_struct.rx_sfid;
			for(uint8_t i=0;i<can_rx_struct.rx_dlen;i++){
					 msg->data[i] = can_rx_struct.rx_data[i] ;
			}
			
			//释放
			can_fifo_release(CAN0,CAN_FIFO1);
			return 0;
		}
		else{
				printf("error!\r\n");
				return 1;
		}
}
