/*!
 * ============================================================
 *  gd32f10x_it.c — 中断服务程序（Bootloader）
 * ============================================================
 *
 * 【异常处理策略】
 *   所有致命异常(NMI/HardFault/MemManage/BusFault/UsageFault)
 *   均触发NVIC系统复位，不进入死循环。
 *
 *   复位后Bootloader重新运行 → boot_attempts计数+1 →
 *   达到MAX_BOOT_ATTEMPTS时自动回滚到闲置分区的固件。
 *
 *   这是"不死机"策略的关键：异常不卡死，而是尝试恢复。
 *
 *   非致命异常(SVC/PendSV/DebugMon)仅halt等待调试器介入，
 *   这些在Bootloader正常运行时不应触发。
 *
 * 【故障排查】
 *   如系统反复复位，可通过以下方式排查根因:
 *   1. SWD调试器连接后查看SCB->CFSR/HFSR寄存器定位异常类型
 *   2. 检查.map文件中Stack Usage是否超过Stack_Size
 *   3. 检查是否有未初始化的外设被访问
 */

#include "gd32f10x_it.h"   // 中断服务程序头文件（声明各Handler）
#include "main.h"          // 主程序头文件
#include "systick.h"       // SysTick延时函数声明(delay_decrement)

/*
 * 故障复位宏 — 异常Handler的通用处理
 *
 * 延时100000个NOP（约100ms）后执行NVIC系统复位。
 * 延时确保: 1) 硬件状态稳定 2) 给调试器足够时间捕获异常现场
 *
 * NVIC_SystemReset(): ARM CMSIS标准函数，触发SYSRESETREQ，
 * 复位整个MCU（包括所有外设和CPU），等效于按RESET键。
 * 复位后程序从Reset_Handler重新启动→进入Bootloader main()。
 */
#define FAULT_RESET()  do {                              \
    for(volatile uint32_t d=0; d<100000; d++) __NOP();   /* 约100ms延时 */ \
    NVIC_SystemReset();                                   /* 触发系统复位 */ \
    while(1) __WFI();                                     /* 安全兜底(理论上不会执行) */ \
} while(0)

/* ==================== 系统异常Handler ==================== */

/*
 * NMI — 不可屏蔽中断
 * 触发源: 硬件故障（时钟安全系统CSS、欠压复位BOR等）
 * 优先级最高，无法软件屏蔽。
 * 处理: 立即复位，让Bootloader重新运行尝试恢复。
 */
void NMI_Handler(void)           { FAULT_RESET(); }  // NMI→系统复位

/*
 * HardFault — 硬件错误
 * 触发源: 总线错误升级、MPU违规升级、用法错误升级、Flash ECC错误等
 * 是所有Cortex-M异常的最终兜底（其他异常未使能时也会升级为HardFault）。
 * 处理: 立即复位，Bootloader重启→boot_attempts计数→超限回滚。
 */
void HardFault_Handler(void)     { FAULT_RESET(); }  // HardFault→系统复位

/*
 * MemManage — 内存管理故障（MPU违规）
 * 触发源: 访问未映射/受MPU保护的内存区域
 * 常见原因: NULL指针解引用、栈溢出覆盖MPU保护区、数组越界访问
 */
void MemManage_Handler(void)     { FAULT_RESET(); }  // MemManage→系统复位

/*
 * BusFault — 总线错误
 * 触发源: 访问无效内存地址、Flash操作期间读取Flash、非法外设地址
 * 常见原因: 对未初始化外设的寄存器操作、Flash写入期间触发的中断读Flash
 */
void BusFault_Handler(void)      { FAULT_RESET(); }  // BusFault→系统复位

/*
 * UsageFault — 用法错误
 * 触发源: 未定义指令、除零、未对齐访问、协处理器访问等
 * Cortex-M3中需通过SCB->CCR使能除零/未对齐陷阱才会触发此异常
 */
void UsageFault_Handler(void)    { FAULT_RESET(); }  // UsageFault→系统复位

/*
 * SVC — 系统服务调用（Supervisor Call）
 * 由SVC指令触发，通常用于RTOS的系统调用（如FreeRTOS的vPortSVCHandler）
 * Bootloader不使用RTOS，如果触发SVC说明程序有bug。
 * 处理: halt等待调试器（不复位，保留现场便于调试）
 */
void SVC_Handler(void)           { while(1) __WFI(); }  // SVC→halt

/*
 * DebugMon — 调试监控异常
 * 仅在调试模式下触发（如断点、数据观察点）
 * 正常运行时不会进入此Handler。
 */
void DebugMon_Handler(void)      { while(1) __WFI(); }  // DebugMon→halt

/*
 * PendSV — 可挂起系统调用（Pendable Service Call）
 * 用于RTOS上下文切换（如FreeRTOS的xPortPendSVHandler）
 * Bootloader不使用RTOS，触发PendSV说明程序有bug。
 */
void PendSV_Handler(void)        { while(1) __WFI(); }  // PendSV→halt

/*
 * SysTick — 系统滴答定时器中断
 * 每1ms触发一次（由systick_config()配置）
 * 调用delay_decrement()全局递减计数器，供delay_1ms()等函数使用。
 * 注意: Bootloader中使用delay()循环延时(不依赖SysTick)，
 *       但保留SysTick Handler供可能的库函数调用。
 */
void SysTick_Handler(void)
{
    delay_decrement();  // 递减全局毫秒计数器（定义在systick.c中）
}
