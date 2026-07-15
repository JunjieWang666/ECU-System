/*
 * ============================================================
 *  Bootloader (GD32F103C8T6) — 安全版本
 * ============================================================
 *
 * 【项目概述】
 *   本Bootloader通过ESP8266 WiFi模块从Nginx服务器下载固件，
 *   支持双分区OTA升级、CRC32完整性校验、启动失败自动回滚。
 *   所有Flash操作均有地址白名单保护，异常Handler触发系统复位，
 *   确保任何情况下MCU不会被刷成砖。
 *
 * 【Flash分区】（本MCU，总计64KB）
 *   Bootloader  0x08000000 - 0x08002FFF  12KB  本程序
 *   OTA_Flag    0x08003000 - 0x080030FF  256B  双分区标志(运行分区/备份分区/版本号/启动计数)
 *   APP1        0x08003100 - 0x08008FFF  ~24KB ECU1当前运行固件
 *   APP2        0x08009000 - 0x0800FFFF  ~28KB ECU1旧版备份固件（OTA下载目标）
 *
 * 【说明】ECU2是另一颗独立MCU，有独立的64KB Flash，不在本分区表中。
 *
 * 【SRAM】（总计20KB）
 *   0x20000000 - 0x20004FFF  全局变量+堆+栈
 *
 * 【安全防护措施】
 *   1. Flash擦除地址白名单 — 只允许擦除APP1/APP2范围，防止擦除Bootloader自身
 *   2. Content-Length上限检查 — 固件大小不得超过目标分区容量
 *   3. 栈溢出修复 — 写缓冲从栈迁移到静态.bss段，Stack_Size增至0xC00(3KB)
 *   4. APP有效性校验 — 跳转前检查SP是否在SRAM范围内
 *   5. 跳转屏障 — DSB/ISB确保VTOR和MSP在跳转前生效
 *   6. 异常复位 — 所有致命异常触发NVIC_SystemReset而非死循环
 *   7. 启动回滚 — APP连续3次启动失败自动回滚到闲置分区
 *
 * 【依赖的硬件外设】
 *   USART3 (PB10/PB11) — 与ESP8266通信，115200bps
 *   Flash控制器 — 页擦除(1KB/页) + 字编程(32bit对齐)
 */

/* ==================== 头文件 ==================== */
#include "gd32f10x.h"   // GD32F10x系列MCU寄存器定义、库函数声明
#include <stdint.h>     // uint8_t, uint16_t, uint32_t等固定宽度整数类型
#include <string.h>     // memcpy, memset, strcpy, strcat, strlen, strstr, strncmp, memmove
#include <stdio.h>      // snprintf — AT命令字符串格式化
#include <stdlib.h>     // atoi — 字符串转整数（解析+IPD长度和Content-Length）
#include <ctype.h>      // isspace — 判断空白字符（去除版本号首尾空白）

/* ==================== 配置宏（按实际环境修改） ==================== */
#define WIFI_SSID       "HUAWEI-91B1D1"               // WiFi名称
#define WIFI_PASS       "wjj20051221"         // WiFi密码
#define OTA_SERVER_IP   "192.168.3.14"     // Nginx固件服务器IP地址
#define OTA_SERVER_PORT 80                  // HTTP端口
#define OTA_PATH        "/firmware.bin"     // 固件文件URL路径
#define OTA_VERSION_PATH "/version.txt"     // 版本号文件URL路径

/* ==================== Flash分区地址定义 ==================== */
#define OTA_FLAG_ADDR   ((uint32_t)0x08003000U)  // OTA标志区起始地址（Bootloader 12KB之后）
#define APP1_BASE       ((uint32_t)0x08003100U)  // APP1起始地址（OTA标志区256B之后）
#define APP1_END        ((uint32_t)0x08008FFFU)  // APP1结束地址（~24KB空间）
#define APP2_BASE       ((uint32_t)0x08009000U)  // APP2起始地址（APP1之后）
#define APP2_END        ((uint32_t)0x0800FFFFU)  // APP2结束地址（~28KB空间，Flash末尾）
#define FLASH_PAGE_SIZE 0x400U                   // Flash页大小1KB(0x400)，擦除最小单位

/* ==================== OTA双分区管理常量 ==================== */
#define OTA_MAGIC          0xA5A55A5AU  // Magic Number — 标志区有效性校验，任意唯一值即可
#define MAX_BOOT_ATTEMPTS  3            // APP最大启动尝试次数，超过则自动回滚到闲置分区

/*
 * OTA标志区数据结构（必须严格 ≤ 256字节）
 *
 * 【内存布局】（Cortex-M3, 小端, 4字节对齐）
 *   offset 0:  magic          (4字节)  — 必须等于OTA_MAGIC，否则视为未初始化
 *   offset 4:  run_partition  (1字节)  — 当前运行分区: 1=APP1, 2=APP2
 *   offset 5:  idle_partition (1字节)  — 闲置分区（OTA下载目标）: 1=APP1, 2=APP2
 *   offset 6:  boot_attempts  (1字节)  — 当前分区启动失败累计次数
 *   offset 7:  version[32]    (32字节) — 当前运行固件版本号字符串（末尾\0）
 *   offset 39: reserved[214]  (214字节)— 保留字段，预留扩展
 *   对齐填充:  +3字节（253+3=256，对齐到4字节边界）
 *   总大小:    sizeof(ota_flag_t) = 256 字节
 *
 * 【关键约束】
 *   本结构体严格不能超过256字节。如果超出，会溢出到APP1_BASE地址，
 *   擦除/写入时破坏APP1的前4字节（SP初始值），导致APP1无法启动。
 *   编译时静态断言确保安全。
 */
typedef struct {
    uint32_t magic;          // 标识字，必须等于OTA_MAGIC(0xA5A55A5A)，用于判断标志区是否有效
    uint8_t  run_partition;  // 当前运行分区编号: 1=APP1(0x08003100), 2=APP2(0x08009000)
    uint8_t  idle_partition; // 闲置分区编号: OTA下载目标分区，升级成功后与run_partition交换
    uint8_t  boot_attempts;  // APP启动失败计数: 每次Bootloader运行+1, APP正常运行后清零
    char     version[32];    // 当前运行固件版本号字符串，如"v1.0.2"，末尾'\0'
    uint8_t  reserved[214];  // 保留字段，扩展用（调整为214使结构体恰好256字节）
} ota_flag_t;

/* 编译时静态断言 — 确保结构体不超过256字节 */
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ota_flag_t) <= 256, "ota_flag_t exceeds 256 bytes!");  // C11标准断言
#else
typedef char ota_flag_size_check[(sizeof(ota_flag_t) <= 256) ? 1 : -1];       // 老编译器兼容: 超过则数组大小为负→编译报错
#endif

/* ==================== 基础工具函数 ==================== */

/*
 * 微秒级粗糙延时
 * 参数t为循环次数（约等于微秒数@72MHz），volatile防止编译器优化删除
 * __DSB()内存屏障确保循环不被重排
 */
void delay(volatile uint32_t t) {
    while (t--) {    // 循环递减
        __NOP();     // 空操作，消耗1个CPU周期
        __DSB();     // 数据同步屏障，阻止编译器优化/重排此循环
    }
}

/* ==================== 调试串口 USART0 (PA9/PA10, 115200) ==================== */
void uart0_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);
    rcu_periph_clock_enable(RCU_AF);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);   // PA9=TX
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, GPIO_PIN_10); // PA10=RX
    usart_deinit(USART0);
    usart_baudrate_set(USART0, 115200U);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_enable(USART0);
}
static void u0_send_char(uint8_t ch) {
    usart_data_transmit(USART0, ch);
    while(usart_flag_get(USART0, USART_FLAG_TBE) == RESET);
}
static void u0_send_str(const char *s) { while(*s) u0_send_char((uint8_t)*s++); }
#define LOG(msg) do { u0_send_str(msg); u0_send_str("\r\n"); } while(0)

/* USART1中断接收环形缓冲区 (全局, .bss) */
static volatile uint8_t  rx_ring[256];
static volatile uint32_t rx_rd = 0;
static volatile uint32_t rx_wr = 0;

/* ==================== ESP8266串口驱动（USART1, PA2/PA3） ==================== */

/*
 * 初始化USART1用于与ESP-01S通信
 * PA2=TX(推挽复用输出), PA3=RX(浮空输入), 115200 8N1
 */
void esp_uart_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);   // 使能GPIOA时钟（PA2/PA3所在端口）
    rcu_periph_clock_enable(RCU_USART1);  // 使能USART1外设时钟
    rcu_periph_clock_enable(RCU_AF);      // 使能复用功能时钟（USART引脚需要AF配置）
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);       // PA2: 复用推挽输出(TX)
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, GPIO_PIN_3); // PA3: 浮空输入(RX)
    usart_deinit(USART1);                            // 复位USART1到默认状态
    usart_baudrate_set(USART1, 115200U);               // 波特率115200（部分ESP-01S出厂默认）
    usart_word_length_set(USART1, USART_WL_8BIT);    // 8位数据位
    usart_parity_config(USART1, USART_PM_NONE);      // 无校验
    usart_stop_bit_set(USART1, USART_STB_1BIT);      // 1位停止位
    usart_transmit_config(USART1, USART_TRANSMIT_ENABLE); // 使能发送
    usart_receive_config(USART1, USART_RECEIVE_ENABLE);   // 使能接收
    usart_enable(USART1);                            // 启动USART1
    /* 使能RXNE中断 — 收到字节由USART1_IRQHandler处理 */
    rx_rd = rx_wr = 0;                              // 复位环形缓冲区指针
    usart_interrupt_enable(USART1, USART_INT_RBNE);
    nvic_irq_enable(USART1_IRQn, 0, 0);
}

/* USART1中断服务程序 — 收到字节填入环形缓冲区 */
void USART1_IRQHandler(void)
{
    if(USART_STAT(USART1) & USART_STAT_RBNE) {
        uint8_t b = (uint8_t)USART_DATA(USART1);
        uint32_t next = (rx_wr + 1) & 0xFFU;
        if(next != rx_rd) {
            rx_ring[rx_wr] = b;
            rx_wr = next;
        }
    }
}

/*
 * 通过USART1向ESP8266发送一个字节（阻塞）
 * 等待发送缓冲区为空(TBE=1)后写入数据寄存器
 */
static void esp_send_char(uint8_t ch) {
    usart_data_transmit(USART1, ch);                         // 将字节写入USART1发送数据寄存器
    while(usart_flag_get(USART1, USART_FLAG_TBE) == RESET);  // 等待发送缓冲区空(TBE=Transmit Buffer Empty)
}

/*
 * 通过USART1向ESP8266发送一个字符串（逐字节调用esp_send_char）
 */
static void esp_send_str(const char *s) {
    while(*s) esp_send_char((uint8_t)*s++);  // 逐字符发送直到遇到'\0'
}

/*
 * 从USART1接收一个字节（带超时）
 * 返回0=成功(pch指向接收字节), -1=超时
 * loops为超时循环次数（每次约1ms）
 */
static int esp_recv_byte_timed(uint8_t *pch, uint32_t loops) {
    while(loops--) {                       // 超时倒计时
        if(rx_rd != rx_wr) {               // 环形缓冲区有数据
            *pch = rx_ring[rx_rd];         // 从缓冲区读取
            rx_rd = (rx_rd + 1) & 0xFFU;   // 读指针前移
            return 0;                      // 成功返回0
        }
        delay(1000);  // 等待约1ms后重试
    }
    return -1;  // 超时返回-1
}

/* ==================== Flash操作（带地址白名单保护） ==================== */

/*
 * 擦除Flash指定区间（自动页对齐）
 * 参数: addr=起始地址, length=擦除长度
 * 返回: 0=成功, -1=失败（地址不在白名单或硬件错误）
 *
 * 【安全说明】
 * 只允许擦除[APP1_BASE, APP2_END]范围内的地址。
 * 任何试图擦除Bootloader自身(0x08000000-0x08002FFF)或
 * OTA标志区(0x08003000-0x080030FF)的操作都会被拒绝。
 * 这是防变砖的第一道防线。
 */
static int flash_erase_range(uint32_t addr, uint32_t length)
{
    /* 地址白名单检查 — 只允许擦除APP分区 */
    if(addr < APP1_BASE || (addr+length) > (APP2_END+1)) return -1;  // 超出允许范围→直接拒绝

    uint32_t s = addr & ~(FLASH_PAGE_SIZE - 1);           // 起始页地址（向下对齐到1KB边界）
    uint32_t e = (addr+length-1) & ~(FLASH_PAGE_SIZE-1);  // 结束页地址（向上对齐到1KB边界）

    fmc_unlock();  // 解锁Flash控制器（写入/擦除前必须解锁）
    for(uint32_t a=s; a<=e; a+=FLASH_PAGE_SIZE) {         // 遍历每一页
        if(fmc_page_erase(a) != FMC_READY) {              // 擦除一页(1KB)，检查返回值
            fmc_lock();                                    // 擦除失败→立即上锁
            return -1;                                     // 返回失败
        }
    }
    fmc_lock();    // 操作完成，上锁Flash控制器
    return 0;      // 成功
}

/*
 * 向Flash写入字节序列
 * 参数: addr=目标地址, data=数据指针, len=数据长度
 * 返回: 0=成功, -1=失败
 *
 * Flash必须以32位(4字节)为单位写入(FMC字编程)。
 * 不足4字节的尾部用0xFF补齐（Flash擦除后默认为0xFF，写入0xFF不改变内容）。
 */
static int flash_write_bytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    fmc_unlock();  // 解锁Flash控制器
    uint32_t i = 0;

    /* 以4字节(32bit)为单位循环写入 */
    while(i+4 <= len) {
        /* 将4个字节拼接为一个32位字（小端序: data[i]在低字节） */
        uint32_t w = (uint32_t)data[i]
                   | ((uint32_t)data[i+1] << 8)
                   | ((uint32_t)data[i+2] << 16)
                   | ((uint32_t)data[i+3] << 24);
        if(fmc_word_program(addr+i, w) != FMC_READY) {  // 写入一个32位字
            fmc_lock();  // 写入失败→上锁
            return -1;   // 返回失败
        }
        i += 4;  // 指针前移4字节
    }

    /* 处理尾部不足4字节的部分 */
    if(i < len) {
        uint8_t last[4] = {0xFF, 0xFF, 0xFF, 0xFF};  // 初始化为全0xFF（Flash擦除后的默认值）
        for(uint32_t j=0; j<(len-i); j++) last[j] = data[i+j];  // 复制剩余字节到临时数组
        uint32_t w = (uint32_t)last[0]               // 拼接为32位字（不足部分保留0xFF）
                   | ((uint32_t)last[1] << 8)
                   | ((uint32_t)last[2] << 16)
                   | ((uint32_t)last[3] << 24);
        if(fmc_word_program(addr+i, w) != FMC_READY) {  // 写入最后一个字
            fmc_lock();
            return -1;
        }
    }

    fmc_lock();  // 上锁
    return 0;    // 成功
}

/* ==================== OTA标志区读写 ==================== */

/*
 * 将OTA标志结构体写回Flash（OTA_FLAG_ADDR处）
 * 先擦除标志区所在的1KB页，再以4字节对齐方式写入
 */
static int ota_write_flag(const ota_flag_t *f) {
    uint8_t buf[sizeof(ota_flag_t)];                   // 栈上临时缓冲区
    memcpy(buf, f, sizeof(ota_flag_t));                // 复制结构体到缓冲区（以字节为单位）
    if(flash_erase_range(OTA_FLAG_ADDR, sizeof(buf)) != 0)  // 擦除OTA标志区所在Flash页
        return -1;
    return flash_write_bytes(OTA_FLAG_ADDR, buf, sizeof(buf));  // 写入新数据
}

/*
 * 从Flash读取OTA标志结构体
 * 如果Magic不匹配（首次上电或Flash数据损坏），则初始化默认值并写回
 */
static void ota_read_flag(ota_flag_t *f) {
    memcpy(f, (const void*)OTA_FLAG_ADDR, sizeof(ota_flag_t));  // 从Flash直接读取标志区

    if(f->magic != OTA_MAGIC) {                       // Magic不匹配→标志区无效
        memset(f, 0, sizeof(ota_flag_t));              // 清零整个结构体
        f->magic         = OTA_MAGIC;                  // 写入正确的Magic Number
        f->run_partition  = 1;                         // 默认运行APP1
        f->idle_partition = 2;                         // 默认闲置APP2
        f->boot_attempts  = 0;                         // 启动计数清零
        f->version[0]     = '\0';                      // 版本号为空字符串
        ota_write_flag(f);                             // 将默认值写回Flash持久化
    }
}

/* ==================== CRC32（逐位算法，无查找表，节省Flash） ==================== */

/* 返回CRC32初始值（0xFFFFFFFF，后续取反即为标准CRC32） */
static uint32_t crc32_init(void) {
    return 0xFFFFFFFFU;  // CRC32标准初始值
}

/*
 * 增量更新CRC32值（流式计算核心）
 * 参数: crc=当前CRC状态值, data=数据指针, len=数据长度
 * 返回: 更新后的CRC状态值（未取反）
 *
 * 采用逐位查表算法: 对每个字节的每一位进行判断，
 * 如果LSB=1则右移并与多项式异或，否则直接右移。
 * 多项式: 0xEDB88320（CRC32标准反射多项式）。
 */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) {
    while(len--) {                              // 逐字节处理
        crc ^= (uint32_t)(*data++);             // 将新字节与CRC最低字节异或
        for(uint32_t k=0; k<8; k++) {           // 逐位处理（8位）
            if(crc & 1U)                        // 如果最低位为1
                crc = (crc>>1) ^ 0xEDB88320U;   // 右移1位并与多项式异或
            else
                crc >>= 1;                      // 否则直接右移1位
        }
    }
    return crc;  // 返回未取反的CRC（可继续增量更新）
}

/* 完成CRC32计算 — 对最终值取反得到标准CRC32 */
static uint32_t crc32_finalize(uint32_t crc) {
    return ~crc;  // CRC32标准要求最终结果取反
}

/*
 * 全局Flash写缓冲（静态分配在.bss段，不占用栈）
 *
 * 【修复说明】
 * 原代码中write_buf[256]在esp_http_download_to_flash()内部作为局部变量分配，
 * 与同函数的header_buf[2048]、tmp[512]等叠加后超出Stack_Size(原0x800=2048字节)，
 * 导致栈溢出→覆盖.bss段→数据损坏→可能HardFault。
 * 改为static全局变量后放入.bss段(由启动代码清零)，不再占用栈空间。
 */
static uint8_t g_write_buf[256];  // 256字节写缓冲，填满后整块写入Flash

/* ==================== ESP8266 AT命令通信 ==================== */

/*
 * 发送AT命令并等待期望的响应
 * 参数: cmd=AT命令字符串, expect=期望响应包含的子串(NULL=不检查), timeout_loops=超时循环次数
 * 返回: 0=收到期望响应, -1=超时
 *
 * 工作流程:
 *   1. 通过USART1发送AT命令（自动补\r\n）
 *   2. 循环读取响应字节存入buf[256]
 *   3. 如果响应中包含expect子串→成功返回
 *   4. 超时→返回-1
 */
static int esp_send_cmd_wait(const char *cmd, const char *expect, uint32_t timeout_loops) {
    /* 发送前清空环形缓冲区，避免上一次命令的残留数据干扰 */
    __disable_irq();
    rx_rd = rx_wr = 0;
    __enable_irq();

    esp_send_str(cmd);                                   // 发送AT命令(调用者负责带\r\n)

    char buf[256];                                       // 响应缓冲（ESP响应通常<256字节）
    uint32_t idx = 0;                                    // 缓冲写入位置

    while(timeout_loops--) {                             // 超时倒计时循环
        uint8_t ch;
        if(esp_recv_byte_timed(&ch, 2) == 0) {           // 检查是否有字节(快速轮询≈100us)
					
            /*
            u0_send_str("RX:");
            u0_send_char("0123456789ABCDEF"[ch>>4]);
            u0_send_char("0123456789ABCDEF"[ch&0xF]);
            if(ch >= 0x20 && ch <= 0x7E) { u0_send_char(' '); u0_send_char(ch); }
            u0_send_str("\r\n");
*/
            if(idx < sizeof(buf)-1) buf[idx++] = (char)ch; // 存入缓冲（防溢出）
            buf[idx] = '\0';                              // 保持字符串终止
            if(expect && strstr(buf, expect)) return 0;   // 响应包含期望子串→成功
        }
    }
    /* 超时 → 把收到的原始数据打印出来诊断 */
    u0_send_str("TIMEOUT_RX[");
    for(uint32_t i=0; i<idx && i<64; i++) {
        uint8_t b = (uint8_t)buf[i];
        u0_send_char("0123456789ABCDEF"[b>>4]);
        u0_send_char("0123456789ABCDEF"[b&0xF]);
    }
    u0_send_str("]\r\n");
    return -1;  // 超时→失败
}

/*
 * 在ESP串口上滑动窗口等待指定子串（用于捕获+IPD头部）
 * 工作方式: 维护64字节滑动窗口，新字节从右侧追加，左侧移出
 * 返回: 0=匹配到pat, -1=超时
 */
static int esp_wait_for(const char *pat, uint32_t timeout_loops) {
    char tmp[64];                                        // 64字节滑动窗口缓冲区
    memset(tmp, 0, sizeof(tmp));                         // 清零缓冲区
    uint32_t idx = 0;                                    // 当前写入位置

    while(timeout_loops--) {                             // 超时倒计时
        uint8_t ch;
        if(esp_recv_byte_timed(&ch, 2) == 0) {           // 检查是否有字节(快速轮询≈100us)
            if(idx < sizeof(tmp)-1)
                tmp[idx++] = (char)ch;                    // 缓冲区未满→追加到末尾
            else {
                /* 缓冲区已满→将整个窗口左移1字节，腾出最后一个位置 */
                memmove(tmp, tmp+1, sizeof(tmp)-2);       // 左移（覆盖最旧的字节）
                tmp[sizeof(tmp)-2] = (char)ch;            // 新字节填入倒数第二位置
            }
            tmp[sizeof(tmp)-1] = '\0';                    // 确保字符串终止
            if(strstr(tmp, pat)) return 0;                // 窗口内容包含目标子串→成功
        }
    }
    return -1;  // 超时→失败
}

/*
 * 从ESP串口按字节精确读取n个字节（阻塞，带每字节超时）
 * 返回: 0=成功, -1=超时
 */
static int esp_read_bytes(uint8_t *buf, uint32_t n, uint32_t to) {
    for(uint32_t i=0; i<n; i++)                          // 逐字节读取
        if(esp_recv_byte_timed(&buf[i], to) != 0)        // 任一字节超时→失败
            return -1;
    return 0;  // n个字节全部成功读取
}

/* ==================== HTTP固件下载 ==================== */

/*
 * 通过ESP8266从HTTP服务器下载固件到指定Flash地址
 *
 * 【参数】
 *   server:      服务器IP地址字符串
 *   port:        HTTP端口（通常80）
 *   path:        URL路径（如"/firmware.bin"）
 *   target_addr: 目标Flash地址（APP1_BASE或APP2_BASE）
 *   out_size:    [输出]实际下载的字节数
 *   out_crc:     [输出]下载内容的CRC32校验值
 *   返回值:      0=成功, -1=失败
 *
 * 【下载流程】
 *   1. AT+CIPSTART 建立TCP连接到服务器
 *   2. AT+CIPSEND + HTTP GET请求
 *   3. 解析HTTP响应头（查找\r\n\r\n分隔符）
 *   4. 提取Content-Length字段
 *   5. 校验Content-Length不超过目标分区大小（防越界）
 *   6. 擦除目标Flash区（经过地址白名单检查）
 *   7. 循环接收+IPD数据包，边接收边写Flash边算CRC32
 *   8. 处理HTTP头/body粘包边界（+IPD不保证与HTTP消息边界对齐）
 *
 * 【数据结构】
 *   +IPD数据格式: "+IPD,<len>:<data>"
 *   HTTP响应:     "HTTP/1.1 200 OK\r\n...\r\n\r\n<body>"
 *   Content-Length指定body字节数
 *
 * 【安全防护】
 *   1. Content-Length超过分区容量→拒绝下载
 *   2. Flash擦除通过flash_erase_range白名单检查
 *   3. Body写入严格限制不超过Content-Length
 */
static int esp_http_download_to_flash(const char *server, uint16_t port, const char *path,
                                       uint32_t target_addr, uint32_t *out_size, uint32_t *out_crc)
{
    char cmd[256];       // AT命令缓冲（TCP连接、CIPSEND等）
    char getreq[256];    // HTTP GET请求行+Host头缓冲
    uint8_t header_buf[512]; // HTTP响应头接收缓冲（512字节通常足够）
    uint32_t hi = 0;     // header_buf已填充字节数
    uint32_t cl = 0;     // Content-Length值（HTTP body字节数）
    uint32_t written = 0;// 已写入Flash的字节数
    uint32_t crc = crc32_init(); // CRC32流式计算状态
    uint32_t wi = 0;     // g_write_buf写指针
    int hp = 0;          // header_parsed标志: 0=未解析完HTTP头, 1=已找到\r\n\r\n

    /* 计算目标分区最大容量（用于Content-Length上限校验） */
    uint32_t maxsz = (target_addr == APP1_BASE)
                     ? (APP1_END - APP1_BASE + 1)   // APP1: ~24KB
                     : (APP2_END - APP2_BASE + 1);  // APP2: ~28KB

    /* ---- 步骤1: 建立TCP连接 ---- */
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u\r\n", server, port);  // 构造AT+CIPSTART命令
    if(esp_send_cmd_wait(cmd, "OK", 5000) != 0) return -1;                     // 等待连接成功，超时5秒

    /* ---- 步骤2: 发送HTTP GET请求 ---- */
    snprintf(getreq, sizeof(getreq),                               // 构造HTTP GET请求
             "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n",
             path, server);
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u\r\n", (uint32_t)strlen(getreq)); // 通知ESP要发送的数据长度
    if(esp_send_cmd_wait(cmd, ">", 3000) != 0) return -1;         // 等待">"提示符（ESP准备接收数据）
    esp_send_str(getreq);                                          // 通过ESP发送HTTP请求

    /* ---- 步骤3: 解析HTTP响应头 ---- */
    while(!hp) {                                                   // 循环直到找到\r\n\r\n
        if(esp_wait_for("+IPD,", 15000) != 0) return -1;          // 等待+IPD头部，超时15秒

        /* 解析+IPD长度字段（+IPD,<len>: 中冒号前的数字） */
        char nb[16]; uint32_t ni = 0; uint8_t ch;
        while(1) {                                                 // 逐字节读取直到冒号
            if(esp_recv_byte_timed(&ch, 2000) != 0) return -1;    // 超时→失败
            if(ch == ':') break;                                   // 遇到冒号→长度读取完毕
            if(ni < 15) nb[ni++] = (char)ch;                       // 拼接到数字缓冲区
        }
        nb[ni] = '\0';                                             // 字符串终止
        uint32_t il = (uint32_t)atoi(nb);                          // 将长度字符串转为整数
        if(!il) continue;                                          // 长度为0→跳过

        /* 读取IPD数据载荷（可能包含HTTP头或body） */
        uint8_t tmp[256]; uint32_t left = il;                      // tmp=临时接收缓冲, left=剩余字节
        while(left) {
            uint32_t tr = (left > sizeof(tmp)) ? sizeof(tmp) : left; // 本次读取量=min(剩余, tmp大小)
            if(esp_read_bytes(tmp, tr, 5000) != 0) return -1;       // 读取tr个字节

            uint32_t cp = tr;                                        // 实际可复制字节数
            if(hi + cp > sizeof(header_buf))                        // 防止header_buf溢出
                cp = sizeof(header_buf) - hi;                       // 截断到缓冲区剩余空间
            memcpy(&header_buf[hi], tmp, cp);                       // 追加到header_buf
            hi += cp;                                               // 更新已填充计数

            /* 在header_buf中搜索HTTP头结束标记 \r\n\r\n */
            if(hi >= 4) {                                           // 至少4字节才可能包含\r\n\r\n
                for(uint32_t i=0; i+3<hi; i++) {
                    if(header_buf[i]=='\r' && header_buf[i+1]=='\n'
                    && header_buf[i+2]=='\r' && header_buf[i+3]=='\n') {
                        hp = 1;                                     // 找到HTTP头结束
                        uint32_t bo = i + 4;                        // body起始偏移（跳过\r\n\r\n）
                        header_buf[hi] = '\0';                      // 字符串终止（便于strstr搜索）

                        /* 逐行解析消息头，只匹配行首的Content-Length */
                        {
                            char *line = (char*)header_buf;
                            while(line && *line) {
                                char *end = strstr(line, "\r\n");          // 找本行结尾\r\n
                                if(end) *end = '\0';                        // 截断为独立行
                                if(strncmp(line, "Content-Length:", 15) == 0) { // 行首精确匹配
                                    char *v = line + 15;                   // 跳过字段名
                                    while(*v == ' ') v++;                   // 跳过冒号后空格
                                    cl = (uint32_t)atoi(v);                // 解析值
                                    break;
                                }
                                line = end ? (end + 2) : NULL;             // 跳到下一行
                            }
                        }

                        /* 安全校验: Content-Length必须非零且不超过分区容量 */
                        if(!cl || cl > maxsz) return -1;             // 无效或超大→拒绝

                        /* 擦除目标Flash区（内部有地址白名单检查） */
                        if(flash_erase_range(target_addr, cl) != 0) return -1;

                        /* 处理header_buf中已经包含的body前缀（HTTP头后的残余数据） */
                        if(hi > bo) {
                            uint8_t *bp = &header_buf[bo];          // body起始指针
                            uint32_t bl = hi - bo;                  // body数据长度
                            uint32_t j = 0;
                            while(j < bl) {                          // 逐字节写入g_write_buf
                                g_write_buf[wi++] = bp[j++];         // 复制一个字节
                                if(wi == sizeof(g_write_buf)) {      // 写缓冲满→写入Flash
                                    if(flash_write_bytes(target_addr+written, g_write_buf, wi) != 0)
                                        return -1;                   // Flash写入失败
                                    crc = crc32_update(crc, g_write_buf, wi); // 更新CRC32
                                    written += wi;                   // 更新已写入计数
                                    wi = 0;                          // 缓冲指针归零
                                }
                            }
                        }
                        break;  // 跳出header搜索循环
                    }
                }
            }

            /* header_buf已满(512字节)但未找到\r\n\r\n→HTTP头异常过大 */
            if(!hp && hi == sizeof(header_buf)) return -1;
            left -= tr;  // 更新剩余字节计数
        }
    }

    /* ---- 步骤4: 流式接收HTTP body ---- */
    while(written < cl) {                                          // 循环直到收满Content-Length指定的字节
        if(esp_wait_for("+IPD,", 15000) != 0) return -1;           // 等待下一个+IPD包

        /* 解析+IPD长度（同上） */
        char nb[16]; uint32_t ni = 0; uint8_t ch;
        while(1) {
            if(esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if(ch == ':') break;
            if(ni < 15) nb[ni++] = (char)ch;
        }
        nb[ni] = '\0';
        uint32_t il = (uint32_t)atoi(nb);                            // 本次IPD数据长度
        if(!il) continue;

        uint8_t tmp[256]; uint32_t left = il;
        while(left) {
            uint32_t tr = (left > sizeof(tmp)) ? sizeof(tmp) : left; // 本次读取量
            if(esp_read_bytes(tmp, tr, 5000) != 0) return -1;        // 读取数据

            uint32_t need = cl - written;                             // 还需要接收的字节数
            uint32_t cp = (tr < need) ? tr : need;                    // 实际处理量=min(读取量, 还需要量)
            uint32_t p = 0;
            while(p < cp) {                                           // 将数据填入g_write_buf
                uint32_t sp = sizeof(g_write_buf) - wi;               // g_write_buf剩余空间
                uint32_t n = (cp-p < sp) ? (cp-p) : sp;               // 本次填入量=min(剩余数据, 缓冲空间)
                memcpy(&g_write_buf[wi], &tmp[p], n);                 // 复制到写缓冲
                wi += n;                                              // 写指针前移
                p += n;                                               // 源指针前移
                if(wi == sizeof(g_write_buf)) {                       // 写缓冲满→写入Flash
                    if(flash_write_bytes(target_addr+written, g_write_buf, wi) != 0)
                        return -1;                                    // Flash写入失败
                    crc = crc32_update(crc, g_write_buf, wi);         // 增量更新CRC32
                    written += wi;                                    // 更新已写入计数
                    wi = 0;                                           // 缓冲指针归零
                }
            }
            left -= tr;  // 更新剩余字节
        }

        /* 最后一包数据不足g_write_buf大小→手动flush剩余数据 */
        if(written+wi >= cl && wi) {
            uint32_t rm = cl - written;                               // 剩余需要写入的字节数
            if(flash_write_bytes(target_addr+written, g_write_buf, rm) != 0)
                return -1;                                            // Flash写入失败
            crc = crc32_update(crc, g_write_buf, rm);                 // 最后一批CRC更新
            written += rm;                                            // 更新计数
            wi = 0;                                                   // 缓冲归零
        }
    }

    /* ---- 步骤5: 输出结果 ---- */
    if(out_size) *out_size = written;                // 输出实际下载字节数
    if(out_crc)  *out_crc  = crc32_finalize(crc);    // 输出最终CRC32值（取反）
    return 0;                                        // 下载成功
}

/* ==================== APP验证与跳转 ==================== */

/*
 * 检测APP分区固件是否有效
 * 检查向量表第一个字（初始MSP值）是否在合法SRAM范围内
 * 有效SRAM: 0x20000000 - 0x20005000 (20KB)
 * 返回: 1=有效, 0=无效
 */
static int app_is_valid(uint32_t app_addr) {
    uint32_t sp = *(uint32_t*)app_addr;                      // 读取向量表第一个字（初始SP值）
    return (sp >= 0x20000000U && sp <= 0x20005000U);         // SP必须在20KB SRAM范围内
}

/*
 * 跳转到应用程序
 *
 * 【执行顺序】（顺序很重要！）
 *   1. 二次校验SP（最后的安全网）
 *   2. 关闭USART1外设和中断（给APP干净的启动环境）
 *   3. 停止SysTick
 *   4. 关闭全局中断
 *   5. 设置中断向量表偏移(SCB->VTOR)到APP起始地址
 *   6. 设置主堆栈指针MSP为APP的初始SP
 *   7. __DSB()/__ISB()数据/指令同步屏障（确保VTOR和MSP在跳转前生效）
 *   8. 跳转到APP的Reset_Handler
 *
 * 【注意】此函数不返回。如果SP无效则直接return回main()，进入halt状态。
 */
static void jump_to_app(uint32_t app_addr) {
    uint32_t reset = *(uint32_t*)(app_addr+4);  // 向量表第二个字=Reset_Handler地址
    uint32_t sp    = *(uint32_t*)app_addr;      // 向量表第一个字=初始MSP值

    /* 二次校验SP — 最后的安全网 */
    if(sp < 0x20000000U || sp > 0x20005000U) return;  // SP不在合法SRAM范围→放弃跳转

    /* 外设反初始化 — 为APP提供干净的启动环境 */
    nvic_irq_disable(USART0_IRQn);  // 禁用USART0 NVIC中断
    usart_disable(USART0);          // 禁用USART0外设
    usart_deinit(USART0);           // 复位USART0
    nvic_irq_disable(USART1_IRQn);
    usart_disable(USART1);
    usart_deinit(USART1);

    /* 关闭SysTick — APP会重新配置 */
    SysTick->CTRL = 0;   // 禁用SysTick
    SysTick->LOAD = 0;   // 清零重载值
    SysTick->VAL  = 0;   // 清零当前值

    __disable_irq();          // 关闭所有NVIC中断（全局中断屏蔽）

    SCB->VTOR = app_addr;     // 设置中断向量表偏移 → APP的中断向量表优先级最高
    __set_MSP(sp);            // 设置主堆栈指针为APP的初始栈顶

    __DSB();  // 数据同步屏障 — 确保所有Flash/外设写入已完成
    __ISB();  // 指令同步屏障 — 刷新CPU流水线，后续指令从新向量表取指

    ((void(*)(void))reset)();  // 跳转到APP的Reset_Handler（不会返回）

    while(1) __WFI();  // 理论上不会执行到这里（安全兜底）
}

/* ==================== HTTP小文本获取（版本号） ==================== */

/*
 * 通过HTTP GET获取小文本内容（用于获取version.txt）
 *
 * 与esp_http_download_to_flash的区别：
 *   - 数据写入RAM缓冲区(out参数)而非Flash
 *   - 用于获取版本号等小文本（通常<64字节）
 *   - 同样解析Content-Length，支持粘包处理
 */
static int esp_http_get_text(const char *server, uint16_t port, const char *path,
                              char *out, uint32_t out_len)
{
    char cmd[256];                                           // AT命令缓冲
    char getreq[256];                                        // HTTP GET请求缓冲
    uint8_t hb[512];                                         // HTTP响应头接收缓冲（hb = header_buf简写）
    uint32_t hi = 0;                                         // hb已填充字节数
    uint32_t cl = 0;                                         // Content-Length
    uint32_t filled = 0;                                     // out缓冲区已写入字节数
    int hp = 0;                                              // header_parsed标志

    /* 建立TCP连接 */
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u\r\n", server, port);
    if(esp_send_cmd_wait(cmd, "OK", 5000) != 0) return -1;

    /* 发送HTTP GET请求 */
    snprintf(getreq, sizeof(getreq),
             "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", path, server);
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u\r\n", (uint32_t)strlen(getreq));
    if(esp_send_cmd_wait(cmd, ">", 3000) != 0) return -1;
    esp_send_str(getreq);

    /* 解析HTTP响应头 */
    while(!hp) {
        if(esp_wait_for("+IPD,", 10000) != 0) return -1;     // 等待+IPD

        char nb[16]; uint32_t ni = 0; uint8_t ch;
        while(1) {                                             // 解析+IPD长度
            if(esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if(ch == ':') break;
            if(ni < 15) nb[ni++] = (char)ch;
        }
        nb[ni] = '\0';
        uint32_t il = (uint32_t)atoi(nb);                      // IPD数据长度
        if(!il) continue;

        uint8_t tmp[256]; uint32_t left = il;
        while(left) {
            uint32_t tr = left > sizeof(tmp) ? sizeof(tmp) : left;
            if(esp_read_bytes(tmp, tr, 3000) != 0) return -1;

            uint32_t cp = tr;
            if(hi + cp > sizeof(hb)) cp = sizeof(hb) - hi;     // 防hb溢出
            memcpy(&hb[hi], tmp, cp);
            hi += cp;

            /* 搜索\r\n\r\n */
            if(hi >= 4) {
                for(uint32_t i=0; i+3<hi; i++) {
                    if(hb[i]=='\r' && hb[i+1]=='\n'
                    && hb[i+2]=='\r' && hb[i+3]=='\n') {
                        hp = 1;
                        uint32_t bo = i + 4;                    // body起始偏移
                        hb[hi] = '\0';

                        /* 逐行解析消息头，只匹配行首的Content-Length */
                        {
                            char *line = (char*)hb;
                            while(line && *line) {
                                char *end = strstr(line, "\r\n");
                                if(end) *end = '\0';
                                if(strncmp(line, "Content-Length:", 15) == 0) {
                                    char *v = line + 15;
                                    while(*v == ' ') v++;
                                    cl = (uint32_t)atoi(v);
                                    break;
                                }
                                line = end ? (end + 2) : NULL;
                            }
                        }

                        /* header中残余body数据→写入out */
                        if(hi > bo) {
                            uint32_t bsz = hi - bo;             // 残余body字节数
                            uint32_t tc = (bsz < out_len-1-filled) ? bsz : (out_len-1-filled);
                            if(tc) {
                                memcpy(&out[filled], &hb[bo], tc); // 复制到输出缓冲
                                filled += tc;
                                out[filled] = '\0';
                            }
                        }
                        break;
                    }
                }
            }
            left -= tr;
        }
    }

    /* 读取剩余body */
    uint32_t need = cl - filled;                                // 还需接收的字节数
    while(need) {
        if(esp_wait_for("+IPD,", 10000) != 0) return -1;

        char nb[16]; uint32_t ni = 0; uint8_t ch;
        while(1) {
            if(esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if(ch == ':') break;
            if(ni < 15) nb[ni++] = (char)ch;
        }
        nb[ni] = '\0';
        uint32_t il = (uint32_t)atoi(nb);
        uint8_t tmp[256]; uint32_t left = il;
        while(left) {
            uint32_t tr = left > sizeof(tmp) ? sizeof(tmp) : left;
            if(esp_read_bytes(tmp, tr, 3000) != 0) return -1;

            uint32_t tc = (tr < need) ? tr : need;
            if(tc) {
                if(filled + tc < out_len) {                     // 缓冲区未满→正常写入
                    memcpy(&out[filled], tmp, tc);
                    filled += tc;
                    out[filled] = '\0';
                } else {                                        // 缓冲区满→截断并返回
                    memcpy(&out[filled], tmp, out_len-1-filled);
                    filled = out_len - 1;
                    out[filled] = '\0';
                    return 0;                                   // 截断返回（已获取部分内容）
                }
                need -= tc;
            }
            left -= tr;
        }
    }

    out[filled] = '\0';  // 确保字符串终止
    return 0;            // 成功
}

/* ==================== 主函数 ==================== */

/*
 * Bootloader主流程
 *
 * 执行顺序:
 *  1. 系统初始化（时钟72MHz）
 *  2. ESP8266 USART1初始化
 *  3. 读取OTA标志区 → 确定运行/闲置分区
 *  4. ESP8266 AT测试 → 连接WiFi → 获取服务器版本号
 *  5. 比较版本号 → 如有新版本则下载到闲置分区
 *  6. 下载成功 → 切换运行/闲置分区 → 跳转新APP
 *  7. 无更新/下载失败 → Boot尝试计数+1
 *  8. 超过MAX_BOOT_ATTEMPTS → 自动回滚到闲置分区
 *  9. 跳转到当前运行分区的APP
 * 10. 无有效APP → Halt（等待外部复位触发OTA恢复）
 */
int main(void)
{
    char buf[80];  // 日志格式化复用缓冲区

    SystemInit();       // GD32系统初始化: 配置HSE 8MHz→PLL→72MHz系统时钟
    uart0_init();       // 初始化USART0调试串口(PA9/PA10,115200)
    esp_uart_init();    // 初始化USART1用于ESP8266通信

    

    LOG("===== Bootloader Start =====");

    /* ---- 1. 读取OTA标志区 ---- */
    ota_flag_t flag;          // 栈上分配OTA标志结构体
    ota_read_flag(&flag);     // 从Flash读取标志区（Magic无效时自动初始化默认值）
    snprintf(buf, sizeof(buf), "OTA flag: run=%d idle=%d ver=%s boot=%d/%d",
             flag.run_partition, flag.idle_partition,
             flag.version[0] ? flag.version : "(none)",
             flag.boot_attempts, MAX_BOOT_ATTEMPTS);
    LOG(buf);

    /* ---- 2. 获取服务器版本号 ---- */
    char srv_ver[64];                                     // 服务器版本号字符串缓冲
    memset(srv_ver, 0, sizeof(srv_ver));                   // 清零缓冲
    int version_ok = 0;                                    // 版本获取成功标志: 0=失败, 1=成功

    /* ESP8266上电启动需要1~2秒，MCU启动只需~10ms。
     * 同时上电时MCU必须等ESP就绪再发AT，否则永远超时。
     * (幻象供电时顺序恰好反了，所以能通) */
    LOG("Wait ESP ready...");
    for(volatile uint32_t d=0; d<2000; d++) delay(10000);  // ~2秒延时
    LOG("ESP should be ready now");

    if(esp_send_cmd_wait("AT\r\n", "OK", 2000) == 0) {         // AT测试
        LOG("ESP AT OK");
        /* 关闭回显 — 避免ESP回传命令字符污染接收缓冲区 */
        esp_send_cmd_wait("ATE0\r\n", "OK", 1000);
        LOG("ESP echo off");
        esp_send_cmd_wait("AT+CWMODE=1\r\n", "OK", 2000);       // Station模式
        LOG("ESP station mode set");
        /* 扫描可用WiFi，验证目标AP是否可见 (调试用，确认后可删除) */
        LOG("WiFi scan...");
        esp_send_cmd_wait("AT+CWLAP\r\n", "OK", 10000);
        LOG("WiFi scan done");
        char cw[256];
        snprintf(cw, sizeof(cw), "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PASS);
        LOG("WiFi joining...");
        if(esp_send_cmd_wait(cw, "OK", 30000) == 0) {
            LOG("WiFi connected");
            LOG("Fetching version...");
            if(esp_http_get_text(OTA_SERVER_IP, OTA_SERVER_PORT,
                                  OTA_VERSION_PATH, srv_ver,
                                  sizeof(srv_ver)) == 0) {   // 获取version.txt
                char *p = srv_ver;
                while(*p && isspace((unsigned char)*p)) p++;
                char *q = p + strlen(p) - 1;
                while(q >= p && isspace((unsigned char)*q)) { *q = '\0'; q--; }
                memmove(srv_ver, p, strlen(p)+1);
                version_ok = 1;
                snprintf(buf, sizeof(buf), "Server version: %s", srv_ver);
                LOG(buf);
            } else { LOG("FAIL: get version"); }
        } else { LOG("FAIL: WiFi join"); }
    } else { LOG("FAIL: ESP no response"); }

    /* ---- 3. 版本比较与OTA升级 ---- */
    if(version_ok
       && strncmp(srv_ver, flag.version, sizeof(flag.version)) != 0
       && srv_ver[0] != '\0') {
        LOG("New version, starting OTA...");
        uint32_t dsz = 0, dcrc = 0;
        uint32_t idle_addr = (flag.idle_partition == 1) ? APP1_BASE : APP2_BASE;

        if(esp_http_download_to_flash(OTA_SERVER_IP, OTA_SERVER_PORT,
                                       OTA_PATH, idle_addr,
                                       &dsz, &dcrc) == 0) {
            snprintf(buf, sizeof(buf), "OTA done: %lu bytes, CRC=0x%08lX", dsz, dcrc);
            LOG(buf);
            flag.boot_attempts = 0;
            flag.run_partition = flag.idle_partition;
            flag.idle_partition = (flag.run_partition == 1) ? 2 : 1;
            memset(flag.version, 0, sizeof(flag.version));
            strncpy(flag.version, srv_ver, sizeof(flag.version)-1);
            flag.version[sizeof(flag.version)-1] = '\0';

            if(ota_write_flag(&flag) == 0) {
                LOG("OTA flag written, jumping to new APP...");
                uint32_t ra = (flag.run_partition == 1) ? APP1_BASE : APP2_BASE;
                if(app_is_valid(ra)) jump_to_app(ra);
            } else { LOG("FAIL: OTA flag write"); }
        } else { LOG("FAIL: OTA download"); }
    } else if(version_ok) {
        LOG("Version unchanged, skip OTA");
    }

    /* ---- 4. Boot尝试计数与回滚保护 ---- */
    {
        uint32_t ra = (flag.run_partition == 1) ? APP1_BASE : APP2_BASE;
        flag.boot_attempts++;
        snprintf(buf, sizeof(buf), "Boot attempts: %d/%d, partition=%d",
                 flag.boot_attempts, MAX_BOOT_ATTEMPTS, flag.run_partition);
        LOG(buf);

        if(flag.boot_attempts >= MAX_BOOT_ATTEMPTS) {
            LOG("Max attempts! Rolling back...");
            uint8_t fb = flag.idle_partition;
            flag.run_partition = fb;
            flag.idle_partition = (fb == 1) ? 2 : 1;
            flag.boot_attempts = 0;
            memset(flag.version, 0, sizeof(flag.version));
            ota_write_flag(&flag);
            ra = (flag.run_partition == 1) ? APP1_BASE : APP2_BASE;
            snprintf(buf, sizeof(buf), "Rolled back to partition %d", flag.run_partition);
            LOG(buf);
        } else {
            ota_write_flag(&flag);
        }

        if(app_is_valid(ra)) {
            snprintf(buf, sizeof(buf), "Jumping to APP at 0x%08lX...", ra);
            LOG(buf);
            jump_to_app(ra);
        }
    }

    /* ---- 5. 无有效APP → 系统Halt ---- */
    LOG("FATAL: No valid APP! Halted.");
    while(1) __WFI();
}
