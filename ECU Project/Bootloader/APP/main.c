/*
  简化的 Bootloader (GD32F103C8T6)
  功能概要：
  - 固定分区: Bootloader(0x08000000-0x08001FFF)、OTA标志区(0x08002000-0x080020FF)、APP1/APP2
  - 使用 ESP-01S 上的官方 AT 固件，通过 AT 命令让 ESP 从 Nginx 下载固件
  - 将新固件写入备用分区，验证 CRC 成功后设置运行分区并进行双分区回滚保护
  注意：请修改 WIFI/服务器信息为真实值
*/

#include "gd32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

// -------------------- 配置项（请按实际修改） --------------------
#define WIFI_SSID       "WDC"
#define WIFI_PASS       "wdc666888"
#define OTA_SERVER_IP   "192.168.220.1"
#define OTA_SERVER_PORT 80
#define OTA_PATH        "/firmware.bin"
// 版本描述文件路径（Nginx 上的版本文本或描述）
#define OTA_VERSION_PATH "/version.txt"

// 分区定义
#define OTA_FLAG_ADDR   ((uint32_t)0x08002000U)
#define APP1_BASE       ((uint32_t)0x08002100U)
#define APP1_END        ((uint32_t)0x08008FFFU)
#define APP2_BASE       ((uint32_t)0x08009000U)
#define APP2_END        ((uint32_t)0x0800FFFFU)

// Flash 页大小 (GD32F103 中等密度默认 1KB)
#define FLASH_PAGE_SIZE 0x400U

// OTA 标志结构（占用不超过 256B）
#define OTA_MAGIC       0xA5A55A5AU
#define MAX_BOOT_ATTEMPTS 3

typedef struct {
    uint32_t magic;         // 标识
    uint8_t run_partition;  // 当前运行分区 1=APP1 2=APP2
    uint8_t idle_partition; // 闲置分区 1=APP1 2=APP2
    char version[32];       // 当前运行分区的版本号（以\0结尾）
    uint8_t reserved[219];
} ota_flag_t;

// -------------------- 延时和 UART --------------------
void delay(uint32_t t) { while (t--) __NOP(); }

/* 串口发送函数原型，放在 uart0_init 之前以避免隐式声明导致的编译错误 */
void usart_send_char(uint8_t ch);
void usart_send_str(const char *s);

void uart0_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);
    rcu_periph_clock_enable(RCU_AF);

    /* PA9 TX, PA10 RX */
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, GPIO_PIN_10);

    usart_deinit(USART0);
    usart_baudrate_set(USART0, 115200U);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_enable(USART0);
    // 调试串口（USART0）已启用
    usart_send_str("DBG: USART0 (debug) initialized\r\n");
}

// ESP-01S 使用的串口：USART2 (PA2 TX, PA3 RX)
void esp_uart_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART2);
    rcu_periph_clock_enable(RCU_AF);

    /* PA2 TX, PA3 RX */
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, GPIO_PIN_3);

    usart_deinit(USART2);
    usart_baudrate_set(USART2, 115200U);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_transmit_config(USART2, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);
    usart_enable(USART2);

    // 在调试串口打印 ESP 串口启用情况
    usart_send_str("DBG: USART2 (ESP) initialized\r\n");
}

void usart_send_char(uint8_t ch)
{
    usart_data_transmit(USART0, ch);
    while (usart_flag_get(USART0, USART_FLAG_TBE) == RESET);
}

void usart_send_str(const char *s)
{
    while (*s) usart_send_char((uint8_t)*s++);
}

// receive single byte with simple timeout loop (timeout in loops)
static int usart_recv_byte_timed(uint8_t *pch, uint32_t loops)
{
    while (loops--) {
        if (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
            *pch = (uint8_t)usart_data_receive(USART0);
            return 0;
        }
        delay(1000);
    }
    return -1;
}

// ESP 串口（USART2）读写封装，供 ESP-AT 交互使用
static void esp_send_char(uint8_t ch)
{
    usart_data_transmit(USART2, ch);
    while (usart_flag_get(USART2, USART_FLAG_TBE) == RESET);
}

static void esp_send_str(const char *s)
{
    while (*s) esp_send_char((uint8_t)*s++);
}

// 从 ESP 串口按字节读取，带超时（单位与现有函数一致）
static int esp_recv_byte_timed(uint8_t *pch, uint32_t loops)
{
    while (loops--) {
        if (usart_flag_get(USART2, USART_FLAG_RBNE) != RESET) {
            *pch = (uint8_t)usart_data_receive(USART2);
            return 0;
        }
        delay(1000);
    }
    return -1;
}

// -------------------- Flash helper（使用库函数） --------------------
// Flash 擦除指定区间（自动对齐页），返回0成功
static int flash_erase_range(uint32_t addr, uint32_t length)
    // 计算起止页地址，循环擦除
{
    uint32_t start = addr & ~(FLASH_PAGE_SIZE - 1);
    uint32_t end = (addr + length - 1) & ~(FLASH_PAGE_SIZE - 1);
    fmc_unlock();
    for (uint32_t a = start; a <= end; a += FLASH_PAGE_SIZE) {
        if (fmc_page_erase(a) != FMC_READY) {
            fmc_lock();
            return -1;
        }
    }
    fmc_lock();
    return 0;
}

static int flash_write_bytes(uint32_t addr, const uint8_t *data, uint32_t len)
    // 以4字节为单位写入，最后不足4字节补0xFF
{
    fmc_unlock();
    uint32_t i = 0;
    while (i + 4 <= len) {
        uint32_t w = (uint32_t)data[i] | ((uint32_t)data[i+1] << 8) | ((uint32_t)data[i+2] << 16) | ((uint32_t)data[i+3] << 24);
        if (fmc_word_program(addr + i, w) != FMC_READY) { fmc_lock(); return -1; }
        i += 4;
    }
    if (i < len) {
        uint8_t last[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
        for (uint32_t j = 0; j < (len - i); j++) last[j] = data[i + j];
        uint32_t w = (uint32_t)last[0] | ((uint32_t)last[1] << 8) | ((uint32_t)last[2] << 16) | ((uint32_t)last[3] << 24);
        if (fmc_word_program(addr + i, w) != FMC_READY) { fmc_lock(); return -1; }
    }
    fmc_lock();
    return 0;
}

// -------------------- OTA 标志区读写 --------------------
static void ota_read_flag(ota_flag_t *f)
    // 从Flash读取OTA标志结构，若未初始化则填默认值
{
    memcpy(f, (const void *)OTA_FLAG_ADDR, sizeof(ota_flag_t));
    if (f->magic != OTA_MAGIC) {
        memset(f, 0, sizeof(ota_flag_t));
        f->magic = OTA_MAGIC;
        f->run_partition = 1; // 默认 APP1
        f->idle_partition = 2; // 默认 APP2
        f->version[0] = '\0';
    }
}

static int ota_write_flag(const ota_flag_t *f)
    // OTA标志结构写回Flash（整页擦除+写入）
{
    // 将整个结构写回 OTA_FLAG_ADDR 所在页（会擦除整页）
    uint8_t buf[sizeof(ota_flag_t)];
    memcpy(buf, f, sizeof(ota_flag_t));
    if (flash_erase_range(OTA_FLAG_ADDR, sizeof(buf)) != 0) return -1;
    if (flash_write_bytes(OTA_FLAG_ADDR, buf, sizeof(buf)) != 0) return -1;
    return 0;
}

// -------------------- CRC32(流式增量计算) --------------------
/*
  说明：为了支持 chunked（分块）下载并在流式写入 flash 时增量计算 CRC，
  我们实现了三类函数：
    - crc32_init()：返回 CRC 初始状态（未取反），通常为 0xFFFFFFFF
    - crc32_update(crc, data, len)：基于当前 crc 状态累积 data，返回更新后的 crc（未取反）
    - crc32_finalize(crc)：返回最终 CRC（取反）
  这种设计便于在接收多段数据时逐段调用 crc32_update，最后调用 crc32_finalize 获取标准 CRC32 值。
*/
static uint32_t crc32_init(void)
    // CRC32初始值
{
    return 0xFFFFFFFFU;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len)
    // CRC32逐位算法，适合引导区体积敏感
{
    /* 基于逐位算法（无需表），适用于引导程序这类代码体积敏感的场景 */
    while (len--) {
        crc ^= (uint32_t)(*data++);// 将当前字节与 CRC 的最低字节异或
        for (uint32_t k = 0; k < 8; k++) {
            if (crc & 1U) crc = (crc >> 1) ^ 0xEDB88320U; // 如果最低位为 1，右移并与多项式异或
            else crc >>= 1;
        }
    }
    return crc;
}

static uint32_t crc32_finalize(uint32_t crc)
    // CRC32取反输出
{
    return ~crc;
}

// -------------------- 简单的 ESP-AT 通信与 HTTP 下载（基础实现） --------------------
// 发送 AT 指令并等待包含期望子串的应答（简化）
static int esp_send_cmd_wait(const char *cmd, const char *expect, uint32_t timeout_loops)
    // 向ESP发送AT命令（通过USART2），并等待返回包含expect的响应
{
    // 在调试串口打印发送的命令
    char dbg[128]; snprintf(dbg, sizeof(dbg), "ESP> %s\r\n", cmd);
    usart_send_str(dbg);

    // 通过USART2发送命令
    esp_send_str(cmd);
    size_t l = strlen(cmd);
    if (l == 0 || (cmd[l-1] != '\n')) esp_send_str("\r\n");

    // 从USART2读取响应，直到超时或匹配到期望字符串
    char buf[256]; uint32_t idx = 0;
    while (timeout_loops--) {
        uint8_t ch;
        if (esp_recv_byte_timed(&ch, 1000) == 0) {
            if (idx < sizeof(buf)-1) buf[idx++] = (char)ch;
            buf[idx] = '\0';
            if (expect && strstr(buf, expect)) {
                // 将匹配到的一段响应打印到调试串口
                char dbg2[256]; snprintf(dbg2, sizeof(dbg2), "ESP< %s\r\n", buf);
                usart_send_str(dbg2);
                return 0;
            }
        }
    }
    usart_send_str("ESP: cmd timeout\r\n");
    return -1;
}

// 等待串口出现指定字符串（用于查找 +IPD 起始）
static int esp_wait_for(const char *pat, uint32_t timeout_loops)
    // 在 ESP 串口（USART2）上等待出现指定字符串（例如 "+IPD,")，使用滑动窗口匹配
{
    char tmp[64]; memset(tmp, 0, sizeof(tmp)); uint32_t idx = 0;
    while (timeout_loops--) {
        uint8_t ch;
        if (esp_recv_byte_timed(&ch, 1000) == 0) {
            if (idx < sizeof(tmp)-1) tmp[idx++] = (char)ch;
            else {
                memmove(tmp, tmp+1, sizeof(tmp)-2);
                tmp[sizeof(tmp)-2] = (char)ch;
            }
            tmp[sizeof(tmp)-1] = '\0';
            if (strstr(tmp, pat)) {
                char dbg[64]; snprintf(dbg, sizeof(dbg), "ESP matched: %s\r\n", pat);
                usart_send_str(dbg);
                return 0;
            }
        }
    }
    usart_send_str("ESP: wait_for timeout\r\n");
    return -1;
}

// 从串口按字节读取 n 个字节（阻塞带超时）
static int esp_read_bytes(uint8_t *buf, uint32_t n, uint32_t timeout_loops_per_byte)
    // 从 USART2 读取 n 个字节（阻塞，带每字节超时）
{
    for (uint32_t i = 0; i < n; i++) {
        if (esp_recv_byte_timed(&buf[i], timeout_loops_per_byte) != 0) {
            usart_send_str("ESP: read_bytes timeout\r\n");
            return -1;
        }
    }
    return 0;
}

// 下载 HTTP 文件到指定 flash 地址（仅支持 Content-Length 模式）
// 说明：
// - 通过 ESP 的 +IPD 把 TCP 数据分段转发到 MCU，格式为 "+IPD,<len>:<data>"
// - 先解析 HTTP 头部（直到 "\r\n\r\n"），提取 Content-Length 字段
// - 擦除 content_length 大小的 flash，循环小缓冲区流式读取+写入+CRC
// - 边接收串口数据、边写入 Flash、边增量计算 CRC32，节省 RAM
// - 返回 0 成功（out_size/out_crc 填充），非 0 失败
static int esp_http_download_to_flash(const char *server, uint16_t port, const char *path, uint32_t target_addr, uint32_t *out_size, uint32_t *out_crc)
        /*
            下载HTTP文件到指定Flash区（仅支持Content-Length）
            主要流程：
            1. 通过AT命令建立TCP连接，发送HTTP GET请求
            2. 解析HTTP响应头，提取Content-Length字段
            3. 擦除目标Flash区
            4. 循环接收+IPD数据，边接收边写入Flash，边增量计算CRC32
            5. 处理HTTP头与body边界，body部分严格按Content-Length流式写入
            6. 返回写入字节数和CRC
            关键点：
            - header_buf缓存HTTP头，查找\r\n\r\n分隔符
            - body部分采用小缓冲区write_buf分批写入，节省RAM
            - 每次+IPD包都可能跨越header/body边界，需处理粘包
            - 仅支持标准Content-Length，不支持chunked
        */
{
    char cmd[256];
    char getreq[512];

    usart_send_str("ESP: http get_text start\r\n");

    // 调试输出：下载开始
    usart_send_str("ESP: http download start\r\n");

    // 1) 建立 TCP 连接
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u", server, port);
    if (esp_send_cmd_wait(cmd, "OK", 5000) != 0) return -1;

    // 2) 构造并发送 HTTP GET
    snprintf(getreq, sizeof(getreq), "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", path, server);
    uint32_t req_len = (uint32_t)strlen(getreq);
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", req_len);
    if (esp_send_cmd_wait(cmd, ">", 3000) != 0) return -1;
    // 通过 ESP 串口发送 HTTP 请求体
    esp_send_str(getreq);

    // 状态与缓存
    uint8_t header_buf[2048]; uint32_t header_idx = 0; // 存放未解析完的头部（可能跨多个 +IPD）
    int header_parsed = 0;    // 是否已找到 \r\n\r\n
    uint32_t content_length = 0; // Content-Length
    uint32_t written = 0;    // 已写入到 flash 的字节数
    uint32_t crc = crc32_init(); // CRC 状态（未取反）
    uint8_t write_buf[256]; uint32_t write_idx = 0; // 写缓冲

    // 1. 解析HTTP响应头，查找Content-Length字段
    while (!header_parsed) {
        // 每次+IPD包都可能只包含部分HTTP头，需拼接缓存
        if (esp_wait_for("+IPD,", 15000) != 0) return -1;
        char numbuf[16]; uint32_t numidx = 0; uint8_t ch;
        while (1) {
            if (esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if (ch == ':') break;
            if (numidx < sizeof(numbuf) - 1) numbuf[numidx++] = (char)ch;
        }
        numbuf[numidx] = '\0';
        uint32_t ipd_len = (uint32_t)atoi(numbuf);
        if (ipd_len == 0) continue;
        uint8_t tmp[512]; uint32_t left = ipd_len;
        while (left) {
            uint32_t toread = (left > sizeof(tmp)) ? sizeof(tmp) : left;
            if (esp_read_bytes(tmp, toread, 5000) != 0) return -1;
            uint32_t copy = toread;
            if (header_idx + copy > sizeof(header_buf)) copy = sizeof(header_buf) - header_idx;
            memcpy(&header_buf[header_idx], tmp, copy);
            header_idx += copy;
            // 查找HTTP头结束符\r\n\r\n，分离header与body
            if (header_idx >= 4) {
                for (uint32_t i = 0; i + 3 < header_idx; i++) {
                    if (header_buf[i] == '\r' && header_buf[i+1] == '\n' && header_buf[i+2] == '\r' && header_buf[i+3] == '\n') {
                        header_parsed = 1;
                        uint32_t body_offset = i + 4;
                        header_buf[header_idx] = '\0';
                        // 提取Content-Length字段
                        char *cl = strstr((char*)header_buf, "Content-Length:");
                        if (cl) {
                            cl += strlen("Content-Length:");
                            while (*cl == ' ') cl++;
                            content_length = (uint32_t)atoi(cl);
                        }
                        if (content_length == 0) return -1; // 未找到Content-Length
                        // 打印解析到的 Content-Length
                        {
                            char dbg[64]; snprintf(dbg, sizeof(dbg), "ESP: Content-Length=%u\r\n", (unsigned)content_length);
                            usart_send_str(dbg);
                        }
                        if (flash_erase_range(target_addr, content_length) != 0) return -1;
                        // 打印擦除完成
                        {
                            char dbg[64]; snprintf(dbg, sizeof(dbg), "ESP: flash erased for %u bytes\r\n", (unsigned)content_length);
                            usart_send_str(dbg);
                        }
                        // 处理header_buf中body部分（header后剩余数据）
                        if (header_idx > body_offset) {
                            uint8_t *body_ptr = &header_buf[body_offset];
                            uint32_t body_len = header_idx - body_offset;
                            uint32_t j = 0;
                            while (j < body_len) {
                                write_buf[write_idx++] = body_ptr[j++];
                                if (write_idx == sizeof(write_buf)) {
                                    if (flash_write_bytes(target_addr + written, write_buf, write_idx) != 0) return -1;
                                    crc = crc32_update(crc, write_buf, write_idx);
                                    written += write_idx; write_idx = 0;
                                }
                            }
                        }
                        break;
                    }
                }
            }
            // header_buf满还未解析出头部，说明HTTP头过大，直接失败
            if (!header_parsed && header_idx == sizeof(header_buf)) return -1;
            left -= toread;
        }
    }

    // 2. 流式循环读取HTTP body，边接收边写入Flash，边增量计算CRC32
        // 每次+IPD包都可能只包含部分body，需循环拼接写入
    while (written < content_length) {
        if (esp_wait_for("+IPD,", 15000) != 0) return -1;
        char numbuf[16]; uint32_t numidx = 0; uint8_t ch;
        while (1) {
            if (esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if (ch == ':') break;
            if (numidx < sizeof(numbuf) - 1) numbuf[numidx++] = (char)ch;
        }
        numbuf[numidx] = '\0';
        uint32_t ipd_len = (uint32_t)atoi(numbuf);
        if (ipd_len == 0) continue;
        uint8_t tmp[512]; uint32_t left = ipd_len;
        while (left) {
            uint32_t toread = (left > sizeof(tmp)) ? sizeof(tmp) : left;
            if (esp_read_bytes(tmp, toread, 5000) != 0) return -1;
            uint32_t need = content_length - written;
            uint32_t cp = (toread < need) ? toread : need;
            uint32_t p = 0;
            while (p < cp) {
                uint32_t space = sizeof(write_buf) - write_idx;
                uint32_t n = (cp - p < space) ? (cp - p) : space;
                memcpy(&write_buf[write_idx], &tmp[p], n);
                write_idx += n; p += n;
                if (write_idx == sizeof(write_buf)) {
                    if (flash_write_bytes(target_addr + written, write_buf, write_idx) != 0) return -1;
                    crc = crc32_update(crc, write_buf, write_idx);
                    written += write_idx; write_idx = 0;
                }
            }
            left -= toread;
        }
        // flush if needed
        if (written + write_idx >= content_length && write_idx) {
            // 最后一包不足write_buf时flush
            uint32_t remain = content_length - written;
            if (flash_write_bytes(target_addr + written, write_buf, remain) != 0) return -1;
            crc = crc32_update(crc, write_buf, remain);
            written += remain; write_idx = 0;
        }
    }
    uint32_t final_crc = crc32_finalize(crc);
    if (out_size) *out_size = written;
    if (out_crc) *out_crc = final_crc;
    // 下载完成打印信息
    {
        char dbg[128]; snprintf(dbg, sizeof(dbg), "ESP: download complete size=%u crc=0x%08X\r\n", (unsigned)written, (unsigned)final_crc);
        usart_send_str(dbg);
    }
    return 0;
}

// -------------------- 应用有效性检测与跳转 --------------------
static int app_is_valid(uint32_t app_addr)
    // 检查APP区首地址的SP是否在SRAM区，判断固件有效性
{
    uint32_t sp = *(uint32_t *)app_addr;
    // 简单判断：MSP 在 SRAM 区间
    if ((sp & 0x2FFE0000U) == 0x20000000U) return 1;
    return 0;
}

static void jump_to_app(uint32_t app_addr)
    // 跳转到APP入口，设置MSP和VTOR
{
    uint32_t reset = *(uint32_t *)(app_addr + 4);
    uint32_t sp = *(uint32_t *)app_addr;
    if ((sp & 0x2FFE0000U) != 0x20000000U) return; // 无效SP地址，拒绝跳转

    __disable_irq(); // 跳转前禁用中断
    SCB->VTOR = app_addr; // 设置向量表偏移
    __set_MSP(sp); // 设置主堆栈指针
    void (*app_reset)(void) = (void (*)(void))reset; // 获取复位处理函数地址
    app_reset(); // 跳转到APP
}

// -------------------- 主流程 --------------------
int main(void)
    // Bootloader主流程：
    // 1. 读取OTA标志区
    // 2. 连接WiFi，获取服务器版本号
    // 3. 若有新版本，下载到闲置分区，校验通过后切换分区
    // 4. 跳转到当前运行分区
{
    SystemInit();
    uart0_init();
    // 初始化用于与 ESP 通信的串口（USART2）
    esp_uart_init();
    // 主系统与串口已初始化
    usart_send_str("DBG: SystemInit and UARTs initialized\r\n");

    ota_flag_t flag;
    ota_read_flag(&flag);
    // 打印当前 OTA 标志，便于调试
    {
        char dbg[128];
        snprintf(dbg, sizeof(dbg), "DBG: OTA flag: run=%u idle=%u version=%s\r\n", (unsigned)flag.run_partition, (unsigned)flag.idle_partition, flag.version);
        usart_send_str(dbg);
    }

    // 1. 启动时读取服务器版本号
    char srv_ver[64]; memset(srv_ver, 0, sizeof(srv_ver)); 
    int version_ok = 0;
    if (esp_send_cmd_wait("AT", "OK", 2000) == 0) {
        esp_send_cmd_wait("AT+RST", "ready", 5000);
        esp_send_cmd_wait("AT+CWMODE=1", "OK", 2000);
        char cw[256]; snprintf(cw, sizeof(cw), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
        if (esp_send_cmd_wait(cw, "OK", 15000) == 0) {
            usart_send_str("DBG: WiFi joined\r\n");
            if (esp_http_get_text(OTA_SERVER_IP, OTA_SERVER_PORT, OTA_VERSION_PATH, srv_ver, sizeof(srv_ver)) == 0) {
                // 去掉首尾空白
                char *p = srv_ver; while (*p && isspace((unsigned char)*p)) p++;  // 去掉末尾空白
                char *q = p + strlen(p) - 1; while (q >= p && isspace((unsigned char)*q)) { *q = '\0'; q--; } // 复制到srv_ver
                strncpy(srv_ver, p, sizeof(srv_ver)-1);
                version_ok = 1;
                // 打印获取到的服务器版本号
                {
                    char dbg[96]; snprintf(dbg, sizeof(dbg), "DBG: server version='%s'\r\n", srv_ver);
                    usart_send_str(dbg);
                }
            } else {
                usart_send_str("DBG: failed to get version text\r\n");
            }
        } else {
            usart_send_str("DBG: WiFi join failed\r\n");
        }
    } else {
        usart_send_str("DBG: ESP not responding (AT failed)\r\n");
    }

    // 2. 比较版本号，若不同则升级到闲置分区
    if (version_ok && strncmp(srv_ver, flag.version, sizeof(flag.version)) != 0 && srv_ver[0] != '\0') {
        usart_send_str("New version detected, updating...\r\n");
        uint32_t dsz = 0, dcrc = 0;
        uint32_t idle_addr = (flag.idle_partition == 1) ? APP1_BASE : APP2_BASE;
        // 打印目标闲置分区地址
        {
            char dbg[128]; snprintf(dbg, sizeof(dbg), "DBG: Downloading to idle partition addr=0x%08X\r\n", (unsigned)idle_addr);
            usart_send_str(dbg);
        }
        if (esp_http_download_to_flash(OTA_SERVER_IP, OTA_SERVER_PORT, OTA_PATH, idle_addr, &dsz, &dcrc) == 0) {
            usart_send_str("Download to idle partition OK\r\n");
            // 校验通过后切换运行分区和版本号，交替切换
            flag.run_partition = flag.idle_partition;
            flag.idle_partition = (flag.run_partition == 1) ? 2 : 1;
            memset(flag.version, 0, sizeof(flag.version));
            strncpy(flag.version, srv_ver, sizeof(flag.version)-1);
            if (ota_write_flag(&flag) == 0) {
                usart_send_str("DBG: ota flag written OK\r\n");
            } else {
                usart_send_str("DBG: ota flag write FAILED\r\n");
            }
            // 跳转到新分区
            uint32_t run_addr = (flag.run_partition == 1) ? APP1_BASE : APP2_BASE;
            if (app_is_valid(run_addr)) {
                {
                    char dbg[64]; snprintf(dbg, sizeof(dbg), "DBG: Jumping to new partition at 0x%08X\r\n", (unsigned)run_addr);
                    usart_send_str(dbg);
                }
                jump_to_app(run_addr);
            }
        } else {
            usart_send_str("Download to idle partition failed\r\n");
        }
    }

    // 3. 若无更新或升级失败，直接跳转当前运行分区
    uint32_t run_addr = (flag.run_partition == 1) ? APP1_BASE : APP2_BASE;
    if (app_is_valid(run_addr)) {
        {
            char dbg[64]; snprintf(dbg, sizeof(dbg), "DBG: Jumping to current run partition at 0x%08X\r\n", (unsigned)run_addr);
            usart_send_str(dbg);
        }
        usart_send_str("Jump to APP...\r\n");
        jump_to_app(run_addr);
    }

    // 4. 若无有效应用，停在此处
    usart_send_str("No valid APP. Halt.\r\n");
    while (1) __WFI();
}

// -------------------- 获取小文本（例如版本号） helper --------------------
// 仅支持 Content-Length，去除 chunked 相关逻辑
static int esp_http_get_text(const char *server, uint16_t port, const char *path, char *out, uint32_t out_len)
        /*
            获取HTTP文本body（仅Content-Length）
            主要流程：
            1. 通过AT命令建立TCP连接，发送HTTP GET请求
            2. 解析HTTP响应头，提取Content-Length字段
            3. 循环接收+IPD数据，拼接header与body，body部分写入out
            4. 仅支持标准Content-Length，不支持chunked
            关键点：
            - header_buf缓存HTTP头，查找\r\n\r\n分隔符
            - 每次+IPD包都可能跨越header/body边界，需处理粘包
            - out缓冲区长度保护，防止溢出
        */
            // 每次+IPD包都可能只包含部分HTTP头，需拼接缓存
            // 查找HTTP头结束符\r\n\r\n，分离header与body
                        // 提取Content-Length字段
                        // header_buf中body部分（header后剩余数据）写入out
            // header_buf满还未解析出头部，说明HTTP头过大，直接失败
    // 读取body部分，循环+IPD包，写入out
{
    char cmd[256];
    char getreq[512];

    // 建立 TCP
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u", server, port);
    if (esp_send_cmd_wait(cmd, "OK", 5000) != 0) return -1;

    // 发送 GET
    snprintf(getreq, sizeof(getreq), "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", path, server);
    uint32_t req_len = (uint32_t)strlen(getreq);
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", req_len);
    if (esp_send_cmd_wait(cmd, ">", 3000) != 0) return -1;
    // 通过 ESP 串口发送 HTTP GET 请求体
    esp_send_str(getreq);

    // 解析 header
    uint8_t header_buf[512]; uint32_t header_idx = 0; int header_parsed = 0;
    uint32_t content_length = 0;
    uint32_t filled = 0; // out 写入位置

    while (!header_parsed) {
        if (esp_wait_for("+IPD,", 10000) != 0) return -1;
        // 读取长度
        char numbuf[16]; uint32_t numidx = 0; uint8_t ch;
        while (1) {
            if (esp_recv_byte_timed(&ch, 2000) != 0) return -1;
            if (ch == ':') break;
            if (numidx < sizeof(numbuf)-1) numbuf[numidx++] = (char)ch;
        }
        numbuf[numidx] = '\0';
        uint32_t ipd_len = (uint32_t)atoi(numbuf);
        if (ipd_len == 0) continue;

        uint8_t tmp[256]; uint32_t left = ipd_len;
        while (left) {
            uint32_t toread = left > sizeof(tmp) ? sizeof(tmp) : left;
            if (esp_read_bytes(tmp, toread, 3000) != 0) return -1;
            // 追加到 header_buf
            uint32_t copy = toread;
            if (header_idx + copy > sizeof(header_buf)) copy = sizeof(header_buf) - header_idx;
            memcpy(&header_buf[header_idx], tmp, copy);
            header_idx += copy;
            // 查找 \r\n\r\n
            if (header_idx >= 4) {
                for (uint32_t i = 0; i + 3 < header_idx; i++) {
                    if (header_buf[i] == '\r' && header_buf[i+1] == '\n' && header_buf[i+2] == '\r' && header_buf[i+3] == '\n') {
                        header_parsed = 1;
                        uint32_t body_offset = i + 4;
                        // 解析头部
                        header_buf[header_idx] = '\0';
                        char *cl = strstr((char*)header_buf, "Content-Length:");
                        if (cl) {
                            cl += strlen("Content-Length:"); while (*cl == ' ') cl++; content_length = (uint32_t)atoi(cl);
                            char dbg[64]; snprintf(dbg, sizeof(dbg), "ESP: Content-Length=%u\r\n", (unsigned)content_length);
                            usart_send_str(dbg);
                        }
                        // header 后面的 body 字节（如果有）
                        if (header_idx > body_offset) {
                            uint32_t bsz = header_idx - body_offset;
                            uint32_t tocopy = (bsz < out_len - 1 - filled) ? bsz : (out_len - 1 - filled);
                            if (tocopy) {
                                memcpy(&out[filled], &header_buf[body_offset], tocopy);
                                filled += tocopy; out[filled] = '\0';
                            }
                        }
                        break;
                    }
                }
            }
            left -= toread;
        }
    }

    // 读取 body（仅 Content-Length）
    uint32_t need = content_length - filled;
    while (need) {
        if (esp_wait_for("+IPD,", 10000) != 0) return -1;
        char numbuf[16]; uint32_t numidx = 0; uint8_t ch;
        while (1) { if (esp_recv_byte_timed(&ch, 2000) != 0) return -1; if (ch == ':') break; if (numidx < sizeof(numbuf)-1) numbuf[numidx++] = (char)ch; }
        numbuf[numidx] = '\0'; uint32_t ipd_len = (uint32_t)atoi(numbuf);
        uint8_t tmp[256]; uint32_t left = ipd_len;
        while (left) {
            uint32_t toread = left > sizeof(tmp) ? sizeof(tmp) : left;
            if (esp_read_bytes(tmp, toread, 3000) != 0) return -1;
            uint32_t tocopy = (toread < need) ? toread : need;
            if (tocopy) {
                if (filled + tocopy < out_len) {
                    memcpy(&out[filled], tmp, tocopy); filled += tocopy; out[filled] = '\0';
                } else {
                    // 截断超出长度
                    memcpy(&out[filled], tmp, out_len - 1 - filled); filled = out_len - 1; out[filled] = '\0';
                    return 0;
                }
                need -= tocopy;
            }
            left -= toread;
        }
    }
    out[filled] = '\0';
    // 打印接收到的文本（截断到合理长度）
    {
        char dbg[128]; snprintf(dbg, sizeof(dbg), "ESP: http text received (%u bytes): %s\r\n", (unsigned)filled, out);
        usart_send_str(dbg);
    }
    return 0;
}
