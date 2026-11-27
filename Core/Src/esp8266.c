/*
 * esp8266.c —— ESP-01S AT 驱动
 *
 * 一次 AT 事务的固定形状：
 *    发 "AT+XXX\r\n" → 等 "OK"（或 "ERROR"/"FAIL"/">"）
 *
 * 【为什么每个函数都要超时】WiFi 连不上、模块重启、指令不被支持 —— 都可能一直不回。
 *   没有超时的 AT 驱动 = 一个能把整个系统卡死的定时炸弹。
 *
 * 【为什么等的时候要 vTaskDelay】esp_wait 在任务里跑，纯自旋会把低优先级任务饿死；
 *   每 5ms 让出一次 CPU，代价是回显延迟最多 5ms，换来系统不卡。
 */

#include "esp8266.h"
#include "usart.h"          /* huart3 */
#include "main.h"           /* HAL_GetTick / HAL_UART_Transmit */
#include "app_sync_uart.h"  /* uart_puts（AT 调试打印） */
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdio.h>

#define ESP_RING_SIZE   512u

static volatile uint8_t  s_ring[ESP_RING_SIZE];
static volatile uint16_t s_wr = 0;          /* 中断写 */
static volatile uint16_t s_rd = 0;          /* 任务读 */
static uint8_t  s_linked = 0;               /* TCP 是否已连上 */

/* AT 调试开关：1 = 每条指令失败时把原始回显打出来；跑通后改 0。
 * 排查「等不到 '>' / SEND OK」时，这个是唯一能看的东西。 */
#define ESP_DEBUG_AT   1
volatile uint8_t g_esp_rx_byte;              /* 中断写、回调读 → 必须 volatile */

/* ==================================================================
 * 串口接收环形缓冲：中断里写，任务里读
 * ================================================================== */
void Esp_RxByte(uint8_t b)
{
    uint16_t next = (uint16_t)((s_wr + 1u) & (ESP_RING_SIZE - 1u));

    if (next == s_rd)
    {
        /* 满了：丢**最旧**的一个再写。
         * 反过来（丢新字节）会把刚到的 "OK" 尾巴丢掉 —— 那正好是 esp_wait 要匹配的东西。 */
        s_rd = (uint16_t)((s_rd + 1u) & (ESP_RING_SIZE - 1u));
    }
    s_ring[s_wr] = b;
    s_wr = next;
}
static int esp_pop(uint8_t *b)
{
    if (s_rd == s_wr)
    {
        return 0;                           /* 空 */
    }
    *b  = s_ring[s_rd];
    s_rd = (uint16_t)((s_rd + 1u) & (ESP_RING_SIZE - 1u));
    return 1;
}
static void esp_flush(void)
{
    s_rd = s_wr;                            /* 重置缓冲区 */
}

/* ==================================================================
 * 等某个关键字出现
 *
 * 参数：
 *      const char *expect    : 期望出现的关键字（"OK" / ">" / "WIFI GOT IP" ...）
 *      uint32_t timeout_ms   : 最多等多久
 *
 * 返回：0 等到了；-1 模块报 ERROR/FAIL；-2 超时
 * ================================================================== */
static int esp_wait(const char *expect, uint32_t timeout_ms)
{
    char     buf[160];
    uint16_t n = 0;
    uint32_t t0 = HAL_GetTick();
    uint8_t  c;

    buf[0] = '\0';

    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        while (esp_pop(&c) != 0)
        {
            if (n >= (uint16_t)(sizeof(buf) - 1u))
            {
                /* 满了还没匹配到：丢掉前半、保留后半继续收（否则后面再来关键字永远匹配不到） */
                memmove(buf, &buf[sizeof(buf) / 2u], sizeof(buf) / 2u);
                n = (uint16_t)(sizeof(buf) / 2u);
                buf[n] = '\0';
            }
            buf[n] = (char)c;               /* 一直往后追加：关键字可能跨两次读 */
            n++;
            buf[n] = '\0';
            if (strstr(buf, expect) )//返回指向该位置的指针，找不到返回 `NULL`
            {
                return 0;
            }
            if (strstr(buf, "ERROR")  || strstr(buf, "FAIL") )
            {
#if (ESP_DEBUG_AT == 1)
                uart_puts("esp_wait err: ");  uart_puts(buf);  uart_puts("\r\n");
#endif
                return -1;
            }
            if (strstr(buf, "busy"))
            {
                /* 模块忙（busy s... / busy p...）：这条指令**已经被丢掉了**，
                 * 继续等它回 '>' 是白等 2 s。直接返回 -4，让调用方歇一下重发同一条。 */
                return -4;
            }
            if (strstr(buf, "CLOSED"))
            {
                s_linked = 0;               /* 模块主动上报断线：立刻让上层看到 */
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));       /* 让出 CPU，别把自己饿死别的任务 */
    }

#if (ESP_DEBUG_AT == 1)
    uart_puts("esp_wait fail: ");  uart_puts(expect);  uart_puts(" | ");
    uart_puts(buf);  uart_puts("\r\n");
#endif
    return -2;
}

/* ==================================================================
 * 发一条 AT 指令（自动补 \r\n）并等期望回显
 * ================================================================== */
static int esp_cmd(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    char buf[96];
    int  len;

    esp_flush();                            /* 先清残留，免得被上一条的回显骗到 */

    len = snprintf(buf, sizeof(buf), "%s\r\n", cmd);
    if (len <= 0 || len >= (int)sizeof(buf))
    {
        return -1;
    }

    if (HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)len, 200) != HAL_OK)
    {
        return -1;
    }

    return esp_wait(expect, timeout_ms);
}

/* ==================================================================
 * 初始化：确认在线、关回显、设为 Station 客户端模式
 *
 * 为什么关回显（ATE0）：不关的话每条指令会先原样回显一遍，
 *   esp_wait 可能在回显里看到 "OK" 之类的字样，造成误判。关掉最省事。
 * ================================================================== */
int Esp_Init(void)
{
    /* 上电后模块要 ~1s 才响应：重试 3 次，别一次判死 */
    {
        int k;
        int ok = -1;

        for (k = 0; k < 3; k++)
        {
            ok = esp_cmd("AT", "OK", 1000);
            if (ok == 0)
            {
                break;
            }
        }
        if (ok != 0)
        {
            return -2;                      /* 模块没反应：查 CH_PD、供电、波特率 */
        }
    }
    (void)esp_cmd("ATE0", "OK", 1000);      /* 关闭回显，老固件可能不支持，失败不算错 */
    if (esp_cmd("AT+CWMODE=1", "OK", 1000) != 0)
    {
        return -1;
    }
    return 0;
}

/* ==================================================================
 * 连 WiFi
 *
 * 注意：连接+DHCP 最长要 15 秒，超时给 20 秒。
 *      AT+CWJAP="wifi名","密码"
 *      回显是 "WIFI CONNECTED" → "WIFI GOT IP" → "OK"，等 "OK" 最保险。
 * ================================================================== */
int Esp_JoinAP(const char *ssid, const char *pwd)
{
    char cmd[160];                      /* SSID≤32 + 密码≤63 + 命令本身，96 装不下 */
    int  len;

    len = snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, pwd);
    if (len <= 0 || len >= (int)sizeof(cmd))
    {
        return -1;
    }

    return esp_cmd(cmd, "OK", 20000);
}

/* ==================================================================
 * 建立 TCP 连接（到 MQTT broker 的 1883 端口）
 * ================================================================== */
int Esp_TcpOpen(const char *host, uint16_t port)
{
    char cmd[96];
    int  len;

    (void)esp_cmd("AT+CIPMUX=0", "OK", 1000);   /* 单连接模式，失败不致命 */
    /* 先关掉可能还开着的旧连接：发送失败时 TCP 往往没真断，直接 CIPSTART 会得到
     * "ALREADY CONNECTED" → 每次都失败 → 永远连不上。关一次最省事。 */
    (void)esp_cmd("AT+CIPCLOSE", "OK", 2000);

    len = snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u", host, (unsigned)port);
    if (len <= 0 || len >= (int)sizeof(cmd))
    {
        return -1;
    }

    if (esp_cmd(cmd, "CONNECT", 8000) != 0)
    {
        return -1;
    }
    /* 有些固件 CONNECT 之后还跟一个 OK，不强制等 */
    (void)esp_wait("OK", 1000);

    s_linked = 1;
    return 0;
}

/* ==================================================================
 * 发一包（单次尝试）：AT+CIPSEND=<len> → 等 '>' → 发数据 → 等 "SEND OK"
 *
 * 这三步缺一不可：
 *   不等 '>' 就发数据，模块会把它当 AT 指令解析 → 回 ERROR；
 *   不等 "SEND OK" 就发下一条，前一条还没发完就被打断。
 *
 * ⚠️ 这里**不改 s_linked**：失败要不要判死，由外层 Esp_TcpSend 决定。
 * ================================================================== */
static int esp_tcp_send_once(const uint8_t *data, uint16_t len)
{
    char cmd[32];
    int  n;

    esp_flush();
    n = snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", (unsigned)len);
    if (n <= 0 || HAL_UART_Transmit(&huart3, (uint8_t *)cmd, (uint16_t)n, 200) != HAL_OK)
    {
        return -1;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)"\r\n", 2u, 200) != HAL_OK)
    {
        return -1;
    }

    if (esp_wait(">", 2000) != 0)           /* '>' 是模块在说"可以发了" */
    {
        return -2;
    }

    if (HAL_UART_Transmit(&huart3, (uint8_t *)data, len, 1000) != HAL_OK)
    {
        return -1;
    }

    if (esp_wait("SEND OK", 5000) != 0)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 对外：发一包（**失败重试一次**）
 *
 * 为什么值得重试：线上丢一两个字节是常态（噪声、别的中断抢占），
 *   一次 CIPSEND 失败并不代表 TCP 断了。直接判死 → 断开重连 → 又要 CWJAP 十几秒，
 *   代价远大于"清缓冲再发一遍"。
 * ================================================================== */
int Esp_TcpSend(const uint8_t *data, uint16_t len)
{
    int k;

    if (s_linked == 0)
    {
        return -3;                          /* 没连上，重试没意义 */
    }
    if (len == 0u || len > 2048u)
    {
        return -1;
    }

    for (k = 0; k < 3; k++)
    {
        int rc = esp_tcp_send_once(data, len);

        if (rc == 0)
        {
            /* 模块回 SEND OK 只代表数据进了 TCP 栈，还没真正发完。
             * 紧接着发下一条 CIPSEND，模块会回 busy s... 把命令丢掉 —— 这就是
             * 「connect 成功、补传第 2 条就死」的原因。所以每条之间留 50 ms。 */
            vTaskDelay(pdMS_TO_TICKS(50));
            return 0;
        }

        esp_flush();                        /* 清掉半截回显，下一轮重新同步 */
        vTaskDelay(pdMS_TO_TICKS(200));     /* busy / 丢字节：等模块缓过来再重发同一条 */
    }

    s_linked = 0;                           /* 三次都不行：当 TCP 断了，上层重连 */
    return -2;
}

void Esp_TcpClose(void)
{
    (void)esp_cmd("AT+CIPCLOSE", "OK", 2000);
    s_linked = 0;
}

int Esp_IsLinked(void)
{
    return (s_linked != 0) ? 1 : 0;
}

/* ==================================================================
 * 生成客户端 ID（第一次调用时算一次，之后直接用）
 *
 * 用芯片 96 位唯一 ID 的低 32 位：换一块板子就换一个 ID，
 * 不会和公共 broker 上的其他人撞；同时用它当 topic 后缀，
 * 浏览器按串口打印出来的那一行订阅。
 * ================================================================== */
const char *Esp_ClientId(void)
{
    static char    s_id[24];
    static uint8_t s_ready = 0;

    if (s_ready == 0u)
    {
        (void)snprintf(s_id, sizeof(s_id), "f407-%08lx", (unsigned long)HAL_GetUIDw0());
        s_ready = 1u;
    }
    return s_id;
}

/* ==================================================================
 * 在回显里找 "STATUS:" 后面的那个数字（AT+CIPSTATUS 的响应）
 *
 * 返回：0~5 状态码；-1 超时/没找到
 * 为什么要逐个字符比对而不是 strstr：我们需要的是数字本身，
 *   不是"有没有出现 STATUS:"。
 * ================================================================== */
static int esp_read_status(uint32_t timeout_ms)
{
    const char *key = "STATUS:";
    uint32_t    t0  = HAL_GetTick();
    uint8_t     c;
    uint8_t     cnt = 0;                    /* 已连续匹配了几个字符 */

    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        while (esp_pop(&c) != 0)
        {
            if (cnt < 7u)
            {
                if (c == (uint8_t)key[cnt])
                {
                    cnt++;
                }
                else
                {
                    cnt = (c == (uint8_t)key[0]) ? 1u : 0u;    /* 错位后重新找 'S' */
                }
            }
            else
            {
                return ((c >= '0') && (c <= '5')) ? (int)(c - '0') : -1;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return -1;
}

/* ==================================================================
 * 查 WiFi 是否连上 AP（一次 AT+CIPSTATUS，约 10 ms）
 *
 * 状态码（AT 指令手册）：0/1 = 无连接，2 = 拿到 IP，3 = 已建立连接，
 *                        4 = 断开，5 = 未连 AP
 * 返回：1 = 已连；0 = 未连；-1 = 查询失败（模块没响应）
 *
 * 为什么不用 AT+CWJAP?：它在"已连"时得先等满超时才换下一个关键字，
 *   一次查询白等 3 秒；断线重连一轮（查询 + CIPSTART）会被拖到 10 秒以上。
 * ================================================================== */
int Esp_IsWifiConnected(void)
{
    int st;

    esp_flush();
    if (HAL_UART_Transmit(&huart3, (uint8_t *)"AT+CIPSTATUS\r\n", 14u, 200) != HAL_OK)
    {
        return -1;
    }

    st = esp_read_status(1000u);
    if (st < 0)
    {
        return -1;
    }
    return ((st == 2) || (st == 3)) ? 1 : 0;
}
