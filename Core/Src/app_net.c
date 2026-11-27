/*
 * app_net.c —— WiFi + MQTT 上报
 *
 * 日志数据 / 实时数据 → 拼成 JSON → 手动打包 MQTT 报文 → USART3 发 AT 给 ESP01 → WiFi 发到 MQTT 服务器
 *
 * 【为什么优先级给 1】WiFi 断线时 AT 指令会阻塞几秒（CWJAP 等 20s）。
 *   优先级给最低，这 20 秒里采集/显示/协议照跑；给高了整块板子会像死机。
 *
 * 【为什么失败要往 Flash 里补】这是"断网缓存"的最小实现：
 *   数据每秒本来就写进日志（D7），联网只是"把已有数据搬出去"，
 *   所以断网时不需要额外缓存队列 —— 日志表就是缓存。
 */

#include "app_net.h"
#include "esp8266.h"
#include "app_log.h"        /* AppLog_ValidCount / AppLog_Get */
#include "app_display.h"    /* Display_GetLux10 / Display_GetValid */
#include "app_param.h"      /* AppParam_GetThresh（D10 起阈值归参数区） */
#include "app_sync_uart.h"  /* uart_puts */
#include "app_proto.h"      /* Proto_ErrStats（串口错误计数） */
#include "usart.h"          /* huart3 */
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* ==================================================================
 * MQTT 编码（只做 CONNECT 和 PUBLISH QoS0）
 *
 *  一条报文 = 固定头 + 剩余长度 + 变长头 + 负载
 * ================================================================== */
/*
 *	CONNECT报文	：
 * 	 		固定头	：0x10
 *			剩余长度	：
 *			变长头	：0x00 0x04 'M''Q''T''T'，0x04（版本3.1.1）， 0x02（clean session）， 0x00 0x3C（心跳60s）
 *			负载		：客户端 ID（2字节长度 + 字符串）
 */
static uint16_t mqtt_connect(uint8_t *out, const char *clientid)
{
    uint16_t cidlen = (uint16_t)strlen(clientid);
    uint16_t i = 0;
    uint16_t rl;

    /* 固定头 + 剩余长度 */
    out[i++] = 0x10; //报文类型：CONNECT
    rl = (uint16_t)(10u + 2u + cidlen); //变长头 10 + 客户端ID(2+len)
    if (rl > 127u)
    {
    	//单字节编码上限；超了要改多字节剩余长度，这里直接拒绝
        return 0;
    }
    out[i++] = (uint8_t)rl;

    /* 变长头*/
    out[i++] = 0x00; out[i++] = 0x04;	/* 后面字符串长度 */
    out[i++] = 'M';  out[i++] = 'Q';  out[i++] = 'T';  out[i++] = 'T'; /* 协议名字符串 */
    out[i++] = 0x04;                    /* 协议级别 4 = MQTT 3.1.1 */
    out[i++] = 0x02;                    /* 连接标志：clean session */
    out[i++] = 0x00; out[i++] = 0x3C;   /* keepalive 60 秒 */

    /* 负载 */
    out[i++] = (uint8_t)(cidlen >> 8);out[i++] = (uint8_t)(cidlen & 0xFFu);/* 后面字符串长度 */
    memcpy(&out[i], clientid, cidlen); /* 客户端ID字符串 */
    i = (uint16_t)(i + cidlen);

    return i;
}
/*
 *	PUBLISH报文	：
 * 	 		固定头	：0x30
 *			剩余长度	：
 *			变长头	：主题（2字节长度 + 字符串）
 *			负载		：发送数据（JSON）
 */
static uint16_t mqtt_publish(uint8_t *out, const char *topic,const uint8_t *payload, uint16_t plen)
{
    uint16_t tlen = (uint16_t)strlen(topic);
    uint16_t i = 0;
    uint16_t rl;

    /* 固定头 + 剩余长度 */
    out[i++] = 0x30;//报文类型：PUBLISH，QoS0
    rl = (uint16_t)(2u + tlen + plen);//变长头(2+tlen) + json数据长度
    if (rl > 127u)return 0;//超了直接拒绝
    out[i++] = (uint8_t)rl;

    out[i++] = (uint8_t)(tlen >> 8);
    out[i++] = (uint8_t)(tlen & 0xFFu);
    memcpy(&out[i], topic, tlen);
    i = (uint16_t)(i + tlen);

    memcpy(&out[i], payload, plen);
    i = (uint16_t)(i + plen);

    return i;
}

/* ==================================================================
 * 把一条记录组成 JSON，返回实际JSON长度
 *
 *	out		：{"lux":%u.%u,"thr":%u.%u,"alarm":%u,"logs":%u,"seq":%u,"bf":%u}
 *	lux		：光照数据（单位 lux）
 *	thr		：光照报警阈值（单位 lux）
 *	alarm	：报警标志（光照低于阈值报警）
 *	logs	：当前 Flash 日志里一共有多少条有效记录
 *	seq		：消息序列号
 *	bf		：补传标记（断网恢复后补发的历史日志/周期采集的实时数据）
 * ================================================================== */
static uint16_t build_json(char *out, uint16_t out_size, uint16_t lux10, uint16_t th10,uint8_t alarm, uint16_t seq, uint8_t bf)
{
    int n = snprintf(out, out_size,
                     "{\"lux\":%u.%u,\"thr\":%u.%u,\"alarm\":%u,\"logs\":%u,\"seq\":%u,\"bf\":%u}",
                     (unsigned)(lux10 / 10u), (unsigned)(lux10 % 10u),
                     (unsigned)(th10 / 10u),  (unsigned)(th10 % 10u),
                     (unsigned)alarm, (unsigned)AppLog_ValidCount(), (unsigned)seq,
                     (unsigned)bf);
    if (n <= 0)
    {
        return 0;
    }
    if (n >= (int)out_size)
    {
        n = (int)out_size - 1; /* 被截断时按实际写入长度返回，否则后面会越界读 */
    }
    return (uint16_t)n;
}

/* ==================================================================
 * 全量重连：ESP初始化 + 重连WiFi + TCP + MQTT
 * 只有WiFi掉线/模块异常才走这个，很慢
 * ================================================================== */
static int net_full_reconnect(uint8_t *buf)
{
    uint16_t n;

    uart_puts("net: full reconnect, esp init + join ap\r\n");
    if (Esp_Init() != 0)
    {
        uart_puts("net: esp init fail\r\n");
        return -1;
    }

    uart_puts("net: join ap...\r\n");
    if (Esp_JoinAP(ESP_WIFI_SSID, ESP_WIFI_PWD) != 0)
    {
        uart_puts("net: wifi fail\r\n");
        return -1;
    }

    uart_puts("net: tcp open...\r\n");
    if (Esp_TcpOpen(ESP_MQTT_HOST, ESP_MQTT_PORT) != 0)
    {
        uart_puts("net: tcp fail\r\n");
        return -1;
    }

    n = mqtt_connect(buf, Esp_ClientId());
    if (Esp_TcpSend(buf, n) != 0)
    {
        uart_puts("net: mqtt connect fail\r\n");
        Esp_TcpClose();
        return -1;
    }

    uart_puts("net: mqtt connected(full)\r\n");
    return 0;
}


/**
 * 轻量恢复：WiFi已经连上，只重建TCP，不初始化ESP、不重连WiFi
 * 只做 CIPSTART，不跑全套AT初始化
 */
static int net_retry_tcp_only(uint8_t *buf)
{
    uart_puts("net: try reopen tcp only\r\n");
    if (Esp_TcpOpen(ESP_MQTT_HOST, ESP_MQTT_PORT) != 0)
    {
        uart_puts("net: tcp reopen fail\r\n");
        Esp_TcpClose();
        return -1;
    }
    // TCP成功打开，直接发MQTT CONNECT
    uint16_t n = mqtt_connect(buf, Esp_ClientId());
    if (Esp_TcpSend(buf, n) != 0)
    {
        uart_puts("net: mqtt connect(tcp retry) fail\r\n");
        Esp_TcpClose();
        return -1;
    }
    uart_puts("net: mqtt reconnected(tcp only)\r\n");
    return 0;
}
/**
 * 做分级判断
 */
static int net_try_connect(uint8_t *buf)
{
    static uint8_t tcp_fail_cnt = 0;

    int wifi_sta = Esp_IsWifiConnected();
    if(wifi_sta == 1)
    {
        if(tcp_fail_cnt < 3)
        {
            int ret = net_retry_tcp_only(buf);
            if(ret == 0)
            {
                tcp_fail_cnt = 0;
                return 0;
            }
            tcp_fail_cnt ++;
            return -1;
        }
        else
        {
            uart_puts("net: tcp retry too many, force full reconnect\r\n");
            tcp_fail_cnt = 0;
            return net_full_reconnect(buf);
        }
    }
    else if(wifi_sta == 0)
    {
        tcp_fail_cnt = 0;
        return net_full_reconnect(buf);
    }
    else
    {
        // wifi_sta == -1，查询无应答，模块疑似卡死，直接全量重连
        uart_puts("net: wifi query err, full reconnect\r\n");
        tcp_fail_cnt = 0;
        return net_full_reconnect(buf);
    }
}

/* ==================================================================
 * 上报任务
 * ================================================================== */
static void Task_Net(void *argument)
{
    uint8_t  pkt[160];                  /* MQTT 报文输出缓冲 */
    char     js[96];                    /* JSON 缓冲 */
    char     topic[48];
    uint16_t seq = 0;
    uint16_t plen;
    uint16_t i;
    uint16_t cnt;
    uint16_t start;
    uint16_t th;                        /* 当前阈值 ×10（读一次，下面用两回） */

    (void)argument;

    (void)snprintf(topic, sizeof(topic), "stm32/%s/lux", Esp_ClientId());

    /* 把 topic 打出来：浏览器订阅时要一字不差地照抄这一行 */
    uart_puts("net: topic = ");
    uart_puts(topic);
    uart_puts("\r\n");

    for (;;)
    {
        /* --- 0. 串口错误计数（有变化才打）：ore3 涨 = ESP 回显被丢字节，publish 会失败 --- */
        {
            static uint32_t last_fe2 = 0, last_ore2 = 0, last_ore3 = 0;
            uint32_t fe2, ore2, ore3;

            Proto_ErrStats(&fe2, &ore2, &ore3);
            if ((fe2 != last_fe2) || (ore2 != last_ore2) || (ore3 != last_ore3))
            {
                char eb[64];

                last_fe2 = fe2;  last_ore2 = ore2;  last_ore3 = ore3;
                (void)snprintf(eb, sizeof(eb), "net: uart2 fe=%lu ore=%lu, uart3 ore=%lu\r\n",
                               (unsigned long)fe2, (unsigned long)ore2, (unsigned long)ore3);
                uart_puts(eb);
            }
        }

        /* --- 1. tcp没连上就先连（失败 5 秒后重试） --- */
        if (Esp_IsLinked() == 0)
        {
            if (net_try_connect(pkt) != 0)
            {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            /* --- 2. 刚恢复连接：补传最近 N 条日志（断网期间的数据） --- */
            cnt = AppLog_ValidCount();
            /* 从"最老的那条要补的"开始，按时间正序发 —— PC 上看到的时间线才是连续的 */
            start = (cnt > APP_NET_BACKFILL) ? (uint16_t)(cnt - APP_NET_BACKFILL) : 0u;
            for (i = 0; (i < APP_NET_BACKFILL) && ((uint16_t)(start + i) < cnt); i++)
            {
                LogRec_t rec;

                if (AppLog_Get((uint16_t)(start + i), &rec) != 0)
                {
                    break;
                }
                plen = build_json(js, sizeof(js), rec.lux10, rec.thresh10,
                                  (uint8_t)(rec.flags & 0x01u), rec.seq, 1u);
                plen = mqtt_publish(pkt, topic, (const uint8_t *)js, plen);
                if (plen == 0u)
                {
                    break;                  /* 报文超长（rc 不够），别发半条 */
                }

                if (Esp_TcpSend(pkt, plen) != 0)
                {
                    uart_puts("net: backfill break\r\n");
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(100));     /* 连发 10 条太快，模块会回 busy */
            }
            if (i > 0u)
            {
                uart_puts("net: backfill done\r\n");
            }
        }

        /* --- 3. 正常上报一条当前值 --- */
        th   = AppParam_GetThresh();        /* 阈值在参数区（D10），不在 Display 里 */
        plen = build_json(js, sizeof(js), (uint16_t)Display_GetLux10(), th,
                          (uint8_t)((Display_GetValid() != 0u &&
                                    Display_GetLux10() < (int)th) ? 1u : 0u),
                          seq, 0u);
        plen = mqtt_publish(pkt, topic, (const uint8_t *)js, plen);

        if (plen == 0u || Esp_TcpSend(pkt, plen) != 0)
        {
            uart_puts("net: publish fail\r\n");   /* 数据不会丢：日志里都有 */
            Esp_TcpClose();
        }
        else
        {
            seq++;
        }

        vTaskDelay(pdMS_TO_TICKS(APP_NET_PERIOD_MS));
    }
}

/* ==================================================================
 * 入口（App_Init 里最后调用）
 * ================================================================== */
void Net_Start(void)
{
    /* 挂上 USART3 的 1 字节接收中断：和 USART2 同一个套路 */
    if (HAL_UART_Receive_IT(&huart3, (uint8_t *)&g_esp_rx_byte, 1u) != HAL_OK)
    {
        uart_puts("net: uart3 arm fail\r\n");
        return;
    }

    xTaskCreate(Task_Net, "NET", 512, NULL, 1, NULL);   /* 栈 512 字：AT 缓冲 + snprintf */
    uart_puts("net task created\r\n");
}
