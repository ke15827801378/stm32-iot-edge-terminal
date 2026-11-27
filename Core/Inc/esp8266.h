/*
 * esp8266.h —— ESP-01S（ESP8266）AT 指令驱动
 *
 * 职责：把"发指令 → 等回显"这件麻烦事封起来，上层只看返回值。
 * 结构：USART3 中断收 1 字节 → 环形缓冲 → esp_wait() 在缓冲里找关键字。
 */

#ifndef ESP8266_H
#define ESP8266_H

#include <stdint.h>

/* WiFi 和 broker 配置：改这里就行
 * ⚠️ 仓库里只有占位符，真实 SSID / 密码不要提交上来 */
#define ESP_WIFI_SSID       "YOUR_SSID"     /* 如果 SSID 含中文：个别 AT 固件处理 UTF-8 可能会失败 */
#define ESP_WIFI_PWD        "YOUR_PASSWORD" /* 改成你自己的 WiFi 密码，烧录前必须改，否则连不上 */
#define ESP_MQTT_HOST       "broker.emqx.io"       /* 备选：test.mosquitto.org */
#define ESP_MQTT_PORT       1883
/* 客户端ID / topic后缀：用芯片唯一 ID 拼出来，避免在公共 broker 上和别人撞车
 * （两个客户端用同一个 ID，broker 会互相踢下线，现象是"发几条就断"）。
 * 它同时拼进 topic，只能用 小写字母 / 数字 / 短横线，别带 / + # 空格。 */
const char *Esp_ClientId(void);

/* 返回：0 成功；-1 模块返回 ERROR/FAIL；-2 超时；-3 没连上 */
int  Esp_Init(void);                                  /* AT / ATE0 / CWMODE=1 */
int  Esp_JoinAP(const char *ssid, const char *pwd);    /* 连 WiFi（最长 20s） */
int  Esp_TcpOpen(const char *host, uint16_t port);     /* 连 broker */
int  Esp_TcpSend(const uint8_t *data, uint16_t len);   /* 发原始字节 */
void Esp_TcpClose(void);
int  Esp_IsLinked(void);                               /* 1 = TCP 已连 */
int Esp_IsWifiConnected(void);

/* USART3 的 1 字节落点：中断里收、回调里喂给 Esp_RxByte（app_net.c 挂接收时也要用） */
extern volatile uint8_t g_esp_rx_byte;

/* 给 USART3 中断回调调用：喂一个字节进环形缓冲 */
void Esp_RxByte(uint8_t b);

#endif
