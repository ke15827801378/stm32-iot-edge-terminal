/*
 * app_net.h —— 联网上报任务
 *
 * 干什么：每 5 秒把当前光照/阈值/报警/日志条数组成 JSON，用 MQTT 发到 broker。
 *         发送失败就标记离线；恢复后从 Flash 日志（D7）补传最近 10 条。
 */

#ifndef APP_NET_H
#define APP_NET_H

#include <stdint.h>

#define APP_NET_PERIOD_MS   5000u       /* 上报周期 */
#define APP_NET_BACKFILL    10u         /* 掉线恢复后补传多少条 */

void Net_Start(void);                   /* 建任务 + 挂 USART3 接收中断 */

#endif
