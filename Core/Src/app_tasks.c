/*
 * app_tasks.c —— 整个工程唯一的"启动顺序表"
 *
 * 看这一个函数就知道开机做了什么、花了多久。
 *
 * 【顺序不能改】硬件初始化（里面有 HAL_Delay）→ 建 RTOS 对象 → 建任务
 *   原因：调度器启动前，只要建过互斥量/任务，临界区就会把中断掩码留在抬起状态，
 *   之后再调 HAL_Delay 会永久卡住。
 *
 * 【为什么两个 Init 要写在这里，而不是藏进各自模块】
 *   BH1750 要睡 180ms、OLED 要睡 100ms，开机近 300ms 全花在这两行；
 *   写在一起，以后"开机为什么慢"一眼能看到。
 */

#include "app_param.h"
#include "app_buzzer.h"
#include "app_log.h"
#include "app_tasks.h"
#include "app_sync_uart.h"
#include "app_display.h"
#include "app_proto.h"
#include "app_wdt.h"
#include "app_net.h"        /* Net_Start */
#include "bh1750.h"
#include "oled.h"
#include "main.h"
#include "usart.h"          /* huart1 / huart2 */
#include "i2c.h"            /* hi2c1 */
#include "iwdg.h"           /* hiwdg */
#include <stdio.h>
#include <string.h>
#include "w25q64.h"

#define FW_NAME  "F407_IoT_Edge_Terminal_v1"
#define FW_VER   "v0.4"      /* v0.1=D1-D6 无日志 / v0.2=D7 线性日志 / v0.3=D8-D11 / v0.4=D11 上云 */

/* ==================================================================
 * 唯一的启动顺序表：
 *  1.硬件初始化
 *  2.建I2C互斥量，建 LUX/DISP 两个任务（读数、显示）
 *  3.建协议任务（解析串口字节流）
 *  4.建 WDT 任务（心跳灯 + 喂狗）
 * ================================================================== */
void App_Init(void)
{
	char b[64];
	sprintf(b, "=== %s  %s  boot ===\r\n", FW_NAME, FW_VER);
	uart_puts(b);

    /* --- 1. 硬件初始化（这一段的 HAL_Delay 必须发生在任何 RTOS 调用之前）--- */
    if (BH1750_Init(&hi2c1) != 0)
    {
        uart_puts("ERR: bh1750 init\r\n");
    }
    uart_puts("bh1750 ok\r\n");

    if (OLED_Init(&hi2c1) != 0)
    {
        uart_puts("ERR: oled init\r\n");
    }
    uart_puts("oled ok\r\n");

    /* --- 2. RTOS 对象 + 任务（顺序无所谓，但都必须在上面之后）--- */
    AppParam_Init();
    AppParam_Dump();        /* 开机打一行：param: slot=A seq=3 thresh=200.0 flags=0x03 peer=ok */
    Buzzer_Init();          /* 蜂鸣器拉低（上电不响） */
    Display_Start();        /* 建 I2C 互斥量 + LUX/DISP 两个任务 */
    Proto_Start();          /* 挂 USART2 接收中断 + PROTO 任务 */
    Wdt_Start();            /* 建 WDT 任务（心跳灯 + 喂狗） */
    AppLog_Start();         /* 扫描 Flash + 建日志任务 */
    Net_Start();            /* 最后建，它会去连 WiFi（失败也会自己重试） */

}

