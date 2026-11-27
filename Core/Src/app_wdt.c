/*
 * app_wdt.c —— 独立看门狗 + 心跳灯
 *
 * 执行体：
 *   Task_Wdt   优先级 1   周期 200ms   检查三个任务的"最后报活时间"，齐了才喂狗
 *
 * 任务健康检测规则：
 *   任意一个任务距离上次刷新超过设定超时时间 → 判定任务卡死/阻塞
 *   每个任务只要在"自己周期的 2~3 倍"内报过活就算活着。
 */

#include "app_wdt.h"
#include "iwdg.h"           /* hiwdg */
#include "main.h"           /* GPIOE / GPIO_PIN_5 */
#include "app_sync_uart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

#define WDT_PERIOD_MS       200u    // 检查周期
#define HEARTBEAT_MS        600u    // 心跳灯翻转周期，三个检查周期

/* 各任务的超时阈值：给到"周期的 2~3 倍"，容忍调度抖动 */
#define TIMEOUT_LUX_MS      3000u   // 采集 1000ms 一轮
#define TIMEOUT_DISP_MS     1000u   // 显示 200ms 一轮
#define TIMEOUT_PROTO_MS    1000u   // 协议 50ms 一轮（有通知立即醒）

/* 最后一次报活的时刻 */
static volatile uint32_t s_tick_lux   = 0;//采集任务
static volatile uint32_t s_tick_disp  = 0;//显示任务
static volatile uint32_t s_tick_proto = 0;//协议任务

/* 报活：只写自己那一个时间戳，所以不用加锁 */
void Wdt_ReportLux(void)   { s_tick_lux   = HAL_GetTick(); }
void Wdt_ReportDisp(void)  { s_tick_disp  = HAL_GetTick(); }
void Wdt_ReportProto(void) { s_tick_proto = HAL_GetTick(); }

/* ==================================================================
 * 看门狗任务：心跳灯 + 检查报活 + 喂狗
 *
 * 为什么优先级给最低（1）：
 *   它只是"看着别人"，不该和采集/显示/协议抢 CPU；给最低，谁忙谁先跑。
 *   但也不能被饿死 —— 1 仍高于 idle(0)，只要 CPU 有空就会轮到它。
 * ================================================================== */
static void Task_Wdt(void *argument)
{
    uint32_t now;
    uint32_t beat = 0;
    uint32_t last_report = 0;	// 上次打印超时信息的时间戳，用来限流，避免串口刷屏
    char     buf[64];

    (void)argument;

    for (;;)
    {
        now = HAL_GetTick();

        /* --- 1. 三个任务是否都"新鲜" --- */
        if ((uint32_t)(now - s_tick_lux)   < TIMEOUT_LUX_MS   &&
            (uint32_t)(now - s_tick_disp)  < TIMEOUT_DISP_MS  &&
            (uint32_t)(now - s_tick_proto) < TIMEOUT_PROTO_MS)
        {
        	/* 三个业务任务全部按时刷新时间戳，任务运行正常 → 喂狗，清除看门狗倒计时 */
            HAL_IWDG_Refresh(&hiwdg);
        }
        else
        {
            /* 有任务超时：停止喂狗，USART1 打印超时信息，且最多1s打印一次 */
            if ((uint32_t)(now - last_report) > 1000u)
            {
                last_report = now;
                sprintf(buf, "WDT: stale lux=%lu disp=%lu proto=%lu\r\n",
                        (unsigned long)(now - s_tick_lux),
                        (unsigned long)(now - s_tick_disp),
                        (unsigned long)(now - s_tick_proto));
                uart_puts(buf);
            }
            /* 不调用 HAL_IWDG_Refresh → 约 2s 后硬件复位 */
        }

        /* --- 2. 心跳灯：看门狗任务自身存活指示，和业务任务无关 --- */
        beat += WDT_PERIOD_MS;
        if (beat >= HEARTBEAT_MS)
        {
            beat = 0;
            HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_5);   // 翻转LED引脚电平，实现闪烁
        }

        vTaskDelay(pdMS_TO_TICKS(WDT_PERIOD_MS));
    }
}

/* ==================================================================
 * 入口：先喂一口，再建任务
 *
 * 为什么要先喂：
 * 		CubeMX 在 main() 里已经 MX_IWDG_Init() 了，看门狗从那一刻开始计时，
 *  	后面硬件初始化，加上建任务，离 2s 已经不远了，进来先喂一口，把窗口重新对齐。
 * ================================================================== */
void Wdt_Start(void)
{
    HAL_IWDG_Refresh(&hiwdg);

    /* 把三个报活时间戳对齐到"现在"，避免启动耗时被当成任务超时 */
    uint32_t now = HAL_GetTick();
    s_tick_lux   = now;
    s_tick_disp  = now;
    s_tick_proto = now;

    xTaskCreate(Task_Wdt, "WDT", 192, NULL, 1, NULL);

    uart_puts("wdt task created\r\n");
}
