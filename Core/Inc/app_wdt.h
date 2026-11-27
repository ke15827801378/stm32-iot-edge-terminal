/*
 * app_wdt.h —— 独立看门狗（IWDG）+ 心跳灯
 *
 * 设计要点：
 *   不是"WDT 任务自己喂狗"，而是"**每个任务报活，WDT 任务替大家喂狗**"。
 *   前者只能发现 WDT 任务自己挂了；后者能发现任何一个任务卡死。
 *
 * 用法：
 *   各任务每轮循环调一次 Wdt_ReportXxx()；
 *   Wdt_Start() 在 App_Init() 里最后调用（建任务 + 先喂一口）。
 */

#ifndef APP_WDT_H
#define APP_WDT_H

#include <stdint.h>

void Wdt_ReportLux(void);
void Wdt_ReportDisp(void);
void Wdt_ReportProto(void);

/* 建看门狗任务（心跳灯 + 喂狗）；调度器启动前调用 */
void Wdt_Start(void);

#endif
