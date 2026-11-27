/*
 * app_tasks.h —— 启动顺序表的对外声明
 *
 * main.c 只认这一个头文件，不需要知道底下有几个任务。
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

/* 由 main() 在 osKernelStart() 之前调用一次 */
void App_Init(void);

#endif
