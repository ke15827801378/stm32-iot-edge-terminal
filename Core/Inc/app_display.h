/*
 * app_display.h —— 采集 + 显示两个任务，以及给协议任务用的共享量入口
 *
 * 硬件初始化（BH1750/OLED）不在这里，放在 App_Init() —— 它们要调 HAL_Delay，
 * 必须排在任何 RTOS 对象之前，放在显眼的位置不容易被后人调乱。
 */

#ifndef APP_DISPLAY_H
#define APP_DISPLAY_H

#include <stdint.h>

/* 建总线互斥量 + 两个任务；调度器启动前调用一次 */
void Display_Start(void);

/* ---- 给协议任务用的共享量出口（内部都包了临界区）---- */
int      Display_GetLux10(void);          /* 当前读数 ×10 取整；没读到过返回 0 */
uint8_t  Display_GetValid(void);          /* 0 = 还没读到过有效数据 */

#endif
