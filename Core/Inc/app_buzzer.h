/*
 * app_buzzer.h —— 有源蜂鸣器（报警音）
 *
 * 有源蜂鸣器自带振荡，MCU 只控制"响不响"，所以不需要 PWM / 定时器通道。
 * 节奏由调用方的节拍决定（本项目搭在 Task_Display 的 200 ms 上）。
 */

#ifndef APP_BUZZER_H
#define APP_BUZZER_H

#include <stdint.h>

void Buzzer_Init(void);                 /* 引脚拉低（上电不响）；CubeMX 已配好，这里只做保险 */
void Buzzer_Tick(uint8_t alarm_on);     /* 每 200 ms 调一次：响 1 拍 / 停 4 拍 */
void Buzzer_Off(void);                  /* 立刻静音（报警解除、掉参数、关机前用） */

#endif /* APP_BUZZER_H */
