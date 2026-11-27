/*
 * app_buzzer.c —— 间歇鸣叫：响 200 ms、停 800 ms
 *
 * 为什么间歇不常鸣：
 *   ① 常鸣在演示时刺耳且耗电；② 听不出"还在报警"和"程序卡了"的区别；
 *   ③ 间歇 = 每秒一次"滴"，像仪表，不像故障。
 *
 * 为什么用 5 拍循环（200ms × 5 = 1 s）：
 *   调用方是 200 ms 的显示节拍，5 拍刚好 1 秒，节拍不用额外定时器。
 */

#include "app_buzzer.h"
#include "app_param.h"      /* 蜂鸣器使能位 */
#include "main.h"           /* GPIOB / GPIO_PIN_12 / HAL_GPIO_WritePin */

#define BUZZER_PORT     GPIOB
#define BUZZER_PIN      GPIO_PIN_12
#define BUZZ_TICK_MAX   5u          /* 每 5 拍响 1 拍 */

/* 12V/5V 蜂鸣器模块多为"高电平响"；如果你的模块是低电平触发，把这两个宏对调 */
#define BUZZ_ON()       HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET)
#define BUZZ_OFF()      HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET)

void Buzzer_Init(void)
{
    BUZZ_OFF();                     /* CubeMX 初值已经是低，这里只防"生成后被改" */
}

/* ==================================================================
 * 节拍驱动：报警时按 5 拍循环"响 1 停 4"，不报警立刻静音
 *
 * 参数：uint8_t alarm_on : 1 = 当前处于报警
 *
 * 为什么 beat 用 static 而不是全局：
 *   只有本函数用得到；放 static 就是把"节拍相位"这件事关在这个文件里，
 *   别处不会误改，也不需要额外的头文件声明。
 * ================================================================== */
void Buzzer_Tick(uint8_t alarm_on)
{
    static uint8_t beat = 0;

    if (alarm_on == 0u || (AppParam_GetFlags() & PARAM_FLAG_BUZZER) == 0u)
    {
        BUZZ_OFF();
        beat = 0;                   /* 复位相位：下次报警从"响"开始，不会先响半拍 */
        return;
    }

    if (beat == 0u)
    {
        BUZZ_ON();
    }
    else
    {
        BUZZ_OFF();
    }

    beat = (uint8_t)((beat + 1u) % BUZZ_TICK_MAX);
}

void Buzzer_Off(void)
{
    BUZZ_OFF();
}
