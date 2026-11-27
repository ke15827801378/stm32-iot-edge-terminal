/*
 * app_param.h —— 掉电不丢的参数区（阈值、使能位）
 *
 * 分两层：
 *   ① "内存里的当前参数"：s_cur，读写都要快；
 *   ② "Flash 里的两份拷贝"：扇区 0/1，A/B 双扇区备份 + seq 版本号 + crc。
 *
 * 用法：
 *   开机：AppParam_Init()（只读，不擦写）；
 *   运行：AppParam_GetThresh() / AppParam_SetThresh()（只动内存）；
 *   需要落盘时：AppParam_Save()（擦另一份 → 写 → 回读校验）。
 */

#ifndef APP_PARAM_H
#define APP_PARAM_H

#include <stdint.h>

/* 默认阈值：200.0 lux（单位 0.1 lux，和屏上、协议里一致） */
#define PARAM_DEF_THRESH10   2000u

/* flags 的位定义 */
#define PARAM_FLAG_ALARM     0x0001u    /* bit0：低于阈值时报警 */
#define PARAM_FLAG_BUZZER    0x0002u    /* bit1：报警时蜂鸣器响 */

/*
 * 开机读 A/B 两份，选"CRC 对 + seq 大"的那份；两份都无效则用默认值。
 * ⚠️ 只读 Flash，不擦不写 —— 因为它跑在调度器启动前，而擦除要等 BUSY（vTaskDelay）。
 */
void     AppParam_Init(void);

/* 当前阈值 ×10。任务里调用，内部包临界区 */
uint16_t AppParam_GetThresh(void);

/* 只改内存（临界区），不落盘；落盘要显式调 AppParam_Save() */
void     AppParam_SetThresh(uint16_t thresh10);

/* flags 读写（蜂鸣器使能等） */
uint16_t AppParam_GetFlags(void);
void     AppParam_SetFlags(uint16_t flags);

/*
 * 落盘：擦"另一份"→ 写 → 回读校验。
 * 返回：0 成功；-1 擦除失败；-2 写入失败；-3 回读校验失败
 * ⚠️ 必须在任务里调用（内部会等 Flash BUSY）。
 */
int      AppParam_Save(void);

/* 有没有"内存改了但没落盘成功" */
uint8_t  AppParam_IsDirty(void);

/* 开机打印一行，供验收时对照 */
void     AppParam_Dump(void);

#endif /* APP_PARAM_H */
