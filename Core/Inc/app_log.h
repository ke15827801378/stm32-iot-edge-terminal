/*
 * app_log.h —— 把采集记录写进 W25Q64 的日志层（环形）
 *
 * 分层：
 *   Task_Lux ──记录──► q_log ──► Task_Log ──► W25Q64
 *   上层只管"记一条"，不关心 Flash 怎么写、什么时候擦、写满了怎么绕。
 *
 * 存储布局（每个扇区 4096 字节）：
 *   ┌──────────────┬───────────────────────────────────────┐
 *   │ 16 字节扇区头 │    255 条 × 16 字节记录               │
 *   └──────────────┴───────────────────────────────────────┘
 *   16 + 255×16 = 4096，正好一整个扇区，一个字节都不浪费
 *
 * 环形语义（和线性表最大的区别）：
 *   写满 32 个扇区（8160 条）之后不会停，而是从最老的扇区开始擦掉重写。
 *   所以"已写条数"会一直涨，但"能读到的条数"永远 ≤ 8160。
 */

#ifndef APP_LOG_H
#define APP_LOG_H

#include <stdint.h>

/* ---- 布局常量 ---- */
#define LOG_REC_SIZE        16u     /* 一条记录 16 字节（页写最省事的大小，2 的幂好算地址） */
#define LOG_HEAD_SIZE       16u     /* 每个扇区开头的扇区头 */
#define LOG_SLOT_PER_SECTOR 255u    /* 每扇区能放 255 条 */
#define LOG_FIRST_SECTOR    2u      /* 日志区从物理扇区 2 开始（0/1 留给以后放参数） */
#define LOG_SECTOR_COUNT    32u     /* 日志使用 32 个扇区 = 128KB */
#define LOG_TOTAL_SLOTS     (LOG_SLOT_PER_SECTOR * LOG_SECTOR_COUNT)    /* 8160 条 = 环形日志容量 */

/* 一条记录（16 字节，和 Flash 里的布局完全一致 —— 改这里就等于改格式，要同步改 0x03 和 PC 脚本） */
typedef struct
{
    uint16_t magic;         /* 标志：0xA55A；0xFFFF 表示这格还没写过 */
    uint16_t seq;           /* 记录序号（写这条时的累计条数低 16 位，会回绕；只给人看/排序） */
    uint32_t tick;          /* 采集时刻：HAL_GetTick()，单位 ms（上电后计时，不是真实时间） */
    uint16_t lux10;         /* 光照 ×10，单位 0.1lux */
    uint16_t thresh10;      /* 当时的阈值 ×10，单位 0.1lux */
    uint8_t  flags;         /* bit0 = 报警 */
    uint8_t  rsvd;          /* 纯占位，显式内存对齐（不让编译器偷偷填） */
    uint16_t crc;           /* 前 14 字节的 CRC16/MODBUS */
} LogRec_t;

/* 开机扫描扇区头 + 建队列 + 建日志任务；由 App_Init() 在调度器启动前调用。
 * ⚠️ 里面有 Flash 读操作，不要在它之前再调任何 HAL_Delay（调度器还没起来时更要注意顺序）。 */
void AppLog_Start(void);

/* 对外：采集任务调用，数据入队，立刻返回（队列满就丢这一条，绝不阻塞采集） */
void AppLog_Push(uint16_t lux10, uint16_t thresh10, uint8_t alarm);

/* 当前能读到多少条（写满一圈后会在 7906~8160 之间循环（每进一个新扇区先掉 255，再逐条涨回）） */
uint16_t AppLog_ValidCount(void);

/* 累计写入多少条（含已被覆盖的；除以 LOG_TOTAL_SLOTS 就是"转了几圈"） */
uint32_t AppLog_WrittenTotal(void);

/* 读第 index 条（0 = 当前保留的**最老**那条），成功返回 0，越界/读坏返回 -1。
 * 注意：写满一圈后每写一条"最老"就前移一格 → 读"最近 N 条"要用 index = ValidCount - N。 */
int AppLog_Get(uint16_t index, LogRec_t *out);

/* 调试开关（三态，用完必须改回 0 —— 非 0 时每次上电都会执行一遍）：
 *   0 = 正常
 *   1 = 灌 9000 条假记录（验证覆盖）
 *   3 = 只擦不写：32 个日志扇区全擦、n 归零（清掉测试数据） */
#define LOG_STRESS_TEST   0
#if (LOG_STRESS_TEST == 1)
void AppLog_StressTest(uint32_t n);
#elif (LOG_STRESS_TEST == 3)
void AppLog_EraseAll(void);
#endif
#endif /* APP_LOG_H */
