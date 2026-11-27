/*
 * app_param.c —— 参数区的 A/B 双扇区备份与原子更新
 *
 * 为什么写"另一份"而不是"原地改"：
 *   Flash 只能 1→0，改一个字节也要先擦 4 KB。擦到一半掉电，那一份就废了。
 *   所以永远保留"上一次成功的那份"，写的时候动另一份 ——
 *   中途失败最多丢这次修改，旧参数仍然完好。
 *
 * 为什么 seq 要递增：
 *   两份都有效时（正常情况），靠 seq 判断谁新。回绕到 0 的概率极低（每次保存 +1），
 *   真回绕了也只是"可能选到旧值"，不会选到坏值。
 */

#include "app_param.h"
#include "w25q64.h"
#include "protocol.h"       /* crc16_modbus */
#include "app_sync_uart.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define PARAM_MAGIC     0x50415241u     /* 'P' 'A' 'R' 'A' */
#define PARAM_VER       1u
#define PARAM_SIZE      32u				/* 参数帧的大小 */
#define PARAM_CRC_LEN   16u             /* crc 只算前 16 字节 */
#define PARAM_SLOT_A    0u
#define PARAM_SLOT_B    1u
#define PARAM_SLOT_NONE 0xFFu

/* 32 字节，和 Flash 布局一一对应 */
typedef struct
{
    uint32_t magic;//参数帧帧头
    uint16_t ver;//参数帧布局版本
    uint16_t rsvd;//显式对齐
    uint32_t seq;//数据帧序号，参数版本
    uint16_t thresh10;//阈值	（单位 0.1 lux）
    uint16_t flags;//bit0 报警 / bit1 蜂鸣器
    uint16_t crc;//校验
    uint8_t  pad[14];//对齐32字节，扩容预留
} Param_t;

static Param_t s_cur;                   /* 内存里的当前参数 */
static uint8_t s_slot  = PARAM_SLOT_NONE;   /* 当前有效的是哪一份；0xFF = 两份都无效 */
static uint8_t s_dirty = 1;             /* 1 = 内存有改动但没落盘 */

/* 扇区号sec → 地址：A 在 0x0000，B 在 0x1000 */
static uint32_t sec_base(uint8_t sec)
{
    return (uint32_t)sec * 4096u;
}

/* ==================================================================
 * 读扇区sec的一份参数p并校验
 *
 * 返回：0 有效；-1 SPI 读失败；-2 magic/ver 不对；-3 CRC 不对
 * ================================================================== */
static int param_read(uint8_t sec, Param_t *p)
{
    if (W25Q64_Read(sec_base(sec), (uint8_t *)p, PARAM_SIZE) != 0)
    {
        return -1;
    }
    if (p->magic != PARAM_MAGIC || p->ver != PARAM_VER)
    {
        return -2;     /* 0xFFFFFFFF：从没写过 */
    }
    if (crc16_modbus((const uint8_t *)p, PARAM_CRC_LEN) != p->crc)
    {
        return -3;                      /* 半写 / 位翻转 */
    }
    return 0;
}

/* 填默认值（首次开机、两份都坏时用） */
static void param_default(void)
{
    memset(&s_cur, 0, sizeof(s_cur));
    s_cur.magic    = PARAM_MAGIC;
    s_cur.ver      = PARAM_VER;
    s_cur.seq      = 0;
    s_cur.thresh10 = PARAM_DEF_THRESH10;
    s_cur.flags    = PARAM_FLAG_ALARM | PARAM_FLAG_BUZZER;
}

/* ==================================================================
 * 开机初始化：只读，不擦不写
 *
 * ⚠️ 为什么这里不能调用 AppParam_Save()：
 *   保存要擦扇区，擦完要等 BUSY，等待用 vTaskDelay —— 而本函数在调度器启动前执行。
 *   调度器没起来时调 vTaskDelay 会把 BASEPRI 抬着不恢复，TIM6 中断进不来，HAL_GetTick 冻住。
 *   所以"首次写盘"推迟到第一次改参数时（那是在协议任务里，安全）。
 * ================================================================== */
void AppParam_Init(void)
{
    Param_t a, b;
    int     ra = param_read(PARAM_SLOT_A, &a);
    int     rb = param_read(PARAM_SLOT_B, &b);

    if (ra == 0 && rb == 0)
    {
        /* 两份都好：seq 大的赢 */
        if (a.seq >= b.seq)
        {
            s_cur = a;
            s_slot = PARAM_SLOT_A;
        }
        else
        {
            s_cur = b;
            s_slot = PARAM_SLOT_B;
        }
        s_dirty = 0;
    }
    else if (ra == 0)
    {
        s_cur = a;
        s_slot = PARAM_SLOT_A;
        s_dirty = 0;
    }
    else if (rb == 0)
    {
        s_cur = b;
        s_slot = PARAM_SLOT_B;
        s_dirty = 0;
    }
    else
    {
        param_default();
        s_slot  = PARAM_SLOT_NONE;
        s_dirty = 1;    /* 等第一次改参数时再落盘 */
    }
}

/* ==================================================================
 * 读取（任务上下文：包临界区）
 *
 * 为什么读一个 u16 也要临界区：阈值被协议任务改、被显示任务读，
 * 单条 16 位访问本身是原子的，但"读取用到的这一刻"要和"改"互斥才不会读到撕裂的语义。
 * 几条指令的代价，换掉一整类偶发问题。
 * ================================================================== */
uint16_t AppParam_GetThresh(void)
{
    uint16_t v;

    taskENTER_CRITICAL();
    v = s_cur.thresh10;
    taskEXIT_CRITICAL();

    return v;
}

void AppParam_SetThresh(uint16_t thresh10)
{
    taskENTER_CRITICAL();
    s_cur.thresh10 = thresh10;
    taskEXIT_CRITICAL();

    s_dirty = 1;     /* 只改内存，落盘由调用方决定时机 */
}

uint16_t AppParam_GetFlags(void)
{
    uint16_t v;

    taskENTER_CRITICAL();
    v = s_cur.flags;
    taskEXIT_CRITICAL();

    return v;
}

void AppParam_SetFlags(uint16_t flags)
{
    taskENTER_CRITICAL();
    s_cur.flags = flags;
    taskEXIT_CRITICAL();

    s_dirty = 1;
}

/* ==================================================================
 * 落盘：擦"另一份" → 写 → 回读校验 → 才算切换
 *
 * 返回：0 成功；-1 擦除失败；-2 写入失败；-3 回读校验失败
 *
 * 为什么写完要回读：
 *   SPI 写成功 ≠ Flash 写成功。写完立刻读回来比 CRC，是把"静默失败"变成"当场报错"。
 * ================================================================== */
int AppParam_Save(void)
{
    uint8_t target;
    Param_t n;
    Param_t chk;

    /* 目标 = 当前有效那份的"另一份"；两份都无效时写 A */
    if (s_slot == PARAM_SLOT_NONE)
    {
        target = PARAM_SLOT_A;
    }
    else
    {
        target = (s_slot == PARAM_SLOT_A) ? PARAM_SLOT_B : PARAM_SLOT_A;
    }

    /* --- 1. 擦掉目标扇区（45~400 ms，这里是"慢"的唯一来源）--- */
    if (W25Q64_EraseSector((uint32_t)target) != 0)
    {
        s_dirty = 1;
        return -1;
    }

    /* --- 2. 组装新内容：seq +1 --- */
    n = s_cur;
    n.magic = PARAM_MAGIC;
    n.ver   = PARAM_VER;
    n.seq   = s_cur.seq + 1u;
    n.crc   = crc16_modbus((const uint8_t *)&n, PARAM_CRC_LEN);

    if (W25Q64_Write(sec_base(target), (const uint8_t *)&n, PARAM_SIZE) != 0)
    {
        s_dirty = 1;
        return -2;
    }

    /* --- 3. 回读校验：写成功不等于写对 --- */
    if (param_read(target, &chk) != 0 || chk.seq != n.seq)
    {
        s_dirty = 1;
        return -3;
    }

    /* --- 4. 到这一步才算"切换完成" --- */
    s_cur   = n;
    s_slot  = target;
    s_dirty = 0;
    return 0;
}

uint8_t AppParam_IsDirty(void)
{
    return s_dirty;
}

/* 开机打印一行：slot / seq / 阈值 / flags / 另一份状态 */
void AppParam_Dump(void)
{
    char  buf[96];
    Param_t other;
    int   ok_other;

    ok_other = (s_slot == PARAM_SLOT_A) ? param_read(PARAM_SLOT_B, &other)
                                        : param_read(PARAM_SLOT_A, &other);

    sprintf(buf, "param: slot=%c seq=%lu thresh=%u.%u flags=0x%02X peer=%s\r\n",
            (s_slot == PARAM_SLOT_NONE) ? '-' : ((s_slot == PARAM_SLOT_A) ? 'A' : 'B'),
            (unsigned long)s_cur.seq,
            (unsigned)(s_cur.thresh10 / 10u), (unsigned)(s_cur.thresh10 % 10u),
            (unsigned)s_cur.flags,
            (ok_other == 0) ? "ok" : "bad");
    uart_puts(buf);
}
