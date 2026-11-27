/*
 * app_log.c —— 环形日志：写满之后覆盖最老的记录
 *
 * 核心：**只维护一个状态变量 `s_n`（累计写入条数）**，其它全部由它算出来：
 *     写到哪个扇区 = (n / 255) % 32
 *     扇区内哪个槽 = n % 255
 *     扇区头序号   = n / 255 + 1
 *
 * 三层结构：
 *   ① 每个扇区 16 字节头（magic/ver/seq/crc）：seq 全局递增，谁大谁就是"当前扇区"
 *   ② 每扇区 255 条记录（(4096-16)/16）；记录格式与 D7 完全一致 → 0x03 帧格式不用改
 *   ③ 擦除永远作用在"即将写入的那个扇区" —— 它必然存着最老的数据，这就是顺序磨损均衡
 */

#include "app_log.h"
#include "w25q64.h"
#include "protocol.h"       /* crc16_modbus */
#include "app_sync_uart.h"
#include "main.h"           /* HAL_GetTick */
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define LOG_BASE_ADDR    (LOG_FIRST_SECTOR * 4096u)     /* 0x2000 */
#define REC_MAGIC        0xA55Au
#define HEAD_MAGIC       0x5AA5u
#define HEAD_VER         1u
#define LOG_QUEUE_LEN    8u

/* 扇区头（16 字节，和 Flash 里布局一致） */
typedef struct
{
    uint16_t magic;     /* 0x5AA5 */
    uint8_t  ver;       /* 布局版本 */
    uint8_t  rsvd;		/* 显式占位 */
    uint32_t seq;       /* 扇区写入序号，全局递增 */
    uint16_t crc;       /* 前 8 字节的 CRC16 */
    uint8_t  rsvd2[6];	/* 显式占位 */
} LogHead_t;

/* ---- 三个"从 累计写入条数n 推出来"的宏 ---- */
#define SEC_OF(n)   ((uint8_t)(((n) / LOG_SLOT_PER_SECTOR) % LOG_SECTOR_COUNT))	//扇区索引
#define SLOT_OF(n)  ((uint16_t)((n) % LOG_SLOT_PER_SECTOR))			// 日志索引
#define SEQ_OF(n)   ((uint32_t)((n) / LOG_SLOT_PER_SECTOR + 1u))	// 扇区头序号

static QueueHandle_t s_q_log;
static uint32_t s_n       = 0;      /* ★唯一状态：累计写入条数（含被覆盖的） */
static uint32_t s_dropped = 0;      /* 队列满丢掉的条数 */
#if (LOG_STRESS_TEST == 1)
static uint32_t s_stress  = 0;      /* 压力测试待写条数（0 = 不做） */
#endif
#if (LOG_STRESS_TEST == 3)
static uint8_t  s_erase_req = 0;    /* 清空请求：交给 Task_Log 去擦 */
#endif

/* ==================================================================
 * 根据历史写入总条数 n 返回计算出来的有效条数
 *
 * 准备写新扇区的第一个位置时，才执行擦除 + 写扇区头
 * 例：n=8160 返回8160；n=8160+1 返回 8160-255+1；n=8160+255 返回 8160；n=8160+8160 返回 8160。
 *
 *  这里不需要考虑掉电撕裂，因为在历史总条数n中也计入了掉电撕裂导致的扇区内存浪费
 * ================================================================== */
static uint16_t valid_of(uint32_t n)
{
    if (n <= LOG_TOTAL_SLOTS)
    {
    	return (uint16_t)n; // 环形未满过
    }
    else
    {
    	//环形满过，意味着除了当前扇区，其他31个扇区都是记录满的
    	uint32_t seclsot=(uint32_t)(n % LOG_SLOT_PER_SECTOR);//最后一条是扇区的第几条（0表示在最后）
    	if (seclsot==0)
    	{
    		return LOG_TOTAL_SLOTS;//32个扇区容量
    	}
    	else
    	{
    		return LOG_TOTAL_SLOTS-LOG_SLOT_PER_SECTOR+seclsot;//31个扇区容量+扇区内位置
    	}
    }
}

/* ==================================================================
 * 返回扇区头h的 CRC（只算 magic/ver/rsvd/seq）
 * ================================================================== */
static uint16_t head_crc(const LogHead_t *h)
{
    return crc16_modbus((const uint8_t *)h, 8u);
}

/* 读第sector个扇区（0-31）的扇区头放入h中，若成功，返回0 */
static int head_read(uint8_t sector, LogHead_t *h)
{
    if (W25Q64_Read(LOG_BASE_ADDR + (uint32_t)sector * 4096u,(uint8_t *)h, LOG_HEAD_SIZE) != 0)
    {
        return -1;
    }
    if (h->magic != HEAD_MAGIC || h->ver != HEAD_VER || h->crc != head_crc(h))
    {
        return -2;    /* 无效 / 从没写过 */
    }
    return 0;
}

/* 返回第sector个（0-31）扇区中第slot个（0-254）记录的地址 */
static uint32_t rec_addr(uint8_t sector, uint16_t slot)
{
    return LOG_BASE_ADDR + (uint32_t)sector * 4096u + LOG_HEAD_SIZE + (uint32_t)slot * LOG_REC_SIZE;
}

/* 返回记录r的 CRC */
static uint16_t rec_crc(const LogRec_t *r)
{
    return crc16_modbus((const uint8_t *)r, 14u);
}

/* ==================================================================
 * 关键!·开机扫描：找到"当前扇区"和"写到第几个槽"，反推出历史累计记录条数 n
 * ================================================================== */
static void log_scan(void)
{
    LogHead_t h;
    uint8_t   i = 0;
    uint8_t	  sec = LOG_SECTOR_COUNT;//"当前扇区"索引（0-31）
    uint32_t  seq = 0;//"当前扇区"序号（从1开始）
    uint16_t  j = 0;
    LogRec_t rec;

    /* --- 1. 找 seq 最大的扇区 --- */
    for (i = 0; i < LOG_SECTOR_COUNT; i++)
    {
        if (head_read(i, &h) == 0 && h.seq > seq)
        {
        	//当前扇区有扇区头，且当前序号更大
        	sec = i;//更新扇区索引
            seq = h.seq;//更新扇区序号
        }
    }

    if (sec == LOG_SECTOR_COUNT)
    {
        s_n = 0;   /* 索引没更新过，全新 Flash或无有效头 */
        return;
    }

    /* --- 2. 在这个扇区里写了多少条（j+1）日志 --- */
    for (j = 0; j < LOG_SLOT_PER_SECTOR; j++)
    {
        if (W25Q64_Read(rec_addr(sec, j), (uint8_t *)&rec, LOG_REC_SIZE) != 0)
        {
            break;     /* SPI 读失败：保守停在这儿，不跳过 */
        }
        if (rec.magic == 0xFFFFu)
        {
            break;     /* 擦过、没写过 → 就写这儿 */
        }
        if (rec.magic != REC_MAGIC || rec_crc(&rec) != rec.crc)
        {
            // 有脏数据，整个扇区不用了，记这个扇区都写完了，表示下次写记录是下一个扇区
            j = LOG_SLOT_PER_SECTOR;
            uart_puts("LOG: sector damaged, skip rest\r\n");
            break;
        }
    }

    s_n = (seq - 1u) * LOG_SLOT_PER_SECTOR + j;//历史累计条数
}

/* 写扇区sector的扇区头，序号为seq，若成功，返回0 */
static int head_write(uint8_t sector, uint32_t seq)
{
    LogHead_t h;

    memset(&h, 0, sizeof(h)); // 初始化为0
    h.magic = HEAD_MAGIC;
    h.ver   = HEAD_VER;
    h.seq   = seq;
    h.crc   = head_crc(&h);

    return W25Q64_Write(LOG_BASE_ADDR + (uint32_t)sector * 4096u,(const uint8_t *)&h, LOG_HEAD_SIZE);
}

/* ==================================================================
 * 追加一条记录，成功返回0：进新扇区（slot==0）时：先擦 → 写头 → 再写记录。
 * ================================================================== */
static int log_append(const LogRec_t *rec)
{
    uint8_t  sector = SEC_OF(s_n);
    uint16_t slot   = SLOT_OF(s_n);

    if (slot == 0u)
    {
        if (W25Q64_EraseSector((uint32_t)(LOG_FIRST_SECTOR + sector)) != 0)
        {
            uart_puts("LOG: erase fail\r\n");
            return -1;
        }
        if (head_write(sector, SEQ_OF(s_n)) != 0)
        {
            uart_puts("LOG: head fail\r\n");
            return -1;
        }
    }

    if (W25Q64_Write(rec_addr(sector, slot), (const uint8_t *)rec, LOG_REC_SIZE) != 0)
    {
        uart_puts("LOG: write fail\r\n");
        return -1;      /* 失败不自增 s_n：这一格留给扫描时的"撕裂"分支去跳过 */
    }

    s_n++;              /* 唯一的推进 */
    return 0;
}

/* ==================================================================
 * 日志任务：从队列取记录，写 Flash
 * ================================================================== */
static void Task_Log(void *argument)
{
    LogRec_t rec;

    (void)argument;

#if (LOG_STRESS_TEST == 3)
    if (s_erase_req > 0u)       /* 清空也必须在任务里做：擦除等 BUSY 用的是 vTaskDelay */
    {
        s_erase_req = 0u;
        AppLog_EraseAll();
    }
#endif

#if (LOG_STRESS_TEST == 1)
    if (s_stress > 0u)
    {
        uart_puts("stress: start\r\n");
        AppLog_StressTest(s_stress);
        s_stress = 0u;
    }
#endif

    for (;;)
    {
        if (xQueueReceive(s_q_log, &rec, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        /* 记录里的 seq 是"这条是第几条"的低 16 位（会回绕，只用于人看/排序），
         * 跟扇区头的 seq 没有任何关系，别混。 */
        rec.seq = (uint16_t)s_n;
        rec.crc = rec_crc(&rec);

        (void)log_append(&rec);
    }
}

/* ==================================================================
 * 对外：启动（开机扫描）
 * ================================================================== */
void AppLog_Start(void)
{
    log_scan();

    {
        char b[72];
        sprintf(b, "log: written=%lu valid=%u sector=%u slot=%u seq=%lu\r\n",
                (unsigned long)s_n,
                (unsigned)valid_of(s_n),
                (unsigned)SEC_OF(s_n), (unsigned)SLOT_OF(s_n),
                (unsigned long)SEQ_OF(s_n));
        uart_puts(b);
    }

    s_q_log = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogRec_t));
    if (s_q_log == NULL)
    {
        uart_puts("LOG: queue fail\r\n");
        return;
    }

#if (LOG_STRESS_TEST == 1)
    s_stress = 9000u;       /* 交给 Task_Log 去灌，别在这里灌（原因见 Task_Log 上方注释） */
#endif
#if (LOG_STRESS_TEST == 3)
    s_erase_req = 1u;       /* 交给 Task_Log 去擦 */
#endif
#if (LOG_STRESS_TEST != 0)
    uart_puts("!!! 测试固件：LOG_STRESS_TEST != 0，别拿它去演示 !!!\r\n");
#endif

    xTaskCreate(Task_Log, "LOG", 256, NULL, 1, NULL);
}

/* ==================================================================
 * 对外：记一条（采集任务调用，只入队，立刻返回）
 * ================================================================== */
void AppLog_Push(uint16_t lux10, uint16_t thresh10, uint8_t alarm)
{
    LogRec_t rec;

    if (s_q_log == NULL)
    {
        return;
    }

    memset(&rec, 0, sizeof(rec));
    rec.magic    = REC_MAGIC;
    rec.tick     = HAL_GetTick();
    rec.lux10    = lux10;
    rec.thresh10 = thresh10;
    rec.flags    = (alarm != 0u) ? 0x01u : 0x00u;

    if (xQueueSend(s_q_log, &rec, 0) != pdPASS)
    {
        s_dropped++;        /* 队列满：丢这一条，绝不阻塞采集 */
    }
}

/* ==================================================================
 * 对外：查询
 * ================================================================== */
uint16_t AppLog_ValidCount(void)
{
    return valid_of(s_n);
}

uint32_t AppLog_WrittenTotal(void)
{
    return s_n;
}

/* ==================================================================
 * 对外：读第 index 条（0 = 当前保留的**最老**那条）
 *
 * 最老从哪算：(s_n - valid) 是n个循环减去最新循环被整扇区覆盖掉的条数和上一轮旧的，
 * 取模后也就得到环形起点到填满当前扇区的记录条数，再根据这个记录条数得到下一个扇区的索引
 * 注意：写满一圈后每写一条最老就前移一格 —— PC 读"最近 N 条"要用 index = ValidCount - N。
 * ================================================================== */
int AppLog_Get(uint16_t index, LogRec_t *out)
{
    if (out == NULL)return -1;
    uint16_t valid = valid_of(s_n);
    if (index >= valid ) return -1;  // 越界

	/* 最老那条前面的扇区的日志容量 → 加上 index 再取模，得到目标槽位 */
	uint32_t abs_pos = ((s_n - valid) % LOG_TOTAL_SLOTS + (uint32_t)index) % LOG_TOTAL_SLOTS;
	uint8_t  sector  = (uint8_t)(abs_pos / LOG_SLOT_PER_SECTOR);
	uint16_t slot    = (uint16_t)(abs_pos % LOG_SLOT_PER_SECTOR);

    if (W25Q64_Read(rec_addr(sector,slot),(uint8_t *)out, LOG_REC_SIZE) != 0)
    {
        return -1;
    }
    if (out->magic != REC_MAGIC || rec_crc(out) != out->crc)
    {
        return -1;      /* 记录被写坏，别把脏数据交给上层 */
    }

    return 0;
}

#if (LOG_STRESS_TEST == 3)
/* ==================================================================
 * 清空日志区：32 个扇区全擦，n 归零
 *
 * 擦完把 s_n 置 0：下次写入又是 sector 0 / seq 1，等于重新开环。
 * 队列里可能还压着 1~8 条旧记录，它们会在 n=0 之后被写进去 —— 无所谓，就是最新数据。
 * 耗时：32 次扇区擦除，约 1.5~13 秒（手册典型 45ms、最坏 400ms），串口会安静一会儿。
 * ================================================================== */
void AppLog_EraseAll(void)
{
    uint8_t i;

    for (i = 0; i < LOG_SECTOR_COUNT; i++)
    {
        if (W25Q64_EraseSector((uint32_t)(LOG_FIRST_SECTOR + i)) != 0)
        {
            uart_puts("LOG: erase all fail\r\n");
            return;                     /* 中途失败就停，s_n 保持原值（不假装成功） */
        }
    }

    s_n = 0u;
    uart_puts("LOG: all erased, n=0\r\n");
}
#endif

/* ==================================================================
 * 压力测试：连续写 n 条假记录（不经过队列，用来快速灌满一圈）
 * 只在 LOG_STRESS_TEST=1 时编译进来；测完记得改回 0
 * ================================================================== */
#if (LOG_STRESS_TEST == 1)
void AppLog_StressTest(uint32_t n)
{
    LogRec_t rec;
    uint32_t i;

    memset(&rec, 0, sizeof(rec));
    rec.magic = REC_MAGIC;

    for (i = 0; i < n; i++)
    {
        rec.seq      = (uint16_t)(s_n & 0xFFFFu);
        rec.tick     = HAL_GetTick();
        rec.lux10    = (uint16_t)(1000u + (i % 500u));
        rec.thresh10 = 2000u;
        rec.flags    = (uint8_t)(i & 1u);
        rec.crc      = rec_crc(&rec);

        if (log_append(&rec) != 0)
        {
            uart_puts("LOG: stress aborted\r\n");
            break;
        }
    }

    {
        char b[72];
        sprintf(b, "stress done: written=%lu sector=%u slot=%u seq=%lu valid=%u\r\n",
                (unsigned long)s_n, (unsigned)SEC_OF(s_n), (unsigned)SLOT_OF(s_n),
                (unsigned long)SEQ_OF(s_n), (unsigned)valid_of(s_n));
        uart_puts(b);
    }
}
#endif
