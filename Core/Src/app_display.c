/*
 * app_display.c —— 采集 + 显示
 *
 * 执行体清单：
 *   名字          优先级  周期     干什么                        共享对象
 *   Task_Lux        2     1000ms  读 BH1750 → 写 g_lux          I2C1 总线、g_lux / g_lux_valid
 *   Task_Display    2     200ms   看数据和阈值，变了才刷屏       I2C1 总线、g_lux / g_thresh
 *
 * 【为什么拆两个任务】
 *   ① 节奏不同：采集 1s、显示要尽快跟上；
 *   ② 屏刷失败（模块掉线、总线被拉死）不该拖累采集 —— 拆开后采集照跑，串口那侧还有数据看。
 *
 * 【为什么显示 200ms、而数据 1s 才变】
 *   200ms 不是为了"更新数据"，是为了"尽快发现数据变了"：每轮只做
 *   "确认有无变化，有变化才重绘"，真正花时间是重绘，确认没事只花几微秒，成本可忽略。
 *   换来的是显示延迟 ≤200ms。若两者都设 1s，同周期任务会锁相，显示可能永远晚一整拍。
 *
 * 【屏幕布局（固定）】row0=LUX  row1=THR  row2=ALARM  row3=模块名
 *
 * 【总线锁保护总线，临界区保护变量】
 *   I2C1 是 0.4~25ms 的硬件动作 → 互斥量；g_xxx 是几字节内存 → 临界区。
 */

#include "app_param.h"
#include "app_buzzer.h"
#include "app_log.h"
#include "app_display.h"
#include "app_i2c.h"		/* I2C_BusInit / Lock / Unlock */
#include "app_wdt.h"        /* Wdt_ReportDisp() */
#include "oled.h"
#include "bh1750.h"
#include "app_sync_uart.h"	/* uart_puts */
#include "i2c.h"            /* hi2c1 */
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

#define LUX_PERIOD_MS           1000    // 采集周期：器件 120ms 才刷新一次，1s 读一次足够
#define DISP_PERIOD_MS          200     // 显示节拍：只决定"多久看一眼"

/* ---- 共享数据（采集任务写、显示任务读） ---- */
static volatile float    g_lux          = 0.0f;		// 光照数据，单位 0.1lux
static volatile uint8_t  g_lux_valid    = 0U;		// 当前读数是否为初始值

/* ==================================================================
 * 采集任务：1 秒读一次传感器，成功才更新共享变量 g_lux、g_lux_valid
 * ================================================================== */
static void Task_Lux(void *argument)
{
    float lux;
    int   ret;

    (void)argument;

    for (;;)
    {
    	//while(1)vTaskDelay(pdMS_TO_TICKS(100));	// 看门狗测试，测试完注释掉
        Wdt_ReportLux();        // 报活（证明自己这一轮转到了）

        /* --- 1. 读之前拿锁，锁包住整次传输 --- */
        I2C_BusLock();
        ret = BH1750_ReadLux(&hi2c1, &lux);
        I2C_BusUnlock();

        /* --- 2. 成功才写共享变量；两条赋值要原子 --- */
        if (ret == 0)
        {
            taskENTER_CRITICAL();
            g_lux       = lux;
            g_lux_valid = 1U;
            taskEXIT_CRITICAL();

            /* 记一条日志（只入队，不阻塞采集） */
            uint16_t lux10	  = (uint16_t)Display_GetLux10();
			uint16_t thresh10 = AppParam_GetThresh();
			AppLog_Push(lux10, thresh10, (lux10 < thresh10) ? 1u : 0u);
        }

        vTaskDelay(pdMS_TO_TICKS(LUX_PERIOD_MS));
    }
}

/* ==================================================================
 * 显示任务：只有"屏上内容该变"的时候才动总线（光照数据、报警阈值、报警标志）
 * ================================================================== */
static void Task_Display(void *argument)
{
    char     buf[16];	// 一行文本最多 16 个字符
    int      lux10;		//光照数据，单位 0.1lux
    int      alarm;		//是否低于阈值
    int      ret;		//存放函数返回值
    uint16_t thresh;	//光照阈值，单位 0.1lux
    uint8_t  valid;		//当前读数是否为初始值

    /* 影子变量 = 屏上此刻显示的内容；-1 = 还没画过 */
    int      shown_lux10 = -1;	//单位 0.1lux
    int      shown_alarm = -1;
    uint16_t shown_thresh;		//单位 0.1lux

    (void)argument;

    /* --- 开机画一次"不变的"和"还没数据"的版本--- */
    shown_thresh = AppParam_GetThresh();

    I2C_BusLock();	//拿锁
    OLED_ShowString(0, 0, "LUX  --.- LX");		//光照数据
    snprintf(buf, sizeof(buf), "THR  %4u.%u LX",(unsigned)(shown_thresh / 10u), (unsigned)(shown_thresh % 10u));
    OLED_ShowString(1, 0, buf);					//报警阈值
    OLED_ShowString(2, 0, "ALARM  --");			//报警标志（是否低于阈值）
    OLED_ShowString(3, 0, "BH1750 + SSD1306");	//模块名称
    I2C_BusUnlock();//放锁

    /* --- 显示画面和当前显示的数据不一样再画 --- */
    for (;;)
	{
        Wdt_ReportDisp();       // 看门狗报活

		/* --- 蜂鸣器：每 200 ms 一拍 ---
		 * ⚠️ 必须放在"数值变化才刷新"的分支之外：那些分支不变化就不执行，
		 *    放进去会导致"没人改数值时节奏冻住"，蜂鸣器就一直停在响或停的某一态。 */
		{
			uint16_t th_cur = AppParam_GetThresh();
			int      lx_cur = Display_GetLux10();
			uint8_t  alarm  = (Display_GetValid() != 0U && lx_cur < (int)th_cur) ? 1u : 0u;

			Buzzer_Tick(alarm);
		}

		/* --- 阈值行：被协议改过才重画 --- */
		thresh = AppParam_GetThresh();
		/* 显示阈值和当前不同，需要更新 */
		if (thresh != shown_thresh)
		{
			sprintf(buf, "THR %4d.%d LX", thresh / 10, thresh % 10);

			I2C_BusLock();
			ret = OLED_ShowString(1, 0, buf);
			I2C_BusUnlock();

			if (ret == 0)
			{
				shown_thresh = thresh;	// 打印成功再更新当前打印阈值
			}
			else
			{
				uart_puts("ERR: oled\r\n");	// 打印失败留一行日志
			}
		}

		/* 数值有效才刷掉占位符 */
		valid = Display_GetValid();// 当前读数是否为初始值
		if (valid != 0U)
		{
			/* --- 数值行：和当前显示的数据不同才画 --- */
			lux10 = Display_GetLux10();	//拿最新的数据
			/* 夹住范围：一行放不下更多位，也让 snprintf 的长度可证不溢出 */
			if (lux10 < 0) lux10 = 0;
			if (lux10 > 99999) lux10 = 99999;
			/* 显示数据和当前不同，需要更新 */
			if (lux10 != shown_lux10)
			{
				snprintf(buf, sizeof(buf), "LUX %4d.%d LX", lux10 / 10, lux10 % 10);

				I2C_BusLock();
				ret = OLED_ShowString(0, 0, buf);//OLED打印
				I2C_BusUnlock();

				if (ret == 0)
				{
					shown_lux10 = lux10; // 打印成功再更新当前打印数据
				}
				else
				{
					uart_puts("ERR: oled\r\n");	// 打印失败留一行日志
				}
			}

			/* --- 报警行（需确定数值和阈值才行）：只在"状态翻转"时画，所以用影子存 0/1 --- */
			alarm = (shown_lux10 < shown_thresh) ? 1 : 0;//是否小于阈值，用当前屏幕上的数据判断
			if (alarm != shown_alarm)
			{
				I2C_BusLock();
				ret = OLED_ShowString(2, 0, (alarm != 0) ? "ALARM  ON " : "ALARM  OFF");//OLED打印
				I2C_BusUnlock();

				if (ret == 0)
				{
					shown_alarm = alarm; // 打印成功再更新当前打印报警标志
				}
				else
				{
					uart_puts("ERR: oled\r\n");	// 打印失败留一行日志
				}
			}
		}

		vTaskDelay(pdMS_TO_TICKS(DISP_PERIOD_MS));
	}
}

/* ==================================================================
 * 共享量出口（给协议任务用）
 *
 * 为什么都包一层临界区：
 *   g_lux / g_lux_valid / g_thresh_lux10 会被两个任务读写，
 *   "读一半被写打断"在 float 上尤其致命（4 字节可能分两条指令搬）。
 *   这几条指令很短，代价可忽略，换来的是"读到的永远是一个完整快照"。
 * ================================================================== */
int Display_GetLux10(void)
{
    float lux;

    taskENTER_CRITICAL();
    lux = g_lux;
    taskEXIT_CRITICAL();

    return (int)(lux * 10.0f + 0.5f);
}

uint8_t Display_GetValid(void)
{
    uint8_t v;

    taskENTER_CRITICAL();
    v = g_lux_valid;
    taskEXIT_CRITICAL();

    return v;
}

/* ==================================================================
 * 业务入口（采集 + 显示）
 *
 * ⚠️ 会创建 RTOS 对象 → 必须排在硬件初始化（BH1750_Init / OLED_Init）之后。
 * ================================================================== */
void Display_Start(void)
{
    if (I2C_BusInit() != 0)
    {
        uart_puts("ERR: i2c mutex\r\n");
        return;
    }

    /* 栈 256 字：sprintf 内部要 100+ 字节，加 16 字节缓冲和调用开销 */
    if (xTaskCreate(Task_Lux, "LUX", 256, NULL, 2, NULL) != pdPASS)
    {
        uart_puts("ERR: task lux\r\n");
        return;
    }
    if (xTaskCreate(Task_Display, "DISP", 256, NULL, 2, NULL) != pdPASS)
    {
        uart_puts("ERR: task disp\r\n");
        return;
    }

    uart_puts("display tasks created\r\n");
}
