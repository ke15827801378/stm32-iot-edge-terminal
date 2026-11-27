/*
 * app_proto.c —— 协议通道（USART2）：串口接收数据，任务处理数据
 *
 * 数据流【中断接收 + 环形缓冲 + 任务解析】：
 *   PC──串口 ──► USART2收1字节 ──► 串口中断回调 ──► 进环形缓冲 ──► 进解析缓冲
 *   ──► frame_parse解析 ──► 处理命令帧 ──►  组应答帧 ──► PC
 */

#include "esp8266.h"        /* Esp_RxByte / g_esp_rx_byte */
#include "app_param.h"
#include "app_log.h"
#include "app_proto.h"
#include "protocol.h"       /* 解析 frame_parse / 组帧 frame_pack / CRC16计算 Frame_t */
#include "usart.h"          /* huart2 */
#include "app_display.h"    /* Display_GetLux10 / GetValid / GetThreshLux10 / SetThreshLux10 */
#include "app_sync_uart.h"  /* uart_puts：走 USART1 调试口 */
#include "app_wdt.h"        /* Wdt_ReportProto() */
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define RX_RING_SIZE      256u						/* 环形缓冲区大小，2的幂次可以用位与代替求余 */
#define PROTO_STACK       384						/* 协议任务栈大小 */
#define PARSE_BUF_SIZE    (FRAME_MAX_LEN * 2u)     	/* 解析缓冲区，两帧长度，防止半帧堵死后一帧 */

/*
 * ----环形缓冲----
 * 始终留一个空位给写指针用，用于区分空或满，逻辑和实现最简单
 * 空条件：`s_rd == s_wr`
 * 满条件：`(s_wr +1) == s_rd`
 */
static uint8_t s_ring[RX_RING_SIZE];//环形缓冲区
static volatile uint16_t s_wr = 0;//环形缓冲区写指针，下一个字节"写进哪"，即指向的位置没数据
static volatile uint16_t s_rd = 0;//环形缓冲区取指针，下一个字节"从哪取"，即指向的位置有数据
static volatile uint32_t s_overflow = 0;//环形缓冲区溢出字节数
static uint8_t s_rx_byte;//串口接收到的数据
static TaskHandle_t s_task = NULL;//任务句柄（协议任务）

/* ==================================================================
 * 塞一个字节进环形缓冲区里
 * ================================================================== */
static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((s_wr + 1u) & (RX_RING_SIZE-1));

    if (next == s_rd)// 满了：丢新字节并计数，不覆盖旧数据
    {
        s_overflow++;
        return;
    }

    s_ring[s_wr] = b;
    s_wr = next;
}

/* ==================================================================
 * 环形缓冲区中取一个字节放到 out 里
 *
 * 返回：1 = 取到，0 = 空
 * ================================================================== */
static int ring_pop(uint8_t *out)
{
    if (s_rd == s_wr)
    {
        return 0;
    }

    *out   = s_ring[s_rd];
    s_rd = (uint16_t)((s_rd + 1u) & (RX_RING_SIZE-1));
    return 1;
}

/* ==================================================================
 * 串口接收完成回调：一个回调管两个串口
 *
 * 参数：
 *      UART_HandleTypeDef *huart : 哪个串口触发的（用 huart->Instance 区分）
 *
 * USART2（协议帧）：收 1 字节 → 进协议环形缓冲 → 叫醒协议任务
 * USART3（ESP-01S）：收 1 字节 → 进 esp8266 的环形缓冲（那边自己每 5ms 轮询，不用叫任务）
 *
 * 【为什么两个分支都要"存 → 挂 → 还"错误码】
 *     HAL_UART_Receive_IT() 内部会走 UART_Start_Receive_IT()，那里有一句
 *     huart->ErrorCode = HAL_UART_ERROR_NONE（stm32f4xx_hal_uart.c:3269）。
 *     而 HAL 在"非阻塞错误"（FE/NE）分支里是**先调本回调、后调 ErrorCallback**，
 *     不把错误码还回去，ErrorCallback 里永远看到 0x00 —— 等于瞎了。
 * ================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    /* ---- USART2：协议帧 ---- */
    if (huart->Instance == USART2)
    {
        ring_push(s_rx_byte);							// 字节丢进协议环形缓冲

        {
            uint32_t err_save = huart->ErrorCode;		// ① 存
            HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);	// ② 重挂（会清 ErrorCode）
            huart->ErrorCode |= err_save;			// ③ 还
        }

        BaseType_t hpw = pdFALSE;
        if (s_task != NULL)
        {
            vTaskNotifyGiveFromISR(s_task, &hpw);		// 叫醒协议任务
        }
        portYIELD_FROM_ISR(hpw);
    }
    /* ---- USART3：ESP-01S 的 AT 回显 ---- */
    else if (huart->Instance == USART3)
    {
        Esp_RxByte(g_esp_rx_byte);				// 字节丢进 esp8266 的环形缓冲

        {
            uint32_t err_save = huart->ErrorCode;
            (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&g_esp_rx_byte, 1u);
            huart->ErrorCode |= err_save;
        }
        /* 这里不叫任务：esp_wait() 是自己在任务里每 5ms 轮询缓冲的 */
    }
}

/* ==================================================================
 * 串口错误回调：**只计数，不打印**
 *
 * 【为什么必须重挂】HAL 遇到 ORE 会先 UART_EndRxTransfer()（关掉 RXNEIE/PEIE/EIE、
 *     RxState 置 READY），然后只调这个 __weak 空函数。不重挂就永久失聪。
 *
 * 【为什么不能在这里 HAL_UART_Transmit】发 20 字节 @115200 = 1.7 ms，这期间
 *     优先级更低的中断全被挡住。USART3 一个字节 87 µs → 1.7 ms 里 19 个字节被覆盖
 *     → ORE → ESP 的 "SEND OK" 丢字节 → publish fail。**中断里打印就是在造故障。**
 *     （USART2 的 FE 风暴 + 这行打印，就是"WiFi 连上了却发不出去"的真实原因。）
 *
 * 【看计数】在 Task_Net 的 5 s 循环里打（见 4.2 的"--- 0. 串口错误计数 ---"）
 * ================================================================== */
static volatile uint32_t s_err2_fe  = 0;        /* USART2 帧错/噪声（RX 悬空最常见） */
static volatile uint32_t s_err2_ore = 0;        /* USART2 溢出：真丢协议字节 */
static volatile uint32_t s_err3_ore = 0;        /* USART3 溢出：丢 AT 回显 → publish fail */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0u) { s_err2_ore++; }
        else                                               { s_err2_fe++;  }

        huart->ErrorCode = HAL_UART_ERROR_NONE;
        HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);                // ★ 重新挂上
    }
    else if (huart->Instance == USART3)
    {
        s_err3_ore++;                                               // USART3 只关心溢出

        huart->ErrorCode = HAL_UART_ERROR_NONE;
        (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&g_esp_rx_byte, 1u);   // ★ 重新挂上
    }
}

/* 给任务用的查询接口（app_proto.h 里声明） */
void Proto_ErrStats(uint32_t *fe2, uint32_t *ore2, uint32_t *ore3)
{
    if (fe2  != NULL) { *fe2  = s_err2_fe;  }
    if (ore2 != NULL) { *ore2 = s_err2_ore; }
    if (ore3 != NULL) { *ore3 = s_err3_ore; }
}

/* ==================================================================
 * 发一个应答帧
 *
 * 参数：
 *      uint8_t        cmd     : 命令码（ | 0x80，变成"应答帧"）
 *      const uint8_t *payload : 负载，可为 NULL
 *      uint8_t        len     : 负载长度
 * ================================================================== */
static void proto_send(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t out[FRAME_MAX_LEN];//帧数据缓冲区
    int     n;//整帧长度

    n = frame_pack((uint8_t)(cmd | CMD_ACK_FLAG), payload, len, out, sizeof(out));
    if (n < 0)//参数非法返回-1
    {
        uart_puts("proto: pack fail\r\n");
        return;
    }

    if (HAL_UART_Transmit(&huart2, out, (uint16_t)n, 100) != HAL_OK)
    {
        uart_puts("proto: tx fail\r\n");     /* gState 忙时 HAL 直接返回 BUSY，回包就丢了 */
    }
    HAL_UART_Transmit(&huart2, (const uint8_t *)"\n", 1, 10); // 换行
}

/* ==================================================================
 * 处理一个命令帧（0x01→读数据回7字节数据，0x02→设2字节阈值回原阈值，，0x03→读n条日志回至多3条日志数据）
 *
 * 参数：
 *      const Frame_t *f : frame_parse 提取出来的完整帧（cmd / len / payload 已填好）
 * ================================================================== */
static void proto_handle(const Frame_t *f)
{
    uint8_t  err = 0xFFu; // 约定：payload = 单字节 0xFF 表示"参数不合法"

    switch (f->cmd)
    {
		/* --- 0x01 读数据：回 7 字节数据 --- */
		case CMD_READ_DATA:
		{
	        if (f->len != 0u)
	        {
	            uart_puts("proto: data len!=0\r\n");
	            proto_send(CMD_READ_DATA, &err, 1);
	            break;
	        }

		    uint8_t  payload[7]; // 返回payload
			int lux10			= Display_GetLux10();
			uint16_t thresh10	= AppParam_GetThresh();		// 光照阈值，单位 0.1lux
			uint8_t alarm		= (Display_GetValid() != 0U && lux10 < thresh10) ? 1U : 0U; // 是否低于阈值
			float lux			= (float)lux10 / 10.0f;		// 光照数据单位 lux

			memcpy(&payload[0], &lux, 4);
			payload[4] = alarm;
			memcpy(&payload[5], &thresh10, 2);

			proto_send(CMD_READ_DATA, payload, 7);
			break;
		}
		/* --- 0x02 设阈值：收 2 字节阈值，回 2 字节阈值 --- */
		case CMD_SET_THRESH:
		{
			if (f->len != 2u)
			{
				uart_puts("proto: set len!=2\r\n");
				proto_send(CMD_SET_THRESH, &err, 1);
				break;
			}

			uint16_t thresh10;
			memcpy(&thresh10,&f->payload[0], 2);

			/* 合理性检查：0~65534 0.1lux。过大明显是失误多发了 0 */
			if (thresh10 > 10000u)
			{
				uart_puts("proto: set range\r\n");
				proto_send(CMD_SET_THRESH, &err, 1);
				break;
			}

			/* ① 先改内存：屏上立刻能看到新阈值 */
			AppParam_SetThresh(thresh10);

			/* ② 再回应答：擦一个扇区要 45~400 ms，绝不能顶在应答前面让 PC 干等 */
			proto_send(CMD_SET_THRESH, &f->payload[0], 2);

			/* ③ 最后落盘：失败了只影响"下次开机"，本次修改已经生效 */
			if (AppParam_Save() != 0)
			{
				uart_puts("param: save fail\r\n");
			}
			break;
		}
	    /* --- 0x03 读日志：收 2 字节起始序号 + 1 字节条数，回 1 字节条数 + 条数*16字节日志数据 --- */
	    case CMD_READ_LOG:
	    {
	        if (f->len != 3u)
	        {
	            uart_puts("proto: log len!=3\r\n");
	            proto_send(CMD_READ_LOG, &err, 1);
	            break;
	        }

	        uint8_t  payload[1 + 3 * LOG_REC_SIZE]; // 返回payload
	        uint8_t  n		= f->payload[2];		// 条数
	        uint16_t start	= (uint16_t)((uint16_t)f->payload[0] | ((uint16_t)f->payload[1] << 8)); // 起始序号
	        uint16_t i;
	        uint16_t cnt = 0;

	        if (n > 3u)n = 3u;	// 最多 3 条记录，payload长度不够
	        for (i = 0; i < n; i++)
	        {
	            LogRec_t rec;

	            if (AppLog_Get((uint16_t)(start + i), &rec) != 0)
	            {
	                break;	// 数据不够或SPI错误或超时，就回这么多
	            }
	            memcpy(&payload[1 + cnt * LOG_REC_SIZE], &rec, LOG_REC_SIZE);
	            cnt++;
	        }
	        payload[0] = (uint8_t)cnt;

	        proto_send(CMD_READ_LOG, payload, (uint8_t)(1 + cnt * LOG_REC_SIZE));
	        break;
	    }
		/* --- 其它命令：不认识的就不回，避免和"噪声"互相触发 --- */
		default:
		{
			uart_puts("proto: unknown cmd\r\n");
			break;
		}
    }
}

static uint8_t s_parse_buf[PARSE_BUF_SIZE];//解析缓冲区（俩帧长度）
static uint16_t s_parse_len = 0;//解析缓冲区数据长度

/* ==================================================================
 * 字节流解析器，解析缓冲区数据，并据情况处理解析缓冲区
 *
 * 为什么用 while 循环而不是"一次一帧"：
 *   一次串口读取可能带回 2 帧（粘包），frame_parse只解一帧，会把第二帧留在缓冲里等下次
 *   —— 下次没有新数据就永远不会再解，表现为"发得快就丢命令"。
 * ================================================================== */
static void proto_pump(void)
{
    uint16_t used = 0;//本次解析“消费/丢弃”了多少个字节
    Frame_t frame;//解析成功后的帧数据存放处
    frame_ret_t ret;//本次解析的返回值

    for (;;)
    {
        ret = frame_parse(s_parse_buf, s_parse_len, &used, &frame);//从接收到的字节流中提取出一个完整帧

        /*
			FRAME_OK：成功解析出一帧，长度为used，需丢弃这一帧数据
			FRAME_SKIP：有脏数据，需丢弃前面used个脏数据
			FRAME_MORE: 数据不够，需要继续接收，不用管
			FRAME_ERR：参数问题，先不处理
        */
        if (ret == FRAME_OK)
        {
            proto_handle(&frame);//处理这一帧
        }
        else if (ret == FRAME_MORE || ret == FRAME_ERR)
        {
            break;
        }

        /* 消费掉 used 个字节：把剩下的前移 */
        s_parse_len = (uint16_t)(s_parse_len - used);
        memmove(s_parse_buf, &s_parse_buf[used], s_parse_len);
    }
}

/* ==================================================================
 * 协议任务：拿环形缓冲区数据，转入解析缓冲区后，解析解析缓冲区数据
 * ================================================================== */
static void Task_Proto(void *argument)
{
    uint8_t b;

    (void)argument;

    s_task = xTaskGetCurrentTaskHandle();//返回当前任务句柄

    for (;;)
    {
        /* 1. 等字节（有就立刻醒；50ms 兜底防丢通知） */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

        Wdt_ReportProto(); // 报活（协议任务靠通知唤醒，最长 50ms 一轮）

        /* 2. 环形缓冲区数据转入解析缓冲区 */
        while (ring_pop(&b) != 0)
        {
            if (s_parse_len < PARSE_BUF_SIZE)
            {
                s_parse_buf[s_parse_len++] = b;
            }
            else
            {
                /* 俩帧长度的解析缓冲满了还没凑出帧：说明里面全是垃圾或半帧，整体放弃并重新找帧头 */
                s_parse_len = 0;
            }
        }

        /* 3. 解析解析缓冲区 */
        proto_pump();
    }
}

/* ==================================================================
 * 协议通道入口（对外）
 * ================================================================== */
void Proto_Start(void)
{
    if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1) != HAL_OK) // 挂第一枪，之后靠回调自己续
    {
        uart_puts("proto: rx arm fail\r\n"); /* 挂不上 = 一个字节都收不到 */
    }

    xTaskCreate(Task_Proto, "PROTO", PROTO_STACK, NULL, 3, NULL);

    uart_puts("proto task created\r\n");
}
