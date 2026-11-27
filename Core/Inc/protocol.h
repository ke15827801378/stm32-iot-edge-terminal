/*
 * protocol.h —— 自定义二进制协议：帧格式定义 + 对外接口
 *
 * 帧格式（总长 = 6 + LEN 字节）：
 *
 *   +------+------+-----+-----+--------------+-------+-------+
 *   | 0xAA | 0x55 | CMD | LEN | PAYLOAD[LEN] | CRC_L | CRC_H |
 *   +------+------+-----+-----+--------------+-------+-------+
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

/* ---------------- 帧格式常量 ---------------- */
#define FRAME_HEAD0        0xAAu   /* 帧头第 1 字节 */
#define FRAME_HEAD1        0x55u   /* 帧头第 2 字节：0xAA55 是少见的字节组合，误判概率低 */
#define FRAME_MAX_PAYLOAD  64u	/* 负载上限 64 字节，够用，还可以让 Frame_t 直接放栈上（约 68 字节），不需要动态内存 */
#define FRAME_OVERHEAD     6u	/* 除负载外的固定开销：帧头 2 + CMD 1 + LEN 1 + CRC 2 */
#define FRAME_MAX_LEN      (FRAME_OVERHEAD + FRAME_MAX_PAYLOAD)   /* 单帧最大 70 字节 */

/* ---------------- 命令码 ---------------- */
/* 响应帧 = 请求命令码 | CMD_ACK_FLAG（0x80），一眼能看出是应答还是请求 */
typedef enum {
    CMD_READ_DATA   = 0x01,   /* 读实时数据：温度/湿度/光照 */
    CMD_SET_THRESH  = 0x02,   /* 设报警阈值（上限/下限） */
    CMD_READ_LOG    = 0x03,   /* 读历史日志 */
    CMD_SET_PERIOD  = 0x04,   /* 设采集周期 */
    CMD_RESET       = 0x05,   /* 系统复位 */
    CMD_READ_STATUS = 0x06,   /* 读系统状态：运行时长/栈水位 */
    CMD_ACK_FLAG    = 0x80    /* 应答标志位（不是独立命令，用来给上面几个"打标"） */
} CmdCode_t;

/* ---------------- 解析返回值 ---------------- */
/*
 * 这三个状态是整个协议模块的核心设计，调用者靠它决定"丢几个字节"：
 *   FRAME_OK   : 拿到一帧有效数据，*used = 帧长
 *   FRAME_MORE : 数据不够，一个字节都别丢，等下一批
 *   FRAME_SKIP : 这段不是帧，*used = 可安全丢弃的字节数
 *   FRAME_ERR  : 参数非法（一般是代码 bug，不是数据问题）
 */
typedef enum {
    FRAME_OK   =  1,
    FRAME_MORE =  0,
    FRAME_SKIP = -1,
    FRAME_ERR  = -2
} frame_ret_t;

/* ---------------- 解析结果 ---------------- */
/*
 * 定长结构，直接放栈上即可（约 68 字节），不需要 malloc：
 *   - 嵌入式里避免动态内存，养成习惯
 *   - 定长意味着一次 memcpy 就能整体搬走，适合放进队列传给其他任务
 * 注意：payload 只用前 len 个字节，剩余部分是上次解析的残留，不要读。
 */
typedef struct {
    uint8_t  cmd;                          /* 命令码 */
    uint8_t  len;                          /* 负载实际长度 0~64 */
    uint8_t  payload[FRAME_MAX_PAYLOAD];   /* 负载（64，只用前 len 字节） */
    uint16_t crc;                          /* 收到的 CRC 原值，便于调试打印 */
} Frame_t;

/* ---------------- 对外接口 ---------------- */

/* 计算 CRC16/MODBUS。标准向量："123456789" → 0x4B37 */
uint16_t crc16_modbus(const uint8_t *data, uint32_t len);

/* 组帧。成功返回整帧长度，参数非法返回 -1 */
int frame_pack(uint8_t cmd, const uint8_t *payload, uint8_t len,uint8_t *out, uint16_t out_size);

/* 解析。used 是输出参数，含义随返回值变化，见上面 frame_ret_t 的说明 */
frame_ret_t frame_parse(const uint8_t *buf, uint16_t buf_len,uint16_t *used, Frame_t *out);

#endif
