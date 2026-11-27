/*
 * protocol.c —— 自定义二进制协议：组帧 / 解析 / CRC16
 *
 * 帧格式（总长 = 6 + LEN 字节）：
 *   +------+------+-----+-----+-------------+-------+-------+
 *   | 0xAA | 0x55 | CMD | LEN | PAYLOAD[LEN]| CRC_L | CRC_H |
 *   +------+------+-----+-----+-------------+-------+-------+
 *   |<-- 帧 头 -->|<----- CRC 计算范围 ----->|
 */

#include "protocol.h"
#include <string.h>
#include <stdint.h>

/* ==================================================================
 * 计算 Modbus RTU 标准 CRC16 校验值；
 *
 * 参数：
 *      const uint8_t *data : 待计算CRC的数据缓冲区指针
 *      uint32_t len        : 待计算CRC的数据的字节长度
 *
 * 返回：
 *      uint16_t crc        : 算好的Modbus CRC16值
 * ================================================================== */
uint16_t crc16_modbus(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;  // CRC寄存器初始值，Modbus标准规定固定为0xFFFF
    uint32_t i;
    uint8_t  b;

    /* 防御性编程：如果传入空指针，直接返回初始值0xFFFF（作为异常标志） */
    if (data == NULL)
    {
        return crc;
    }

    /* 逐字节处理待计算数据 */
    for (i = 0; i < len; i++)
    {
        /* crc（16bit）异或上当前数据字节（8bit），crc高8位不变 */
        crc ^= (uint16_t)data[i];

        /* 处理当前crc的8个比特位 */
        for (b = 0; b < 8; b++)
        {
            if (crc & 0x0001u)
            {
                // 如果crc最低位是1：先整体右移1bit，再与多项式 0xA001 异或
                // 注：0xA001 是标准多项式 0x8005 的位反转（因为这里是右移处理）
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            }
            else
            {
                // 如果crc最低位是0：仅整体右移1bit
                crc = (uint16_t)(crc >> 1);
            }
        }
    }

    /* 返回最终CRC结果 */
    return crc;
}

/* ==================================================================
 * 组帧：将业务数据打包成符合协议的字节流（发送端使用）
 *
 * 作用：将CMD、LEN、PAYLOAD按格式拼接，计算CRC，并处理大小端问题。
 *
 * 参数：
 *      uint8_t cmd             : 命令码
 *      const uint8_t *payload  : 负载数据区(如果没有数据传NULL)
 *      uint8_t len             : 负载长度（0-64）
 *      uint8_t *out            : 输出缓冲区指针（由调用者分配）
 *      uint16_t out_size       : 输出缓冲区的总容量（防止越界）
 *
 * 返回：
 *      int total : 成功则返回整帧字节数（6 + len）；参数非法返回 -1
 * ================================================================== */
int frame_pack(uint8_t cmd, const uint8_t *payload, uint8_t len,uint8_t *out, uint16_t out_size)
{
    uint16_t total; // 整帧总长=帧开销+实际负载
    uint16_t crc;   // 校验位

    /* --- 1. 严密的参数校验（防御性编程，防止内存越界） --- */
    if (out == NULL)                 return -1; // 输出指针不能为空
    if (len > FRAME_MAX_PAYLOAD)     return -1; // 长度不能超过协议规定的最大值(64)
    total = (uint16_t)(FRAME_OVERHEAD + len);   // 整帧总长 = 6 + 实际负载长
    if (out_size < total)            return -1; // 外部给的数组太小，装不下整帧
    if (len > 0 && payload == NULL)  return -1; // 说了有数据但没给数据指针

    /* --- 2. 填充固定字段 --- */
    out[0] = FRAME_HEAD0;          // 0xAA
    out[1] = FRAME_HEAD1;          // 0x55
    out[2] = cmd;                  // 命令字
    out[3] = len;                  // 长度字

    /* --- 3. 拷贝有效数据（只在 LEN > 0 时拷贝，避免空指针） --- */
    if (len > 0) {
        memcpy(&out[4], payload, len);
    }

    /* --- 4. 计算 CRC 校验 --- */
    // 注意：CRC 计算范围是从 out[2] (即 CMD) 开始，长度为 2(CMD+LEN)+len(payload)
    // 帧头 0xAA 0x55 不参与计算
    crc = crc16_modbus(&out[2], (uint32_t)(2 + len));

    /* --- 5. 写入 CRC 校验值（小端序：低字节在前） --- */
    out[4 + len]     = (uint8_t)(crc & 0xFFu); // CRC 低 8 位放前面
    out[4 + len + 1] = (uint8_t)(crc >> 8);    // CRC 高 8 位放后面

    return (int)total; // 返回总长度，方便外部直接调用串口发送函数
}

/* ==================================================================
 * 解析：从接收到的字节流中提取出一个完整帧（接收端使用）
 *
 * 作用：处理串口数据流。处理“粘包”（一次收到多帧）和“断包”（一帧分多次收到）。
 * 原理：通过遍历寻找帧头，然后根据 LEN 提取并校验 CRC。如果失败则移位重试。
 *
 * 参数：
 *      const uint8_t *buf : 待解析的字节流
 *      uint16_t buf_len   : 当前已接收到的字节总数
 *      uint16_t *used     : 【核心出参】本次解析“消费/丢弃”了多少个字节。
 *                           * 如果返回 MORE：*used = 0（数据不够，一个字节都不要丢弃，等下次新数据拼上来）。
 *                           * 如果返回 SKIP：*used > 0（丢弃脏数据，或者只丢弃了一部分，让外部把数组左移）。
 *                           * 如果返回 OK：*used = 整帧长度（外部把这一帧拿走处理，剩下的数据左移）。
 *      Frame_t *out       : 解析成功后的帧数据存放处
 *
 * 返回：
 *      FRAME_OK   : 成功解析出一个完整合法的帧
 *      FRAME_MORE : 数据不够，需要继续接收
 *      FRAME_SKIP : 发现脏数据/校验失败，需要丢弃部分数据后重新解析
 *      FRAME_ERR  : 参数错误
 * ================================================================== */
frame_ret_t frame_parse(const uint8_t *buf, uint16_t buf_len,uint16_t *used, Frame_t *out)
{
    uint16_t i = 0;
    uint16_t total;
    uint16_t crc_calc, crc_recv;

    /* 指针非空校验 */
    if (used == NULL) return FRAME_ERR;
    *used = 0;
    if (buf == NULL || out == NULL) return FRAME_ERR;

    /* 最起码要收到 2 个字节才能凑齐帧头 */
    if (buf_len < 2) return FRAME_MORE;

    /* --- 阶段 1：寻找帧头 0xAA 0x55 --- */
    // 循环条件 i+1 < buf_len，确保不会访问越界（最多访问到 buf_len-2 和 buf_len-1）
    while ((uint16_t)(i + 1) < buf_len)
    {
        if (buf[i] == FRAME_HEAD0 && buf[i + 1] == FRAME_HEAD1) break;
        i++;
    }

    /* 如果找完了整个缓冲区还没找到帧头 */
    if ((uint16_t)(i + 1) >= buf_len) {
        // 比如收到 [0x12, 0x34, 0xAA]：最后一个 0xAA 可能是下一帧的开头
        // 所以不能全丢了，最后一个字节要留给下一次拼接。*used = 总长 - 1
        *used = (uint16_t)(buf_len - 1);
        return FRAME_SKIP;
    }

    /* 如果找到了帧头，但不在第 0 个位置（前面有脏数据） */
    if (i > 0) {
        // 告知外部把前面的 i 个脏字节丢掉，当前帧头移动到最前面
        *used = i;
        return FRAME_SKIP;
    }

    /* --- 阶段 2：校验长度 --- */
    /* 走到这里说明 buf[0]=0xAA, buf[1]=0x55。要拿到 LEN，至少需要 4 个字节(AA 55 CMD LEN) */
    if (buf_len < 4) return FRAME_MORE;

    /* 如果长度字非法（超过协议最大值 64 字节），说明这个 0xAA 0x55 是假帧头 */
    if (buf[3] > FRAME_MAX_PAYLOAD) {
        // 丢掉当前这个 0xAA55 (即 2 个字节)，让循环去后面重新找真正的帧头
        *used = 2;
        return FRAME_SKIP;
    }

    /* --- 阶段 3：判断整帧数据是否收全 --- */
    total = (uint16_t)(FRAME_OVERHEAD + buf[3]);// 完整帧长 = 固定开销(6) + 实际负载长(buf[3])
    if (buf_len < total) return FRAME_MORE; // 数据还没收全，继续等。可以多收，因为没影响

    /* --- 阶段 4：CRC 校验 --- */
    // 重新计算 CRC：范围是 CMD(即 buf[2]) 到 PAYLOAD 结束
    crc_calc = crc16_modbus(&buf[2], (uint32_t)(2 + buf[3]));

    // 提取接收到的 CRC（小端序：先收到的是低字节，再收到的是高字节）
    crc_recv = (uint16_t)((uint16_t)buf[4 + buf[3]] | ((uint16_t)buf[5 + buf[3]] << 8));

    /* 如果校验不一致，说明数据在传输中损坏了，或者这个 0xAA 0x55 也是假帧头 */
    if (crc_calc != crc_recv) {
        // 丢弃当前这个假帧头，然后返回 SKIP 让外部重新解析
        *used = 2;
        return FRAME_SKIP;
    }

    /* --- 阶段 5：校验通过，提取数据 --- */
    out->cmd = buf[2];
    out->len = buf[3];
    if (out->len > 0) {
        memcpy(out->payload, &buf[4], out->len);
    }
    out->crc = crc_recv;

    /* 告诉外部：一整个完整的帧已经被消耗掉了，把缓冲区指针往后移 total 字节 */
    *used = total;
    return FRAME_OK;
}

