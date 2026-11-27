/*
 * app_proto.h —— 协议通道（USART2）对外入口
 *
 * 这一层只做"字节进、字节出"：收包、组帧、按命令应答。
 * 它不碰 I2C、不碰屏 —— 需要的数据向 app_display 要（getter），要改的东西也交给它（setter）。
 */

#ifndef APP_PROTO_H
#define APP_PROTO_H

#include <stdint.h>

/* 挂接收中断 + 建协议任务；由 App_Init() 在调度器启动前调用一次 */
void Proto_Start(void);
/* 串口错误计数：fe2/ore2 = USART2，ore3 = USART3。中断里只加数 */
void Proto_ErrStats(uint32_t *fe2, uint32_t *ore2, uint32_t *ore3);

#endif
