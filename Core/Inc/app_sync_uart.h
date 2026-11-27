#ifndef APP_SYNC_UART_H
#define APP_SYNC_UART_H

/* 通过 USART1 发一个以 '\0' 结尾的字符串（调试口，阻塞发送） */
void uart_puts(const char *s);

#endif
