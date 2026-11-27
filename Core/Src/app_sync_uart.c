/*
 * app_sync_uart.c —— 调试打印（USART1 / 板载 CH340）
 *
 * 为什么单独一个文件：
 *   所有模块都要打印，但谁都不该去 include HAL 和 usart.h；封一个函数，依赖只在这一处。
 *
 * 为什么不用 printf 重定向：printf 不可重入、内部有缓冲、多任务同时打会串数据。
 */

#include "app_sync_uart.h"
#include "usart.h"          /* huart1 */
#include <string.h>

void uart_puts(const char *s)
{
    if (s == NULL)
    {
        return;
    }

    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}
