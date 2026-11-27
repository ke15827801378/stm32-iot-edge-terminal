/*
 * app_i2c.c —— I2C1 总线锁 + 扫总线
 *
 * 为什么锁要包住"整次传输"而不是每字节：
 *   START/字节/STOP 是一个连续时序，中途换人会把帧拼坏 ——
 *   接收方看到的是拼接的怪物，不报错，只读出错值。
 */

#include "app_i2c.h"
#include "app_sync_uart.h"  /* uart_puts */
#include <stdio.h>

static SemaphoreHandle_t xMutexI2C;     // 保护 I2C1 的总线互斥量

/* ==================================================================
 * 扫总线：遍历 0x08~0x77，逐个问"你在吗"
 * 为什么地址范围是 0x08~0x77，因为 7 位从地址中，低位 8 个和高位 8 个协议保留地址，不能分配给普通从机设备。
 *
 * 参数：
 *      I2C_HandleTypeDef *hi2c : 用哪条总线
 *      uint8_t *found          : 输出数组，存 7 位地址，可为 NULL
 *      int      max            : found 容量
 *
 * 返回：扫到的设备个数
 * ================================================================== */
int I2C_ScanBus(I2C_HandleTypeDef *hi2c, uint8_t *found, int max)
{
    int     count = 0;
    uint8_t addr;
    char    buf[32];

    for (addr = 0x08; addr < 0x78; addr++)
    {
        /* 试 2 次、每次 10ms：有些器件上电后第一次会 NACK */
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1), 2, 10) == HAL_OK)
        {
            sprintf(buf, "  found 0x%02X\r\n", addr);
            uart_puts(buf);

            if (found != NULL && count < max)
            {
                found[count] = addr;
            }
            count++;
        }
    }

    return count;
}

/* ==================================================================
 * 总线锁
 *
 * 为什么封成函数：互斥量是本文件的 static，外面拿不到；
 * 而且"谁访问总线谁加锁"写在函数名里，比每个任务手写 take/give 更不容易漏。
 * ================================================================== */
int I2C_BusInit(void)
{
    if (xMutexI2C == NULL)
    {
        xMutexI2C = xSemaphoreCreateMutex();
    }

    return (xMutexI2C != NULL) ? 0 : -1;
}

void I2C_BusLock(void)
{
    if (xMutexI2C != NULL)
    {
        (void)xSemaphoreTake(xMutexI2C, portMAX_DELAY);
    }
}

void I2C_BusUnlock(void)
{
    if (xMutexI2C != NULL)
    {
        (void)xSemaphoreGive(xMutexI2C);
    }
}
