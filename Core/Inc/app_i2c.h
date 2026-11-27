/*
 * app_i2c.h —— I2C1 的两个公共设施
 *
 * ① 总线锁：所有访问 I2C1 的代码都必须用 Lock/Unlock 包住整次传输；
 * ② 扫总线：换模块/换板子时第一时间靠它确认器件在不在。
 */

#ifndef APP_I2C_H
#define APP_I2C_H

#include <stdint.h>
#include "main.h"       /* I2C_HandleTypeDef / uint8_t */
#include "FreeRTOS.h"
#include "semphr.h"

/* 扫 0x08~0x77，返回扫到的设备数；found 可为 NULL */
int  I2C_ScanBus(I2C_HandleTypeDef *hi2c, uint8_t *found, int max);

int  I2C_BusInit(void);		/* 建互斥量：调度器启动前调用一次，0 = 成功 */
void I2C_BusLock(void);     /* 取锁：拿不到就让出 CPU，不是死等 */
void I2C_BusUnlock(void);	/* 放锁 */

#endif
