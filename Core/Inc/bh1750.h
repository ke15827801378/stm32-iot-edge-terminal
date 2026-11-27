/*
 * bh1750.h —— 光照传感器 BH1750（GY-302）
 *
 * 只做"把光照值读出来"，不打印、不建任务 —— 驱动层不依赖串口和 FreeRTOS。
 */

#ifndef BH1750_H
#define BH1750_H

#include <stdint.h>
#include "main.h"       /* I2C_HandleTypeDef */

/* 7 位地址：ADDR 接 GND/悬空 = 0x23；接 VCC = 0x5C */
#define BH1750_ADDR_7BIT    0x23

/* 返回：0 = 成功，-1 = 初始化失败，-2 = 读失败 */
int BH1750_Init(I2C_HandleTypeDef *hi2c);
int BH1750_ReadLux(I2C_HandleTypeDef *hi2c, float *lux);

#endif
