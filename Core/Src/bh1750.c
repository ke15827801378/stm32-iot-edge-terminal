/*
 * bh1750.c —— 光照传感器 BH1750 驱动
 *
 * 硬件事实（数据手册）：
 *   命令 0x01 = 上电，0x10 = 连续高分辨率模式（每 120ms 自己刷新一次）
 *   读 2 字节，lux = (MSB<<8 | LSB) / 1.2
 *
 * 为什么用连续模式而不是单次模式：
 *   单次模式每次都要"发命令 → 等 180ms → 读 → 自动待机"，调用者必须阻塞；
 *   连续模式上电后自己刷新，读的时候直接拿最新值，适合"每秒采一次"。
 */

#include "bh1750.h"
#include <stddef.h>

/* ==================================================================
 * 初始化：上电 → 连续高分辨率模式 → 等第一次转换
 *
 * 参数：I2C_HandleTypeDef *hi2c : 用哪条 I2C（本项目 &hi2c1）
 * 返回：0 = 成功，-1 = I2C 通信失败
 *
 * ⚠️ 本函数里有 HAL_Delay(180)，必须在任何 RTOS 对象创建之前调用。
 * ================================================================== */
int BH1750_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t cmd;

    if (hi2c == NULL)
    {
        return -1;
    }

    /* --- 1. 上电 --- */
    cmd = 0x01;     // Power On
    if (HAL_I2C_Master_Transmit(hi2c, (uint16_t)(BH1750_ADDR_7BIT << 1), &cmd, 1, 100) != HAL_OK)
    {
        return -1;      // 命令都发不进去，后面不用试了
    }

    /* --- 2. 连续高分辨率模式 --- */
    cmd = 0x10;     // Continuous H-Resolution
    if (HAL_I2C_Master_Transmit(hi2c, (uint16_t)(BH1750_ADDR_7BIT << 1),
                                &cmd, 1, 100) != HAL_OK)
    {
        return -1;
    }

    /* --- 3. 等第一次转换（积分时间 120ms，手册建议 180ms 内别读）--- */
    HAL_Delay(180);

    return 0;
}

/* ==================================================================
 * 读一次光照
 *
 * 参数：
 *      I2C_HandleTypeDef *hi2c : 用哪条 I2C
 *      float *lux              : 输出，单位 lx
 *
 * 返回：0 = 成功；-1 = 参数错；-2 = I2C 读失败（多半是总线被别的任务占着）
 * ================================================================== */
int BH1750_ReadLux(I2C_HandleTypeDef *hi2c, float *lux)
{
    uint8_t buf[2];

    if (hi2c == NULL || lux == NULL)
    {
        return -1;
    }

    /* 连续模式下器件里一直是最新值，直接读 2 字节，不用先发"读命令" */
    if (HAL_I2C_Master_Receive(hi2c, (uint16_t)(BH1750_ADDR_7BIT << 1), buf, 2, 100) != HAL_OK)
    {
        return -2;
    }

    /* 大端：先收到高字节 */
    *lux = (float)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]) / 1.2f;

    return 0;
}
