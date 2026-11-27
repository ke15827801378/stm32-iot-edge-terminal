/*
 * w25q64.c —— W25Q64 最小驱动
 *
 * 三个必须记住的 Flash 事实：
 *   ① 写之前必须先"写使能"（0x06），而且**每条写/擦命令前都要重新发一次** ——
 *      芯片执行完一条写/擦会自动清掉 WEL 位；
 *   ② 写/擦是"慢操作"：命令发完芯片自己干，此时**读状态寄存器 bit0(BUSY)=1**，
 *      必须等它变 0 才能发下一条命令，否则会被忽略；
 *   ③ 只能 1→0，0→1 必须整扇区擦除。所以"改一个字节"= 读整扇区 → 改 → 擦 → 写回。
 */

#include "w25q64.h"
#include "spi.h"            /* hspi1 */
#include "main.h"           /* GPIOB / GPIO_PIN_0 / HAL_GPIO_WritePin */
#include "FreeRTOS.h"
#include "task.h"

/* ---- 命令码 ---- */
#define CMD_JEDEC_ID        0x9Fu /* 读厂商芯片ID */
#define CMD_READ_STATUS1    0x05u /* 读状态寄存器 */
#define CMD_WRITE_ENABLE    0x06u /* 开写使能 */
#define CMD_SECTOR_ERASE    0x20u /* 擦扇区 */
#define CMD_PAGE_PROGRAM    0x02u /* 写数据 */
#define CMD_READ_DATA       0x03u /* 读数据 */

/* ---- CS 控制：一次事务 = 拉低 → 收发 → 拉高 ---- */
static void cs_low(void)
{
    HAL_GPIO_WritePin(W25Q64_CS_PORT, W25Q64_CS_PIN, GPIO_PIN_RESET);
}

static void cs_high(void)
{
    HAL_GPIO_WritePin(W25Q64_CS_PORT, W25Q64_CS_PIN, GPIO_PIN_SET);
}

/* ==================================================================
 * 读厂商芯片ID ：用来识别型号、确认容量
 *
 * 参数：uint8_t id[3] : 输出，W25Q64 正常是 {0xEF, 0x40, 0x17}
 * ================================================================== */
int W25Q64_ReadID(uint8_t id[3])
{
    uint8_t cmd = CMD_JEDEC_ID;
    uint8_t dummy[3] = { 0xFF, 0xFF, 0xFF };

    cs_low();
    if (HAL_SPI_Transmit(&hspi1, &cmd, 1, 100) != HAL_OK)
    {
        cs_high();
        return -1;
    }
    if (HAL_SPI_TransmitReceive(&hspi1, dummy, id, 3, 100) != HAL_OK)
    {
        cs_high();
        return -1;
    }
    cs_high();

    return 0;
}

/* ==================================================================
 * 读状态寄存器并等芯片空闲（BUSY=0）
 *
 * 参数：uint32_t timeout_ms : 最多等多久（页写给 10，扇区擦除给 500）
 * 返回：0 = 已空闲；-1 = SPI 失败；-2 = 超时，仍忙
 * ================================================================== */
static int w25_wait_ready(uint32_t timeout_ms)
{
    uint8_t cmd = CMD_READ_STATUS1;
    uint8_t dummy = 0xFF;			//哑字节
    uint8_t sr = 0xFF;				//接收字节
    uint32_t t0 = HAL_GetTick();

    for (;;)
    {
        cs_low();
        if (HAL_SPI_Transmit(&hspi1, &cmd, 1, 100) != HAL_OK)
        {
            cs_high();
            return -1;
        }
        /* 读 1 字节也必须发哑字节 */
        if (HAL_SPI_TransmitReceive(&hspi1, &dummy, &sr, 1, 100) != HAL_OK)
        {
            cs_high();
            return -1;
        }
        cs_high();

        if ((sr & 0x01u) == 0u)
        {
            return 0;	// bit0 = BUSY = 0 表示空闲
        }
        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            return -2;	// 超时了，还在忙
        }
        vTaskDelay(1);	// 让出 CPU，避免死等
    }
}

/* ==================================================================
 * 开写使能：每条写/擦之前都要开一次
 *
 *  返回：0 成功；-1 SPI 失败；
 * ================================================================== */
static int w25_write_enable(void)
{
    uint8_t cmd = CMD_WRITE_ENABLE;

    cs_low();
    if (HAL_SPI_Transmit(&hspi1, &cmd, 1, 100) != HAL_OK)
    {
        cs_high();
        return -1;
    }
    cs_high();

    return 0;
}

/* ==================================================================
 * 擦除扇区sector（开写使能、擦、等待完成）
 *
 * 参数：uint32_t sector : 扇区号（0 ~ 2047），内部换算成地址
 * 返回：0 成功；-1 SPI 失败；-2 超时，仍忙
 * ================================================================== */
int W25Q64_EraseSector(uint32_t sector)
{
    if (sector >= 2048u)return -1;

    /* 开写使能 */
    if (w25_write_enable() != 0)return -1;
    /* 擦除目标扇区 */
    uint8_t cmd = CMD_SECTOR_ERASE;
    uint32_t addr = sector * W25Q64_SECTOR_SIZE;
    uint8_t buf[4];
    buf[0] = (uint8_t)cmd;
    buf[1] = (uint8_t)(addr >> 16);     // SPI Flash 要求高位先发（大端）
    buf[2] = (uint8_t)(addr >> 8);
    buf[3] = (uint8_t)(addr);
    cs_low();
    if (HAL_SPI_Transmit(&hspi1, buf, 4, 100) != HAL_OK)
    {
        cs_high();
        return -1;
    }
    cs_high();

    return w25_wait_ready(400u);    // 手册最坏 400ms
}

/* ==================================================================
 * 从地址addr开始写长度为len的数据buf（开写使能、写、等待完成）
 *
 * 参数：
 *      uint32_t addr        : 目标地址（从 0 开始）
 *      const uint8_t *buf   : 待写数据
 *      uint16_t len         : 数据长度（1~256，且 addr%256 + len <= 256）
 *
 * 返回：0 成功；-1 参数/SPI 错误；-2 超时
 * ================================================================== */
int W25Q64_Write(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u || len > W25Q64_PAGE_SIZE ||
    		((addr % W25Q64_PAGE_SIZE) + len) > W25Q64_PAGE_SIZE)
    {
        return -1;	// 参数错误
    }

    if (w25_write_enable() != 0)    return -1;	// SPI 错误

    uint8_t cmd[4];
    cmd[0] = CMD_PAGE_PROGRAM;
    cmd[1] = (uint8_t)(addr >> 16);
    cmd[2] = (uint8_t)(addr >> 8);
    cmd[3] = (uint8_t)(addr);

    cs_low();
    if (HAL_SPI_Transmit(&hspi1, cmd, 4, 100) != HAL_OK)
    {
        cs_high();
        return -1;	// SPI 错误
    }
    if (HAL_SPI_Transmit(&hspi1, (uint8_t *)buf, len, 200) != HAL_OK)
    {
        cs_high();
        return -1;	// SPI 错误
    }
    cs_high();

    return w25_wait_ready(20u);     // 页写典型 0.7~3ms，给 20 足够
}

/* ==================================================================
 * 从addr开始读len个字节的数据到buf里（本项目从头开始读，使用32个扇区即最多读 32*4096 字节，这里暂时不管）
 *
 *  返回：0 成功；-1 参数/SPI 错误；-2 超时
 * ================================================================== */
int W25Q64_Read(uint32_t addr, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u)return -1;

    uint8_t cmd[4];
    cmd[0] = CMD_READ_DATA;
    cmd[1] = (uint8_t)(addr >> 16);
    cmd[2] = (uint8_t)(addr >> 8);
    cmd[3] = (uint8_t)(addr);

    cs_low();
    if (HAL_SPI_Transmit(&hspi1, cmd, 4, 100) != HAL_OK)
    {
        cs_high();
        return -1;
    }
    /* 使用定长变量，通过循环来使用定长数组收发不定长数据 */
	static uint8_t dummy[64];
	uint8_t *p = buf;
	uint16_t left = 0;//数据区左边界
	while (left < len)
	{
		uint16_t chunk = (len - left > 64u) ? 64u : len - left;//这一轮需要收发的数据的长度，最长为64
		if (HAL_SPI_TransmitReceive(&hspi1, dummy, p, chunk, 200) != HAL_OK)
		{
			cs_high();
			return -1;
		}
		p    += chunk;
		left += chunk; // 右移边界
	}
    cs_high();

    return 0;
}
