/*
 * w25q64.h —— W25Q64（8MB SPI Flash）最小驱动
 *
 * 只做日志要用的 6 个操作：读 ID / 读状态 / 写使能 / 扇区擦除 / 页写 / 读数据。
 * 不做：块擦除、写保护、掉电唤醒、双线/四线模式 —— 日志用不上。
 *
 * 硬件参数（数据手册）：
 *   容量 8MB = 2048 扇区 × 4KB = 32768 页 × 256B
 *   擦除最小单位 4KB（扇区）；写一页最多 256B，且**不能跨页**
 *   SPI mode 0，MSB first，命令 0x9F/0x05/0x06/0x20/0x02/0x03
 */

#ifndef W25Q64_H
#define W25Q64_H

#include <stdint.h>

/* CS 引脚：与 CubeMX 里配的 GPIO 保持一致（换脚只改这两行） */
#define W25Q64_CS_PORT      GPIOB
#define W25Q64_CS_PIN       GPIO_PIN_0

#define W25Q64_SECTOR_SIZE  4096u
#define W25Q64_PAGE_SIZE    256u
#define W25Q64_PAGE_COUNT   32768u     /* 8MB / 256 */

/* 返回：0 = 成功；-1 = SPI 传输失败；-2 = 超时（芯片一直忙） */
int W25Q64_ReadID(uint8_t id[3]);          /* 读ID，正常应是 EF 40 17（W25Q64） */
int W25Q64_EraseSector(uint32_t sector);   /* 擦除扇区sector（开写使能、擦、等待完成） */
int W25Q64_Write(uint32_t addr, const uint8_t *buf, uint16_t len);  /* 从addr开始写长度为len的数据buf（开写使能、写、等待完成） */
int W25Q64_Read(uint32_t addr, uint8_t *buf, uint16_t len);			/* 从addr开始读len个字节的数据到buf里 */

#endif
