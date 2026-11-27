/*
 * oled.h —— 0.96 寸 OLED（SSD1306，I2C 接口）驱动接口
 *
 * 只做三件事：初始化 / 清屏 / 在指定"行、列"显示一串 ASCII。
 * 暂时不做：画点画线、图片、中文字库、滚动
 *
 * 字库只做了 42 个字形（空格 - . / : = 0-9 A-Z），**小写会自动转大写**，节约空间
 */

#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include "main.h"       /* I2C_HandleTypeDef：不用 i2c.h，避免把驱动焊死在 I2C1 上 */

/* 一个字符 16 行 × 8 列， 屏幕被切成 64/16 行  128/8 列 */
#define OLED_ROW_MAX    4
#define OLED_COL_MAX    16

/*
 * 返回值统一约定：
 *   0  = 成功
 *  -1  = 参数错（句柄为空、行列越界）
 *  -2  = I2C 通信失败（没接上、总线被别人占着、地址不对）
 */
int  OLED_Init(I2C_HandleTypeDef *hi2c);	// 初始化OLED（上电延时100ms → 刷初始化序列 → 清屏）
int  OLED_Clear(void);	// 给OLED清屏
int  OLED_ShowString(uint8_t row, uint8_t col, const char *str);	//在OLED上画字符串

#endif
