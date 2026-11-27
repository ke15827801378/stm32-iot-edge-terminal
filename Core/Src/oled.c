/*
 * oled.c —— SSD1306 OLED 驱动（I2C）
 *
 * 作用：从上到下从左到右画指定字符串。上层的业务（读传感器、判断阈值）一概不管。
 *
 * 硬件事实（数据手册 SSD1306）：
 *   7 位地址 0x3C
 *   每条事务：从机地址 + 控制字节 + 数据；控制字节 0x00 = 命令，0x40 = 显存数据
 *   显存 128 列 × 8 页，每列 1 字节，bit0 = 该页最上面一行
 */

#include "oled.h"
#include <stddef.h>
#include <string.h>

/* ---- 器件常量 ---- */
#define OLED_ADDR_7BIT      0x3C        // 7 位地址；HAL 要 8 位，所以发送时要 <<1
#define OLED_PAGE_MAX       8           // 8 页
#define OLED_COLUMN_MAX     128         // 128 列

/*
 * ---- 字模表在 oled_font.c 里，这里只声明 ----
 * 若在字模库中添加了字符和对应字模，需同步修改 OLED_FontMap_LEN
 *
*/
#define OLED_FontMap_LEN 42 // 字模库当前字符个数
extern const char    OLED_FontMap[]; // 字模库所有字符，顺序 = 字模表下标，供查找下标使用
extern const uint8_t OLED_Font8x16[OLED_FontMap_LEN][16]; // 每个字符的二进制字模

/* 保存总线句柄（Init 时赋值） */
static I2C_HandleTypeDef *s_hi2c = NULL;

/* ==================================================================
 * 内部：发一条命令给OLED
 *
 * 参数：
 *      uint8_t cmd : 命令字节
 *
 * 返回：
 *      0  = 成功
 *      -2 = I2C 失败
 * ================================================================== */
static int OLED_WriteCmd(uint8_t cmd)
{
    uint8_t buf[2];

    buf[0] = 0x00;      // 控制字节：后面一个是命令
    buf[1] = cmd;

    if (HAL_I2C_Master_Transmit(s_hi2c, (uint16_t)(OLED_ADDR_7BIT << 1),buf, 2, 100) != HAL_OK)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 内部：设置起始页地址和列地址
 *
 * 参数：
 *      uint8_t page : 页号 0~7
 *      uint8_t col  : 列号 0~127
 *
 * 返回：
 *      0  = 成功
 *      -2 = I2C 失败
 *
 * 原理：页寻址模式下，位置由"页 + 列"两个寄存器决定，其中
 *      列号被拆成低 4 位（0x00~0x0F）和高 4 位（0x10~0x1F）两条命令分别写。
 * ================================================================== */
static int OLED_SetCursor(uint8_t page, uint8_t col)
{
	/* 0xB0 ~ 0xB0 */
    if (OLED_WriteCmd((uint8_t)(0xB0 | (page & 0x07))) != 0)
    {
        return -2;
    }

    /* 0x00~0x0F */
    if (OLED_WriteCmd((uint8_t)(0x00 | (col & 0x0F))) != 0)
    {
        return -2;
    }

    /* 0x10~0x1F */
    if (OLED_WriteCmd((uint8_t)(0x10 | ((col >> 4) & 0x0F))) != 0)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 内部：写半个字符（8个字节）
 *
 * 参数：
 *      const uint8_t *data : 大小为8的数组，每个元素都是一字节
 *
 * 返回：
 *      0  = 成功
 *      -2 = I2C 失败
 * ================================================================== */
static int OLED_WriteData8(const uint8_t *data)
{
    uint8_t buf[9];

    buf[0] = 0x40;      // 控制字节：后面是显存数据
    memcpy(&buf[1], data, 8);

    if (HAL_I2C_Master_Transmit(s_hi2c, (uint16_t)(OLED_ADDR_7BIT << 1),buf, 9, 100) != HAL_OK)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 内部：查字符对应的字模表下标
 *
 * 参数：
 *      char ch : 要查的字符
 *
 * 返回：
 *      字模表中的下标；找不到就返回 0（即空格，屏幕上什么都不画）
 * ================================================================== */
static int OLED_FontIndex(char ch)
{
    const char *p;

    if (ch == '\0')
    {
        return 0;	// 拦截结束字符 `\0`，不让查表
    }

    p = strchr(OLED_FontMap, ch); // 返回字符串中指向字符ch的指针
    if (p == NULL)
    {
        return 0;	// 字库里没有 → 当空格处理，别画乱码
    }

    return (int)(p - OLED_FontMap);
}

/* ==================================================================
 * 内部：在某行某列画一个字符（屏幕被切成了 4行16列 个字符块）
 *
 * 参数：
 *      uint8_t row : 文本行 0~3，一行为2页
 *      uint8_t col : 文本列 0~15，一列为8列
 *      char    ch  : 字符（小写自动转大写）
 *
 * 返回：
 *      0  = 成功
 *      -2 = I2C 失败
 * ================================================================== */
static int OLED_ShowChar(uint8_t row, uint8_t col, char ch)
{
    const uint8_t *glyph;	//容量为16的一维数组，表示要画的字符的16个字节字模数据
    int            idx;		//要画的字符对应的字模表下标

    /* 只做了大写：小写统一抬上去，省掉一半字模，屏上也更清楚 */
    if (ch >= 'a' && ch <= 'z')
    {
        ch = (char)(ch + ( 'A' - 'a' ));
    }

    idx   = OLED_FontIndex(ch);
    glyph = OLED_Font8x16[idx];

    /* --- 设置上半字符起始地址 --- */
    if (OLED_SetCursor((uint8_t)(row * 2), (uint8_t)(col * 8)) != 0)
    {
        return -2;
    }
    /* --- 画上半字符 --- */
    if (OLED_WriteData8(&glyph[0]) != 0)
    {
        return -2;
    }

    /* --- 设置下半字符起始地址 --- */
    if (OLED_SetCursor((uint8_t)(row * 2 + 1), (uint8_t)(col * 8)) != 0)
    {
        return -2;
    }
    /* --- 画下半字符 --- */
    if (OLED_WriteData8(&glyph[8]) != 0)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 清屏，也即全部画空格（对外）
 *
 * 返回：
 *      0  = 成功
 *      -1 = 句柄还没初始化
 *      -2 = I2C 失败
 *
 * 为什么按"页 + 16 字节一块"写：
 *      整屏 1024 字节，一次发要 1026 字节的缓冲，太占栈；
 *      8 页 × 8 块 × 9 字节 = 576 次事务，一屏约 90ms，开机时等得起。
 * ================================================================== */
int OLED_Clear(void)
{
    static const uint8_t zeros[8] = { 0 };
    uint8_t page;
    uint8_t block;

    if (s_hi2c == NULL)
    {
        return -1;
    }

    for (page = 0; page < OLED_PAGE_MAX; page++)
    {
    	//设置起始地址
        if (OLED_SetCursor(page, 0) != 0)
        {
            return -2;
        }

        //画空格
        for (block = 0; block < (OLED_COLUMN_MAX / 8); block++)
        {
            if (OLED_WriteData8(zeros) != 0)
            {
                return -2;
            }
        }
    }

    return 0;
}

/* ==================================================================
 * 初始化（对外）
 *
 * 作用：上电延时100ms → 刷初始化序列 → 清屏
 *
 * 参数：
 *      I2C_HandleTypeDef *hi2c : 用哪条总线（本项目 &hi2c1）
 *
 * 返回：
 *      0  = 成功
 *      -1 = 参数错
 *      -2 = I2C 失败（模块没接、地址不对、总线被拉死）
 * ================================================================== */
int OLED_Init(I2C_HandleTypeDef *hi2c)
{
    /* 初始化序列：SSD1306 数据手册的推荐值，参数成对出现时按"命令 + 参数"两条发 */
    static const uint8_t init_cmds[] =
    {
        0xAE,           // 关显示
        0xD5, 0x80,     // 时钟分频 / 振荡频率
        0xA8, 0x3F,     // 多路复用比（128*64像素固定0x3F，128*32像素要改成0x1F）
        0xD3, 0x00,     // 显示偏移
        0x40,           // 起始行
        0x8D, 0x14,     // 开电荷泵（外部VCC供电就改成 0x10）
        0x20, 0x02,     // 页寻址模式!!!!
        0xA1,           // 段重映射（翻转左右方向就改成 0xA0）
        0xC8,           // COM 扫描反向（翻转上下方向就改成 0xC0）
        0xDA, 0x12,     // COM 引脚配置（128x64像素用 0x12，128x32像素用 0x02）
        0x81, 0xCF,     // 对比度（0x00~0xFF，越大越亮）
        0xD9, 0xF1,     // 预充电周期
        0xDB, 0x40,     // VCOMH 电压
        0xA4,           // 显示内容跟随显存（0xA5 会强制全亮，调试时可以用来确认屏是好的）
        0xA6,           // 正常显示（0xA7 是反色）
        0x2E,           // 关滚动
        0xAF            // 开显示
    };
    uint16_t i;

    if (hi2c == NULL)
    {
        return -1;
    }

    s_hi2c = hi2c; // 设置总线

    /* --- 1. 等模块上电稳定 ---
     * 手册要求 VCC 稳定后 ≥100ms 再发命令 */
    HAL_Delay(100);

    /* --- 2. 刷初始化序列 --- */
    for (i = 0; i < (uint16_t)sizeof(init_cmds); i++)
    {
        if (OLED_WriteCmd(init_cmds[i]) != 0)
        {
            return -2;
        }
    }

    /* --- 3. 清屏：上电后显存是随机内容，不清会看到雪花 --- */
    if (OLED_Clear() != 0)
    {
        return -2;
    }

    return 0;
}

/* ==================================================================
 * 某行某列开始画一行字符串（对外，唯一给业务用的接口）
 *
 * 参数：
 *      uint8_t     row : 文本行 0~3（第 0 行在屏幕最上面）
 *      uint8_t     col : 起始文本列 0~15
 *      const char *str : 以 '\0' 结尾的字符串；小写自动转大写；字库没有的字符画成空格
 *
 * 返回：
 *      0  = 成功
 *      -1 = 参数错（行/列越界、空指针）
 *      -2 = I2C 失败
 * ================================================================== */
int OLED_ShowString(uint8_t row, uint8_t col, const char *str)
{
    if (s_hi2c == NULL || str == NULL)
    {
        return -1;
    }

    if (row >= OLED_ROW_MAX || col >= OLED_COL_MAX)
    {
        return -1;
    }

    while (*str != '\0' && col < OLED_COL_MAX)
    {
        if (OLED_ShowChar(row, col, *str) != 0)
        {
            return -2;
        }

        str++;
        col++;
    }

    return 0;
}
