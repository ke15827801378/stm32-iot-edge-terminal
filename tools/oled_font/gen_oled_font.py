# -*- coding: utf-8 -*-
"""
gen_oled_font.py —— 生成 oled_font.c 里的 8x16 点阵字模

为什么留这个脚本：
    字模表不该手抄（95 个字符 × 16 字节，抄错一个 bit 就变成一个"歪字"，而且极难查）。
    以后要加字符（比如 '%'、'°'），只改下面的 MAP 再跑一遍，把输出整段贴进 oled_font.c 即可。

依赖：Pillow（本机 C:\\Windows\\Fonts\\consola.ttf 自带，不用下载字体）

用法：
    python gen_oled_font.py > oled_font_table.txt

编码规则（和 oled.c 一致）：
    每个字符 16 字节 = 8 列 × 2 页
    前 8 字节 = 上半页（bit0 = 第 0 行）
    后 8 字节 = 下半页（bit0 = 第 8 行）
    顺序必须与 OLED_FontMap 字符串一致
"""

from PIL import Image, ImageDraw, ImageFont

FONT_PATH = r"C:\Windows\Fonts\consola.ttf"
SIZE = 15          # 字号：实测 15 在 8x16 格子里不糊、不裁边
W, H = 8, 16       # 格子尺寸
BASELINE = 12      # 基线位置（第 12 行），下方 4 行留给 g/y/p 这类下伸部
THRESH = 110       # 二值化阈值：越低字越粗

# 只做这些字符。想加字符就往这里插，位置决定下标，别打乱顺序。
MAP = " -./:=0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"


def glyph(ch):
    """把一个字符渲染成 8x16 的列点阵，返回 16 字节"""
    img = Image.new("L", (W, H), 0)
    ImageDraw.Draw(img).text((W // 2, BASELINE), ch, font=ImageFont.truetype(FONT_PATH, SIZE),
                             fill=255, anchor="ms")
    px = img.load()
    lo, hi = [], []
    for x in range(W):
        b0 = b1 = 0
        for y in range(8):
            if px[x, y] > THRESH:
                b0 |= 1 << y
        for y in range(8, 16):
            if px[x, y] > THRESH:
                b1 |= 1 << (y - 8)
        lo.append(b0)
        hi.append(b1)
    return lo + hi


if __name__ == "__main__":
    print('const char OLED_FontMap[] = "%s";' % MAP)
    print()
    print("const uint8_t OLED_Font8x16[%d][16] =" % len(MAP))
    print("{")
    for ch in MAP:
        b = glyph(ch)
        print("    /* '%s' */" % ch)
        print("    { " + ", ".join("0x%02X" % v for v in b[:8]) + ",")
        print("      " + ", ".join("0x%02X" % v for v in b[8:]) + " },")
    print("};")
