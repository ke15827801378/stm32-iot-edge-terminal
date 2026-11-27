@echo off & chcp 65001 >nul & set PYTHONIOENCODING=utf-8 & (python -x "%~f0" || py -3 -x "%~f0") & echo. & pause & exit /b
# -*- coding: utf-8 -*-
"""
自定义协议命令帧生成器 / 解析器（双击本文件运行）

第 1 行是给 cmd.exe 的启动命令，Python 用 -x 跳过它 -- 所以一个 .bat 文件就够，不用配套 .py。

四个功能：
    0) 解析帧数据：粘一串 HEX 进去，逐字段拆开并校验 CRC（含日志记录的逐条校验）
    1) 读数据  ：无参数，给出发送帧 + 预期应答（数据区不固定，用 xx / ?? 占位）
    2) 设阈值  ：填阈值，给出发送帧 + 预期应答（回显该阈值，数据固定）
    3) 读日志  ：填起始序号和条数，给出**一页或多页**请求帧（应答最多 3 条/页）
       环形语义：序号 0 = 当前保留的**最老**一条；写满一圈后有效条数在 7906~8160 之间抖动，
       所以"读最近 N 条"要用 起始序号 = valid - N（valid 打印在开机那行日志里）。

帧结构（与 protocol.h 一致）：
    AA 55 | CMD | LEN | PAYLOAD[LEN] | CRC_L CRC_H
    CRC16/MODBUS：初值 0xFFFF、多项式 0xA001，只算「CMD+LEN+PAYLOAD」，帧头不参与

日志记录结构（与 app_log.h 一致，16 字节，小端）：
    magic  u16 = 0xA55A | seq u16 | tick u32 | lux10 u16 | thresh10 u16
    flags  u8（bit0=报警） | rsvd u8 | crc u16（校验前 14 字节）
"""

import struct
import sys
import unicodedata

CMD_READ_DATA = 0x01
CMD_SET_THRESH = 0x02
CMD_READ_LOG = 0x03
ACK = 0x80

REC_SIZE = 16
REC_MAGIC = 0xA55A
REC_LOG_PER_FRAME = 3          # 一帧最多带 3 条记录（1+3×16=49 ≤ payload 上限 64）

COLON_COL = 28                  # 冒号所在的显示列（中文按 2 列算）


# ======================================================================
# 协议核心
# ======================================================================
def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def pack(cmd, payload=b""):
    body = bytes([cmd, len(payload)]) + payload
    c = crc16(body)
    return bytes([0xAA, 0x55]) + body + bytes([c & 0xFF, c >> 8])


def hexs(data):
    return " ".join("%02X" % b for b in data)


# ======================================================================
# 排版小工具
# ======================================================================
def dwidth(s):
    """显示宽度：中文占 2 列，用于让冒号对齐"""
    w = 0
    for ch in s:
        w += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return w


def arrow_line(label, data_text):
    """ 发送帧（ 6 字节）          ：->AA 55 01 00 00 20<- """
    pad = max(0, COLON_COL - 1 - dwidth(label))
    return " " + label + " " * pad + "：" + "->" + data_text + "<-"


def box_top():
    print("--".join(["↓"] * 25))
    print()


def box_bottom():
    print()
    print("--".join(["↑"] * 25))


def print_header():
    print("=" * 60)
    print()
    print(" 自定义协议命令帧生成器")
    print()
    print("帧格式（总长 = 6 + LEN 字节）：")
    print("+------+------+-----+-----+-----------------+---------+---------+")
    print(" | 0xAA | 0x55  | CMD | LEN | PAYLOAD[LEN]  |  CRC_L   |  CRC_H  |")
    print("+------+------+-----+-----+-----------------+---------+---------+")
    print(" |<--- 帧头 --->|<------ CRC 计算范围 ------>|")
    print()
    print("=" * 60)


# ======================================================================
# 输入小工具
# ======================================================================
def ask_choice():
    while True:
        s = input(" 请选择 0/1/2/3：").strip()
        if s in ("0", "1", "2", "3"):
            return int(s)
        print(" 输入不对：只能输 0 / 1 / 2 / 3")


def ask_thresh():
    while True:
        s = input(" 请输入阈值1~10000（单位 0.1 lux） ：").strip()
        if s.isdigit():
            v = int(s)
            if 1 <= v <= 10000:
                return v
            print(" 输入不对：固件只接受 1~10000（0.1~1000.0 lux），超了会被回 0xFF 拒收")
        else:
            print(" 输入不对：只能是 1~10000 的整数")


def ask_uint(prompt, lo, hi):
    while True:
        s = input(prompt).strip()
        if s.isdigit():
            v = int(s)
            if lo <= v <= hi:
                return v
        print(" 输入不对：只能是 %d~%d 的整数" % (lo, hi))


def ask_float(prompt):
    while True:
        s = input(prompt).strip()
        try:
            v = float(s)
            if 0.0 <= v <= 6553.5:
                return v
        except ValueError:
            pass
        print("     输入不对：请输 0 ~ 6553.5 的数（例如 312.5）")


def ask_yes(prompt):
    return input(prompt).strip().lower() in ("y", "yes", "1", "是")


def ask_hex_frame():
    """让用户粘一串 HEX，返回 bytes；不合法返回 None"""
    s = input(" 请粘贴帧（如 AA 55 01 00 00 20）：")
    s = s.replace(",", " ").replace("0x", " ").replace("0X", " ")
    try:
        return bytes.fromhex(s)
    except ValueError:
        print("\n 解析失败：不是合法的 HEX（每个字节两位十六进制）")
        return None


# ======================================================================
# 负载解码（生成和解析共用）
# ======================================================================
def cmd_title(cmd):
    is_ack = bool(cmd & ACK)
    base = cmd & 0x7F
    if base == CMD_READ_DATA:
        name = "读数据 READ_DATA"
    elif base == CMD_SET_THRESH:
        name = "设阈值 SET_THRESH"
    elif base == CMD_READ_LOG:
        name = "读日志 READ_LOG"
    else:
        name = "未知命令 0x%02X" % base
    if is_ack:
        return "0x%02X = 0x%02X|0x80  应答 · %s" % (cmd, base, name)
    return "0x%02X  请求 · %s" % (cmd, name)


def decode_record(b):
    """把 16 字节记录拆成 ['seq=12', 'tick=34005ms', ...]；顺带校验 magic 和记录 CRC"""
    if len(b) < REC_SIZE:
        return ["记录不足 16 字节（%d 字节），不完整" % len(b)]

    magic, seq, tick, lux10, th10, flags, rsvd, crc = struct.unpack("<HHIHHBBH", b[:REC_SIZE])
    out = []
    out.append("seq=%d" % seq)
    out.append("tick=%dms" % tick)
    out.append("lux=%.1f lx" % (lux10 / 10.0))
    out.append("thresh=%.1f lx" % (th10 / 10.0))
    out.append("alarm=%d" % (flags & 1))

    if magic != REC_MAGIC:
        out.append("magic=0x%04X 错（应为 0xA55A）" % magic)
    elif crc16(b[:14]) != crc:
        out.append("记录CRC错（算得 0x%04X，收到 0x%04X）" % (crc16(b[:14]), crc))
    else:
        out.append("magic/CRC OK")
    return out


def decode_payload(cmd, payload):
    """把数据区拆成 ['lux = 312.5 lx', 'alarm = 0', ...]"""
    out = []
    is_ack = bool(cmd & ACK)
    base = cmd & 0x7F

    if is_ack and len(payload) == 1 and payload[0] == 0xFF:
        return ["错误码 = 0xFF（板子拒收：长度不对 / 阈值超范围 / 序号越界）"]

    # ---- 0x01 读数据 ----
    if is_ack and base == CMD_READ_DATA and len(payload) == 7:
        lux = struct.unpack("<f", payload[0:4])[0]
        thresh = struct.unpack("<H", payload[5:7])[0]
        out.append("lux = %.1f lx" % lux)
        out.append("alarm = %d（1 = 低于阈值）" % payload[4])
        out.append("阈值 = %.1f lx" % (thresh / 10.0))
        return out

    # ---- 0x02 设阈值 ----
    if is_ack and base == CMD_SET_THRESH and len(payload) == 2:
        out.append("生效阈值 = %.1f lx" % (struct.unpack("<H", payload)[0] / 10.0))
        return out
    if (not is_ack) and base == CMD_SET_THRESH and len(payload) == 2:
        out.append("目标阈值 = %.1f lx" % (struct.unpack("<H", payload)[0] / 10.0))
        return out

    # ---- 0x03 读日志：请求 ----
    if (not is_ack) and base == CMD_READ_LOG and len(payload) == 3:
        start = struct.unpack("<H", payload[0:2])[0]
        out.append("起始序号 = %d" % start)
        out.append("条数 = %d%s" % (payload[2], "" if payload[2] <= REC_LOG_PER_FRAME
                                    else "（超过 3，板子会截断）"))
        return out

    # ---- 0x03 读日志：应答 ----
    if is_ack and base == CMD_READ_LOG and len(payload) >= 1:
        cnt = payload[0]
        need = 1 + cnt * REC_SIZE
        out.append("本页条数 = %d" % cnt)
        if len(payload) != need:
            out.append("长度对不上：LEN 说 %d 字节，按 cnt 算应是 %d 字节" % (len(payload), need))
            return out
        if cnt == 0:
            out.append("（没有更多日志了：日志为空，或起始序号已越过有效条数）")
            return out

        # 逐条解码，顺带算相邻两条的 tick 差 -- 这是"地址有没有算错一格"最快的判据：
        # 地址错一格会读到相邻记录，dt 会出现负值或大幅跳变（正常连续采集应≈采集周期）。
        prev_tick = None
        first_tick = None
        last_tick = None
        for i in range(cnt):
            off = 1 + i * REC_SIZE
            body = payload[off:off + REC_SIZE]
            tick = struct.unpack("<I", body[4:8])[0]

            parts = decode_record(body)
            if prev_tick is not None:
                parts.append("Δt=%+dms" % (tick - prev_tick))
            if first_tick is None:
                first_tick = tick
            last_tick = tick
            prev_tick = tick
            out.append("记录 %d：%s" % (i, " | ".join(parts)))

        if cnt >= 2:
            span = last_tick - first_tick
            out.append("本页 tick 跨度 = %d ms（%d 条，平均 %d ms/条）"
                       % (span, cnt, span // (cnt - 1)))
        out.append("提示：记录里的 seq 是写入时的全局下标（< 65536 时就是「第几条」），可用来核对起始序号")
        return out

    if len(payload) == 0:
        out.append("（空）")
    else:
        out.append("原始数据 %s（长度 %d，无解码规则）" % (hexs(payload), len(payload)))
    return out


# ======================================================================
# 功能 1/2/3：生成帧
# ======================================================================
def show_frame(cmd, payload):
    tx = pack(cmd, payload)

    print()
    box_top()
    print(arrow_line("发送帧（%2d 字节）" % len(tx), hexs(tx)))

    if cmd == CMD_SET_THRESH:
        rsp = pack(CMD_SET_THRESH | ACK, payload)      # 应答回显该阈值，数据固定
        print(arrow_line("预期应答（%2d 字节）" % len(rsp), hexs(rsp)))
        box_bottom()
    else:
        print(arrow_line("预期应答（%2d 字节）" % 13,
                         "AA 55 81 07 xx xx xx xx xx xx xx ?? ??"))
        box_bottom()

        if ask_yes("\n 需要按假定值算真实 CRC 吗？(y/N)："):
            lux = ask_float("\n  假定 lux（例如 312.5）：")
            th = ask_float("  假定当前阈值 lux（例如 200.0）：")
            th10 = int(round(th * 10))
            alarm = 1 if lux < th else 0
            body = struct.pack("<f", lux) + bytes([alarm]) + struct.pack("<H", th10)
            rsp = pack(CMD_READ_DATA | ACK, body)
            print()
            print(arrow_line("假定完整应答（%2d 字节）" % len(rsp), hexs(rsp)))


def show_log_frames(start, count):
    """0x03：一页最多 3 条，多页就逐页给出请求帧"""
    pages = []
    left = count
    s = start
    while left > 0:
        n = REC_LOG_PER_FRAME if left > REC_LOG_PER_FRAME else left
        pages.append((s, n))
        s += n
        left -= n

    print()
    print(" 起始序号 %d，共 %d 条 → 分 %d 页（每页最多 3 条）" % (start, count, len(pages)))
    box_top()
    for idx, (ss, n) in enumerate(pages, 1):
        tx = pack(CMD_READ_LOG, struct.pack("<HB", ss, n))
        print(arrow_line("第%d页 请求（%2d 字节）" % (idx, len(tx)), hexs(tx)))
        print(arrow_line("  预期应答（%2d 字节）" % (6 + 1 + n * REC_SIZE),
                         "AA 55 83 %02X < %d 条 × 16 字节 > ?? ??" % (1 + n * REC_SIZE, n)))
    box_bottom()

    print()
    print(" 说明：应答里每条 16 字节按【记录结构】排，直接粘回菜单 0 就能逐条解码并校验 CRC。")
    print("      每页发完都要等回包；若某页返回条数 0，说明已经读到有效条数之外，后面不用再发。")
    print("      单帧最多 3 条是协议上限（1+3×16=49 ≤ payload 64），所以 %d 条要发 %d 次。"
          % (count, len(pages)))


# ======================================================================
# 功能 0：解析帧
# ======================================================================
def parse_frame():
    frame = ask_hex_frame()
    if frame is None:
        return

    n = len(frame)
    print()
    box_top()
    print(arrow_line("输入帧（%2d 字节）" % n, hexs(frame)))

    if n < 6:
        print(" 太短了：最小一帧 6 字节（帧头2 + CMD + LEN + CRC2）")
        box_bottom()
        return

    if frame[0] != 0xAA or frame[1] != 0x55:
        print(" 帧头不对：应该是 AA 55，实际是 %02X %02X" % (frame[0], frame[1]))
        box_bottom()
        return

    cmd = frame[2]
    ln = frame[3]
    payload = frame[4:4 + ln]
    crc_rx = frame[-2] | (frame[-1] << 8)
    crc_calc = crc16(frame[2:4 + ln])

    print(" 命令  " + cmd_title(cmd))
    print(" 长度  %d 字节%s" % (ln, "" if n == 6 + ln else "   ← 实际收到 %d 字节，和 6+LEN=%d 对不上" % (n, 6 + ln)))
    print(" 数据  " + (hexs(payload) if payload else "（空）"))

    if crc_calc == crc_rx:
        print(" CRC   %02X %02X  校验 OK（算得 0x%04X）" % (frame[-2], frame[-1], crc_calc))
    else:
        print(" CRC   %02X %02X  校验 FAIL（算得 0x%04X，应该是 %02X %02X）"
              % (frame[-2], frame[-1], crc_calc, crc_calc & 0xFF, crc_calc >> 8))
        print("       常见原因：CRC 把帧头也算进去了、字节抄错、波特率不对")

    print(" 解析  " + " | ".join(decode_payload(cmd, payload)))
    box_bottom()


# ======================================================================
# 自检（python -x 本文件 --selftest）：不接硬件验证协议实现
# ======================================================================
def selftest():
    ok = True

    # ① 标准向量
    v = crc16(b"123456789")
    print("CRC(\"123456789\") = 0x%04X  %s" % (v, "OK" if v == 0x4B37 else "FAIL"))
    ok &= (v == 0x4B37)

    # ② 三种请求帧的字节（与 AGENTS/卡片里的值对得上才算对）
    cases = [
        ("读数据 0x01", pack(CMD_READ_DATA), "AA 55 01 00 00 20"),
        ("设阈值 0x02 (100.0lux)", pack(CMD_SET_THRESH, struct.pack("<H", 1000)),
         "AA 55 02 02 E8 03 AE 5D"),
        ("设阈值 0x02 (200.0lux)", pack(CMD_SET_THRESH, struct.pack("<H", 2000)),
         "AA 55 02 02 D0 07 BC 5E"),
    ]
    for name, f, want in cases:
        got = hexs(f)
        print("%-26s %s  %s" % (name, got, "OK" if got == want else "FAIL(应 %s)" % want))
        ok &= (got == want)

    # ③ 0x03 请求：起始序号 5、条数 3
    f = pack(CMD_READ_LOG, struct.pack("<HB", 5, 3))
    print("%-26s %s" % ("读日志 0x03 (5,3)", hexs(f)))
    ok &= (len(f) == 9 and f[3] == 3)

    # ④ 构造一页应答，走一遍记录解码（含记录 CRC、dt、跨度）
    recs = b""
    for i in range(3):
        body = struct.pack("<HHIHHBB", REC_MAGIC, 100 + i, 1000 + i * 1000,
                           725 + i, 2000, i & 1, 0)
        body += struct.pack("<H", crc16(body))
        recs += body
    ack = pack(CMD_READ_LOG | ACK, bytes([3]) + recs)
    lines = decode_payload(CMD_READ_LOG | ACK, bytes([3]) + recs)
    joined = " ".join(lines)
    good = ("本页条数 = 3" in joined) and ("magic/CRC OK" in joined) \
        and ("Δt=+1000ms" in joined) and ("跨度 = 2000 ms" in joined)
    print("0x83 应答解码（%d 字节，3 条 / Δt / 跨度）%s" % (len(ack), "OK" if good else "FAIL"))
    if not good:
        for l in lines:
            print("   ", l)
    ok &= good

    # ⑤ 空页：cnt=0 要给出"读完/越界"提示，而不是报错
    lines = decode_payload(CMD_READ_LOG | ACK, bytes([0]))
    good = any("没有更多日志了" in l for l in lines)
    print("0x83 空页提示 %s" % ("OK" if good else "FAIL"))
    ok &= good

    print("ALL %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


# ======================================================================
def main():
    print_header()

    while True:
        print()
        print(" 0) 解析帧数据")
        print(" 1) 读数据  0x01   （无参数）")
        print(" 2) 设阈值  0x02   （参数：阈值）")
        print(" 3) 读日志  0x03   （参数：起始序号、条数）")
        print()

        choice = ask_choice()

        if choice == 0:
            parse_frame()
        elif choice == 1:
            show_frame(CMD_READ_DATA, b"")
        elif choice == 2:
            print()
            v = ask_thresh()
            show_frame(CMD_SET_THRESH, struct.pack("<H", v))
        else:
            print()
            print(" 提示：序号 0 = 最老一条；读「最近 N 条」= 起始序号填 valid - N")
            print("       （valid 就是开机那行 log: ... valid=xxx 里的数，写满一圈后在 7906~8160 抖动）")
            start = ask_uint(" 请输入起始序号（0~8191）：", 0, 8191)
            count = ask_uint(" 请输入条数（1~99）：", 1, 99)
            show_log_frames(start, count)


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已退出。")
        sys.exit(0)
