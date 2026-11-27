#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pc_link.py —— PC 端联调脚本（USART2 + 自定义协议）

作用：
    替 XCOM 干那些"手算 CRC、手拼字节、肉眼校验回包"的活：
    自动组帧 → 发送 → 收齐回包 → 校验 CRC → 把 payload 解成人看得懂的数，
    并且**把请求帧和应答帧逐字段拆开打印**，看得到每个字节是干嘛的。

它和板子上的 protocol.c 是同一个协议的两种实现（C / Python），
所以这个脚本本身也是一份"协议实现正确性"的旁证 —— 两边独立写、能对上，说明协议定义清楚。

用法（前三个不用接板子）：
    python pc_link.py --show                   # 打印一对示例请求/应答帧的完整解析（看格式用）
    python pc_link.py --hex                    # 打印可直接粘进 XCOM 的 HEX 帧
    python pc_link.py --selftest               # 自检 CRC / 组帧 / 解析 / 帧解析打印
    python pc_link.py --port COM5 --once       # 交互式：选命令 + 填参数 -> 发 -> 打印请求帧和应答帧
    python pc_link.py --port COM5 --cmd 2 --thresh 1000   # 非交互发一条
    python pc_link.py --port COM5 --raw "AA 55 01 00 00 20"  # 发任意 HEX 帧并解析应答
    python pc_link.py --port COM5 --demo       # 读 -> 设阈值 -> 再读（回归测试）
    python pc_link.py --port COM5 --log --count 30        # 分页读日志（0x03），逐条校验记录 CRC

依赖：pyserial（只有真连串口才需要）
    pip install pyserial
"""

import argparse
import struct
import sys
import time
import unicodedata

# ---------------- 与 protocol.h 保持一致的常量 ----------------
HEAD0 = 0xAA
HEAD1 = 0x55
FRAME_OVERHEAD = 6           # 帧头2 + CMD1 + LEN1 + CRC2
FRAME_MAX_PAYLOAD = 64

CMD_READ_DATA = 0x01
CMD_SET_THRESH = 0x02
CMD_READ_LOG = 0x03
CMD_ACK_FLAG = 0x80

# 日志记录（与 app_log.h 的 LogRec_t 一致，16 字节小端）
REC_SIZE = 16
REC_MAGIC = 0xA55A
REC_PER_FRAME = 3            # 一帧最多 3 条（1 + 3×16 = 49 ≤ payload 上限 64）

BAUDRATE = 115200

# 命令表：cmd -> (中文名, 请求负载长度（None = 任意/空）, 请求参数说明)
CMD_TABLE = {
    CMD_READ_DATA:  ("读数据 READ_DATA",  0,    "无参数"),
    CMD_SET_THRESH: ("设阈值 SET_THRESH", 2,    "uint16 小端，单位 0.1lux（1000 = 100.0 lux）"),
    CMD_READ_LOG:   ("读日志 READ_LOG",   3,    "起始序号 uint16 小端 + 条数 uint8（每帧最多 3 条）"),
    0x06:           ("读状态 READ_STATUS", 0,   "无参数（未实现）"),
}


def hexs(data) -> str:
    """字节串 -> "AA 55 01" 这种可读形式"""
    return " ".join("%02X" % b for b in data)


def pad(text: str, width: int) -> str:
    """
    按"显示宽度"左对齐补空格。
    为什么要这个：中文在终端占 2 列，但 len("阈值") == 2、len("lux") == 3 ——
    直接用 %-8s 会让中英混排的表格歪掉，所以按东亚字符宽度算。
    """
    w = 0
    for ch in text:
        w += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return text + " " * max(0, width - w)


# ======================================================================
# 一、协议核心：CRC / 组帧 / 解析（与板子上的 C 实现逐字节等价）
# ======================================================================
def crc16(data: bytes) -> int:
    """CRC16/MODBUS：初值 0xFFFF，多项式 0xA001（0x8005 的位反转）"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def pack(cmd: int, payload: bytes = b"") -> bytes:
    """
    组一帧：AA 55 CMD LEN PAYLOAD CRC_LO CRC_HI

    注意 CRC 的计算范围是 **CMD 开始、到 PAYLOAD 结束**，帧头 AA 55 不参与
    （和 protocol.c 的 frame_pack 一致：crc16_modbus(&out[2], 2 + len)）。
    两边不一致的症状是"板子回包、PC 全判 CRC 错"。
    """
    if len(payload) > FRAME_MAX_PAYLOAD:
        raise ValueError("payload 太长")
    body = bytes([cmd & 0xFF, len(payload)]) + payload      # 参与 CRC
    head = bytes([HEAD0, HEAD1])                            # 不参与 CRC
    c = crc16(body)
    return head + body + bytes([c & 0xFF, (c >> 8) & 0xFF])


def parse(buf: bytes):
    """
    从缓冲区里找一帧。
    返回 (cmd, payload, 消耗字节数)：
      - 找到一个合法帧：consumed = 整帧长度
      - 数据不够：     (None, None, 0)    或 (None, None, i) 表示前面 i 个字节是垃圾
      - 帧头/CRC 不对：跳过若干字节继续找
    """
    i = 0
    while i + FRAME_OVERHEAD <= len(buf):
        if buf[i] != HEAD0 or buf[i + 1] != HEAD1:
            i += 1
            continue
        cmd = buf[i + 2]
        length = buf[i + 3]
        if length > FRAME_MAX_PAYLOAD:
            i += 1
            continue
        total = FRAME_OVERHEAD + length
        if i + total > len(buf):
            return None, None, i            # 后半帧还没到
        crc_rx = buf[i + total - 2] | (buf[i + total - 1] << 8)
        if crc16(buf[i + 2:i + 4 + length]) != crc_rx:
            i += 1                          # CRC 错：往后挪一字节重新找帧头
            continue
        return cmd, buf[i + 4:i + 4 + length], i + total
    return None, None, i


# ======================================================================
# 二、把一帧"拆开讲"：这是本脚本新增的主要功能
# ======================================================================
def cmd_title(cmd: int) -> str:
    """命令码 -> 可读名字（自动区分请求 / 应答）"""
    is_ack = bool(cmd & CMD_ACK_FLAG)
    base = cmd & 0x7F
    name = CMD_TABLE.get(base, ("未知命令 0x%02X" % base, None, ""))[0]
    return ("应答 " if is_ack else "请求 ") + name


def decode_record(b: bytes):
    """
    把一条 16 字节日志记录拆成 (可读文本, 校验结论)。
    结构：magic(H) seq(H) tick(I) lux10(H) thresh10(H) flags(B) rsvd(B) crc(H)
          其中 crc 是「前 14 字节」的 CRC16/MODBUS。
    """
    if len(b) < REC_SIZE:
        return ("不完整的记录（%d 字节，应为 16）" % len(b), "长度错")

    magic, seq, tick, lux10, th10, flags, rsvd, crc = struct.unpack("<HHIHHBBH", b[:REC_SIZE])

    text = "seq=%d tick=%dms lux=%.1f thresh=%.1f alarm=%d" % (
        seq, tick, lux10 / 10.0, th10 / 10.0, flags & 1)

    if magic != REC_MAGIC:
        return (text, "magic=0x%04X 错（应为 0xA55A）" % magic)
    if crc16(b[:14]) != crc:
        return (text, "记录CRC错（算得 0x%04X，收到 0x%04X）" % (crc16(b[:14]), crc))
    return (text, "magic/CRC OK")


def decode_payload(cmd: int, payload: bytes):
    """
    把负载拆成 [(字段名, 值, 依据)]，给打印用。
    结构必须和板子 proto_handle() 里组包的方式一致：
      0x81（读数据应答）= lux(float LE,4) + alarm(1) + thresh(uint16 LE,2)，共 7 字节
      0x82（设阈值应答）= 生效阈值(uint16 LE,2)；错误时是 1 字节 0xFF
      0x02（设阈值请求）= 目标阈值(uint16 LE,2)
      0x03（读日志请求）= 起始序号(uint16 LE,2) + 条数(uint8,1)
      0x83（读日志应答）= 本页条数(uint8,1) + 条数 × 16 字节记录；错误时是 1 字节 0xFF
    """
    out = []
    is_ack = bool(cmd & CMD_ACK_FLAG)
    base = cmd & 0x7F

    if is_ack and len(payload) == 1 and payload[0] == 0xFF:
        return [("错误码", "0xFF", "板子拒绝：参数不合法（长度不对 / 阈值超范围 / 序号越界）")]

    if is_ack and base == CMD_READ_DATA and len(payload) == 7:
        lux = struct.unpack("<f", payload[0:4])[0]
        alarm = payload[4]
        thresh = struct.unpack("<H", payload[5:7])[0]
        out.append(("lux", "%.1f lx" % lux, "float 小端 4 字节（IEEE754）"))
        out.append(("alarm", "%d" % alarm, "1 = 当前光照低于阈值"))
        out.append(("阈值", "%.1f lx" % (thresh / 10.0), "uint16 小端，单位 0.1lux"))
        return out

    if is_ack and base == CMD_SET_THRESH and len(payload) == 2:
        thresh = struct.unpack("<H", payload)[0]
        out.append(("生效阈值", "%.1f lx" % (thresh / 10.0), "uint16 小端，板子回显实际生效值"))
        return out

    if (not is_ack) and base == CMD_SET_THRESH and len(payload) == 2:
        thresh = struct.unpack("<H", payload)[0]
        out.append(("目标阈值", "%.1f lx" % (thresh / 10.0), "uint16 小端，单位 0.1lux"))
        return out

    # ---- 0x03 读日志：请求 ----
    if (not is_ack) and base == CMD_READ_LOG and len(payload) == 3:
        start = struct.unpack("<H", payload[0:2])[0]
        n = payload[2]
        out.append(("起始序号", "%d" % start, "uint16 小端，0 = 最早的那条"))
        out.append(("条数", "%d%s" % (n, "" if n <= REC_PER_FRAME else "（>3，板子会截断）"),
                    "uint8；一帧最多 3 条（1+3×16=49 ≤ 64）"))
        return out

    # ---- 0x03 读日志：应答 ----
    if is_ack and base == CMD_READ_LOG and len(payload) >= 1:
        cnt = payload[0]
        need = 1 + cnt * REC_SIZE
        out.append(("本页条数", "%d" % cnt, "uint8；0 = 后面没有更多日志了"))
        if len(payload) != need:
            out.append(("长度对不上", "%d 字节" % len(payload),
                        "按条数算应为 %d 字节（1 + %d×16）" % (need, cnt)))
            return out
        for i in range(cnt):
            off = 1 + i * REC_SIZE
            text, verdict = decode_record(payload[off:off + REC_SIZE])
            out.append(("记录 %d" % i, text, verdict))
        return out

    if len(payload) > 0:
        out.append(("原始数据", hexs(payload), "没有对应的解码规则（长度 %d）" % len(payload)))
    return out


def format_frame(tag: str, frame: bytes, note: str = "") -> str:
    """
    把一整帧拆成"帧头 / 命令 / 长度 / 数据 / CRC / 整帧"逐行打印，返回字符串。
    tag 例："TX 请求帧" / "RX 应答帧"。
    """
    lines = []
    lines.append("=" * 66)
    lines.append("%s   共 %d 字节%s" % (tag, len(frame), ("   " + note) if note else ""))

    if len(frame) < FRAME_OVERHEAD:
        lines.append("  帧太短（%d 字节），凑不齐 6 字节最小帧" % len(frame))
        lines.append("  整帧  " + hexs(frame))
        return "\n".join(lines)

    cmd = frame[2]
    ln = frame[3]
    payload = frame[4:4 + ln]
    crc_rx = frame[-2] | (frame[-1] << 8)
    crc_calc = crc16(frame[2:4 + ln])

    lines.append("  整帧  " + hexs(frame))
    lines.append("  帧头  %02X %02X" % (frame[0], frame[1]) + "                              (不参与 CRC)")
    lines.append("  命令  %02X        %s" % (cmd, cmd_title(cmd)))
    lines.append("  长度  %02X        %d 字节" % (ln, ln))
    lines.append("  数据  " + (hexs(payload) if payload else "(空)"))
    for name, value, why in decode_payload(cmd, payload):
        lines.append("          %s = %s  %s" % (pad(name, 10), pad(value, 14), why))

    if crc_calc == crc_rx:
        lines.append("  CRC   %02X %02X      crc16 = 0x%04X   校验 OK" % (frame[-2], frame[-1], crc_rx))
    else:
        lines.append("  CRC   %02X %02X      crc16 = 0x%04X   校验 FAIL" % (frame[-2], frame[-1], crc_rx))
        lines.append("         正确值应该是 %02X %02X（算出来的 0x%04X 小端）"
                     % (crc_calc & 0xFF, crc_calc >> 8, crc_calc))
        lines.append("         常见原因：用了旧版帧（CRC 把帧头也算进去了）、字节抄漏、波特率不对")
    return "\n".join(lines)


def print_frame(tag: str, frame: bytes, note: str = ""):
    print(format_frame(tag, frame, note))


def looks_like_ascii(data: bytes) -> bool:
    """收到的字节是不是全是可打印 ASCII（用来识破"HEX 没勾、发成文本"）"""
    if len(data) < 4:
        return False
    return all(0x20 <= b <= 0x7E or b in (0x0D, 0x0A) for b in data)


# ======================================================================
# 三、串口收发
# ======================================================================
class Link:
    """一次连接，负责发送 + 收齐一帧，并把"期间收到的原始字节"也留着给排查用"""

    def __init__(self, port: str, baud: int = BAUDRATE):
        import serial                       # 只有真连硬件才 import
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(0.2)                     # 等 CH340 稳定，顺便冲掉复位瞬间的乱码
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def exchange(self, frame: bytes, want_cmd=None, timeout: float = 0.8):
        """
        发一帧，等一帧。
        返回 (rx_frame 或 None, 期间收到的原始字节, 耗时 ms)
        want_cmd=None 表示"收到任何合法帧都算"；否则只认这个命令码（一般传 cmd|0x80）。
        """
        t0 = time.perf_counter()
        self.ser.write(frame)
        self.ser.flush()

        buf = b""
        while (time.perf_counter() - t0) < timeout:
            chunk = self.ser.read(64)
            if not chunk:
                continue
            buf += chunk

            while True:
                cmd, payload, used = parse(buf)
                if used == 0:
                    break                       # 还不够一帧，继续收
                if cmd is None:
                    buf = buf[used:]            # 丢掉前面的垃圾
                    continue
                rx = buf[:used]
                buf = buf[used:]
                if want_cmd is None or cmd == want_cmd:
                    return rx, buf, (time.perf_counter() - t0) * 1000.0

        return None, buf, (time.perf_counter() - t0) * 1000.0


def report_no_reply(seen: bytes, ms: float):
    """没收到帧时，把能拿到的线索都打出来"""
    print("没有收到应答（等了 %.0f ms）" % ms)
    if not seen:
        print("  一个字节都没收到 -> 查接线（TX/RX 是否交叉、共地）、COM 口选对没有")
        return
    print("  期间收到 %d 字节：%s" % (len(seen), hexs(seen[:32])))
    if looks_like_ascii(seen):
        print("  ★这些字节全是可打印 ASCII —— 很可能发送端把 HEX 当文本发了")
        print("    （XCOM 里要勾「HEX 发送」；板子收到文本会按非法帧静默丢弃）")
    else:
        print("  有二进制数据但凑不成帧 -> 可能是半帧、CRC 错（旧版帧？）或波特率不对")


# ======================================================================
# 四、各个子命令
# ======================================================================
def cmd_show():
    """不接硬件，打印一对示例帧，看格式用"""
    thresh = struct.pack("<H", 1000)                 # 100.0 lux
    read_req = pack(CMD_READ_DATA)
    read_rsp_payload = struct.pack("<f", 312.5) + bytes([0]) + struct.pack("<H", 2000)
    set_req = pack(CMD_SET_THRESH, thresh)
    set_rsp = pack(CMD_SET_THRESH | CMD_ACK_FLAG, thresh)

    print("下面两对是示例（数字是编的），用来先看清「每个字节是干嘛的」：\n")
    print_frame("TX 请求帧", read_req, "PC -> 板子：读一次数据")
    print()
    print_frame("RX 应答帧", pack(CMD_READ_DATA | CMD_ACK_FLAG, read_rsp_payload),
                "板子 -> PC：lux=312.5  alarm=0  阈值=200.0")
    print()
    print_frame("TX 请求帧", set_req, "PC -> 板子：把阈值改成 100.0 lux")
    print()
    print_frame("RX 应答帧", set_rsp, "板子 -> PC：回显生效值")
    print()
    print("提示：整帧那行可以直接粘进 XCOM（记得勾「HEX 发送」）。")
    return 0


def cmd_selftest():
    ok = True

    v = crc16(b"123456789")
    print('CRC("123456789") = 0x%04X  %s' % (v, "OK" if v == 0x4B37 else "FAIL"))
    ok &= (v == 0x4B37)

    f = pack(CMD_READ_DATA)
    cmd, pl, used = parse(f)
    good = (cmd == CMD_READ_DATA and pl == b"" and used == len(f))
    print("组帧/解析往返 %s   frame=%s" % ("OK" if good else "FAIL", hexs(f)))
    ok &= good

    bad = pack(CMD_READ_DATA)
    bad = bad[:-1] + bytes([bad[-1] ^ 0xFF])
    buf = b"\x00\xAA" + bad + pack(CMD_SET_THRESH, b"\xD0\x07")
    cmd, pl, used = parse(buf)
    good = (cmd == CMD_SET_THRESH and pl == b"\xD0\x07")
    print("跳过坏帧 %s" % ("OK" if good else "FAIL"))
    ok &= good

    # 帧解析打印：正常帧要打出"校验 OK"，坏帧（用旧版错误的 CRC）要打出"校验 FAIL"并给出正确值
    text_ok = format_frame("T", pack(CMD_READ_DATA))
    text_bad = format_frame("T", bytes.fromhex("AA550100307C"))
    good = ("校验 OK" in text_ok) and ("校验 FAIL" in text_bad)
    print("帧解析打印 %s" % ("OK" if good else "FAIL"))
    ok &= good

    # 0x03 请求解码：起始序号 5、条数 3
    lines = decode_payload(CMD_READ_LOG, struct.pack("<HB", 5, 3))
    text = " ".join("%s=%s" % (a, b) for a, b, _ in lines)
    good = ("起始序号=5" in text) and ("条数=3" in text)
    print("0x03 请求解码 %s" % ("OK" if good else "FAIL"))
    ok &= good

    # 0x03 应答解码：自己造 2 条记录（含记录 CRC），验证 magic / 记录 CRC / 字段
    recs = b""
    for i in range(2):
        body = struct.pack("<HHIHHBB", REC_MAGIC, i, 1000 + i, 725 + i, 2000, i & 1, 0)
        recs += body + struct.pack("<H", crc16(body))       # 记录 CRC 只算前 14 字节
    lines = decode_payload(CMD_READ_LOG | CMD_ACK_FLAG, bytes([2]) + recs)
    text = " ".join("%s=%s|%s" % (a, b, c) for a, b, c in lines)
    good = ("本页条数=2" in text) and (text.count("magic/CRC OK") == 2) and ("lux=72.5" in text)
    print("0x03 应答解码 %s（2 条记录，含记录 CRC）" % ("OK" if good else "FAIL"))
    if not good:
        for a, b, c in lines:
            print("   ", a, b, c)
    ok &= good

    print("ALL %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def cmd_hex():
    frames = [
        ("读数据 0x01", pack(CMD_READ_DATA)),
        ("设阈值 0x02 -> 200.0 lux", pack(CMD_SET_THRESH, struct.pack("<H", 2000))),
        ("设阈值 0x02 -> 100.0 lux", pack(CMD_SET_THRESH, struct.pack("<H", 1000))),
        ("读日志 0x03 -> 序号 0 起 3 条", pack(CMD_READ_LOG, struct.pack("<HB", 0, 3))),
        ("读日志 0x03 -> 序号 3 起 3 条", pack(CMD_READ_LOG, struct.pack("<HB", 3, 3))),
    ]
    print("# 粘进 XCOM 前先勾「HEX 发送」和「HEX 显示」")
    for name, f in frames:
        print("%-28s %s" % (name, hexs(f)))
    return 0


def send_and_show(port: str, cmd: int, payload: bytes, timeout: float = 0.8):
    """发一帧、打印请求帧、再打印应答帧 —— 本脚本的主功能"""
    frame = pack(cmd, payload)
    print_frame("TX 请求帧", frame, "PC -> 板子")
    print()

    link = Link(port)
    try:
        rx, seen, ms = link.exchange(frame, want_cmd=cmd | CMD_ACK_FLAG, timeout=timeout)
        if rx is None:
            report_no_reply(seen, ms)
            return 1
        print_frame("RX 应答帧", rx, "板子 -> PC，往返 %.1f ms" % ms)
        return 0
    finally:
        link.close()


def ask_command():
    print("选择要发的命令：")
    for key in (CMD_READ_DATA, CMD_SET_THRESH):
        name, len_req, desc = CMD_TABLE[key]
        print("  %d) 0x%02X  %-22s %s" % (key, key, name, desc))
    while True:
        s = input("输入 1/2: ").strip()
        if s in ("1", "2"):
            return int(s)
        print("  只能输入 1 或 2")


def ask_thresh():
    while True:
        s = input("输入目标阈值（1~10000，单位 0.1lux；1000 = 100.0 lux）: ").strip()
        if s.isdigit():
            v = int(s)
            if 1 <= v <= 10000:
                return v
        print("  不合法：只能是 1~10000 的整数")


def cmd_once(port: str, timeout: float):
    """交互式：选命令 -> 填参数 -> 打印请求帧 -> 发 -> 打印应答帧"""
    cmd = ask_command()
    if cmd == CMD_SET_THRESH:
        payload = struct.pack("<H", ask_thresh())
    else:
        payload = b""
    print()
    return send_and_show(port, cmd, payload, timeout)


def cmd_raw(port: str, text: str, timeout: float):
    """发用户自己给的一串 HEX，并解析应答（用于复现别人给的帧、或调试半帧）"""
    s = text.replace(",", " ").replace("0x", " ").replace("0X", " ")
    try:
        frame = bytes.fromhex(s)
    except ValueError:
        print("HEX 格式不对：%r（例子：\"AA 55 01 00 00 20\"）" % text)
        return 2
    if len(frame) < FRAME_OVERHEAD:
        print("帧太短（%d 字节），至少 6 字节" % len(frame))

    print_frame("TX 自定义帧", frame, "PC -> 板子")
    print()

    link = Link(port)
    try:
        rx, seen, ms = link.exchange(frame, want_cmd=None, timeout=timeout)
        if rx is None:
            report_no_reply(seen, ms)
            return 1
        print_frame("RX 应答帧", rx, "板子 -> PC，往返 %.1f ms" % ms)
        return 0
    finally:
        link.close()


def cmd_demo(port: str, demo: bool, timeout: float):
    """回归测试：读 -> 设阈值 -> 再读（沿用原来的 --demo / --read）"""
    link = Link(port)
    try:
        rx, seen, ms = link.exchange(pack(CMD_READ_DATA), CMD_READ_DATA | CMD_ACK_FLAG, timeout)
        if rx is None:
            report_no_reply(seen, ms)
            return 1
        cmd, pl, _ = parse(rx)
        lux = struct.unpack("<f", pl[0:4])[0]
        print("读数据 -> lux=%.1f  alarm=%d  阈值=%.1f  (%.1f ms)"
              % (lux, pl[4], struct.unpack("<H", pl[5:7])[0] / 10.0, ms))

        if not demo:
            return 0

        new_thresh = 1000
        rx, seen, ms = link.exchange(pack(CMD_SET_THRESH, struct.pack("<H", new_thresh)),
                                     CMD_SET_THRESH | CMD_ACK_FLAG, timeout)
        if rx is None:
            report_no_reply(seen, ms)
            return 1
        cmd, pl, _ = parse(rx)
        got = pl[0] | (pl[1] << 8) if len(pl) == 2 else None
        print("设阈值 -> 期望 %d，板子回 %s  %s" % (new_thresh, got, "OK" if got == new_thresh else "FAIL"))

        rx, seen, ms = link.exchange(pack(CMD_READ_DATA), CMD_READ_DATA | CMD_ACK_FLAG, timeout)
        if rx is None:
            report_no_reply(seen, ms)
            return 1
        cmd, pl, _ = parse(rx)
        thresh = struct.unpack("<H", pl[5:7])[0]
        print("再读   -> 阈值=%.1f  %s" % (thresh / 10.0, "OK" if thresh == new_thresh else "FAIL"))
        return 0
    finally:
        link.close()


def cmd_log(port: str, start: int, count: int, timeout: float = 0.8):
    """
    分页读完日志：每页最多 3 条，直到板子回 0 条（或读够 count 条）。

    为什么必须分页：一帧 payload 上限 64 字节，1 + 3×16 = 49 装得下，4 条就是 65，超了。
    所以 PC 端循环发「起始序号 + 条数」，每页拿回 1 + n×16 字节。
    """
    link = Link(port)
    total = 0
    idx = start
    page = 0
    try:
        print("从第 %d 条开始读，最多 %d 条（每页 %d 条）\n" % (start, count, REC_PER_FRAME))
        while total < count:
            n = REC_PER_FRAME if (count - total) > REC_PER_FRAME else (count - total)
            req = pack(CMD_READ_LOG, struct.pack("<HB", idx, n))
            rx, seen, ms = link.exchange(req, CMD_READ_LOG | CMD_ACK_FLAG, timeout)
            if rx is None:
                report_no_reply(seen, ms)
                return 1

            # 只把第一页的帧逐字段打出来（后面每页打太啰嗦），但每页都打耗时
            page += 1
            if page == 1:
                print_frame("TX 请求帧", req, "PC -> 板子：读日志（序号 %d 起 %d 条）" % (idx, n))
                print()
                print_frame("RX 应答帧", rx, "%.1f ms" % ms)
                print()
            else:
                print("第 %d 页（序号 %d 起 %d 条）%.1f ms" % (page, idx, n, ms))

            cmd, pl, _ = parse(rx)
            if len(pl) < 1:
                print("应答里没有条数字节，帧结构不对")
                return 1

            cnt = pl[0]
            if cnt == 0:
                print("板子回 0 条 —— 日志到头了")
                break
            if len(pl) != 1 + cnt * REC_SIZE:
                print("长度对不上：LEN=%d，按 %d 条算应为 %d" % (len(pl), cnt, 1 + cnt * REC_SIZE))
                return 1

            for i in range(cnt):
                off = 1 + i * REC_SIZE
                text, verdict = decode_record(pl[off:off + REC_SIZE])
                print("  #%-4d %s   [%s]" % (idx + i, text, verdict))

            total += cnt
            idx += cnt
            if cnt < n:                 # 板子给不满，说明后面没有了
                break

        print("\n共读到 %d 条（起始序号 %d）" % (total, start))
        return 0 if total > 0 else 1
    finally:
        link.close()


# ======================================================================
if __name__ == "__main__":
    ap = argparse.ArgumentParser(
        description="STM32 采集终端 - PC 端联调脚本（可逐字段打印请求帧/应答帧）")
    ap.add_argument("--port", help="协议口（USB-TTL 那个，例如 COM5）")
    ap.add_argument("--once", action="store_true", help="交互式：选命令 + 填参数，打印请求帧和应答帧")
    ap.add_argument("--cmd", type=int, choices=[1, 2], help="非交互：直接发 1=读数据 / 2=设阈值")
    ap.add_argument("--thresh", type=int, help="配合 --cmd 2：目标阈值（1~10000，单位 0.1lux）")
    ap.add_argument("--raw", help="发一串自定义 HEX 帧，例如 \"AA 55 01 00 00 20\"")
    ap.add_argument("--timeout", type=float, default=0.8, help="等应答的超时（秒），默认 0.8")
    ap.add_argument("--demo", action="store_true", help="回归测试：读 -> 设阈值 -> 再读")
    ap.add_argument("--read", action="store_true", help="只读一次")
    ap.add_argument("--log", action="store_true", help="读日志：分页从 Flash 里读回记录表")
    ap.add_argument("--start", type=int, default=0, help="配合 --log：起始序号（0 = 最早的一条）")
    ap.add_argument("--count", type=int, default=30, help="配合 --log：最多读多少条（默认 30）")
    ap.add_argument("--hex", action="store_true", help="打印可粘进 XCOM 的 HEX 帧")
    ap.add_argument("--show", action="store_true", help="不接硬件，打印一对示例帧的完整解析")
    ap.add_argument("--selftest", action="store_true", help="不接硬件，自检 CRC/组帧/解析/打印")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(cmd_selftest())
    if args.show:
        sys.exit(cmd_show())
    if args.hex:
        sys.exit(cmd_hex())

    if not args.port:
        ap.print_help()
        print("\n提示：先跑 --show 看看格式，接上板子后用 --once 发一条。")
        sys.exit(2)

    if args.raw:
        sys.exit(cmd_raw(args.port, args.raw, args.timeout))
    if args.cmd:
        payload = b""
        if args.cmd == 2:
            if not args.thresh:
                print("--cmd 2 需要 --thresh，例如 --thresh 1000（=100.0 lux）")
                sys.exit(2)
            if not (1 <= args.thresh <= 10000):
                print("--thresh 范围 1~10000")
                sys.exit(2)
            payload = struct.pack("<H", args.thresh)
        sys.exit(send_and_show(args.port, args.cmd, payload, args.timeout))
    if args.log:
        if args.start < 0 or args.count <= 0:
            print("--start 要 ≥0，--count 要 >0")
            sys.exit(2)
        sys.exit(cmd_log(args.port, args.start, args.count, args.timeout))
    if args.once:
        sys.exit(cmd_once(args.port, args.timeout))

    sys.exit(cmd_demo(args.port, args.demo, args.timeout))
