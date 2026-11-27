#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mqtt_pc.py —— 极简 MQTT 3.1.1 客户端（订阅 / 发布），只用标准库

为什么自己写 30 行而不装 paho-mqtt：
    ① 不引入依赖，换台电脑就能跑；
    ② 板子上是我手拼的 MQTT 报文，PC 端也手拼，**两端都是我写的** ——
       收不到消息时能立刻判断是"板子拼错"还是"服务器没收到"，不用猜库的行为。

只实现三件事：
    CONNECT（连服务器） / SUBSCRIBE（订阅） / PUBLISH（发布，QoS0 收和发）
不实现：QoS1/2 的重发、TLS、遗嘱消息、保留消息 —— 本项目用不到。

用法：
    python mqtt_pc.py --selftest                        # 不联网：验证报文编解码
    python mqtt_pc.py --topic "stm32/xxx/lux"           # 订阅并实时打印（默认 test.mosquitto.org）
    python mqtt_pc.py --topic "t" --host broker.hivemq.com
    python mqtt_pc.py --topic "t" --pub "hello"         # 从 PC 发一条（用来验证服务器和订阅器本身）

依赖：无（只用 socket / struct / json）
"""

import argparse
import json
import socket
import struct
import sys
import time

DEFAULT_HOST = "test.mosquitto.org"
DEFAULT_PORT = 1883
KEEPALIVE = 60


# ======================================================================
# 报文编码
# ======================================================================
def enc_len(n: int) -> bytes:
    """
    剩余长度编码：每字节 7 位有效，最高位表示"后面还有"。
    0~127 → 1 字节；128~16383 → 2 字节；最大 4 字节。
    """
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        if n > 0:
            b |= 0x80
        out.append(b)
        if n == 0:
            return bytes(out)


def dec_len(buf: bytes, pos: int):
    """从 pos 开始解剩余长度，返回 (值, 新位置)；数据不够返回 (None, pos)"""
    mult = 1
    value = 0
    while True:
        if pos >= len(buf):
            return None, pos
        b = buf[pos]
        pos += 1
        value += (b & 0x7F) * mult
        if (b & 0x80) == 0:
            return value, pos
        mult *= 128
        if mult > 128 ** 3:
            return None, pos


def enc_str(s: str) -> bytes:
    """MQTT 字符串：2 字节长度（大端）+ UTF-8"""
    raw = s.encode("utf-8")
    return struct.pack(">H", len(raw)) + raw


def pkt_connect(client_id: str, keepalive: int = KEEPALIVE) -> bytes:
    """CONNECT：固定头 0x10 + 变长头 + 客户端ID"""
    vh = enc_str("MQTT") + bytes([0x04, 0x02]) + struct.pack(">H", keepalive)
    payload = enc_str(client_id)
    body = vh + payload
    return bytes([0x10]) + enc_len(len(body)) + body


def pkt_subscribe(topic: str, pkt_id: int = 1, qos: int = 0) -> bytes:
    """SUBSCRIBE：固定头 0x82（必须带 QoS1 标志位），负载 = 报文ID + 主题 + QoS"""
    body = struct.pack(">H", pkt_id) + enc_str(topic) + bytes([qos & 0x03])
    return bytes([0x82]) + enc_len(len(body)) + body


def pkt_publish(topic: str, payload: bytes, qos: int = 0) -> bytes:
    """PUBLISH QoS0：固定头 0x30 + 主题 + 负载（QoS0 没有报文ID）"""
    body = enc_str(topic) + payload
    return bytes([0x30 | (qos << 1)]) + enc_len(len(body)) + body


def pkt_pingreq() -> bytes:
    return bytes([0xC0, 0x00])


# ======================================================================
# 报文解析
# ======================================================================
def split_packets(buf: bytes):
    """
    把收到的字节流切成 [(类型, 完整报文bytes), ...] 和剩余字节。
    返回 (packets, rest)。
    """
    packets = []
    pos = 0
    while True:
        if pos + 1 >= len(buf):
            break
        hdr = buf[pos]
        rl, p = dec_len(buf, pos + 1)
        if rl is None:
            break
        total = p + rl
        if total > len(buf):
            break
        packets.append((hdr >> 4, buf[pos:total]))
        pos = total
    return packets, buf[pos:]


def parse_publish(frame: bytes):
    """PUBLISH → (topic, payload)；帧不够长返回 (None, None)"""
    if len(frame) < 2 or (frame[0] >> 4) != 3:
        return None, None
    rl, pos = dec_len(frame, 1)
    if rl is None:
        return None, None
    qos = (frame[0] >> 1) & 0x03
    tlen = struct.unpack(">H", frame[pos:pos + 2])[0]
    pos += 2
    topic = frame[pos:pos + tlen].decode("utf-8", "replace")
    pos += tlen
    if qos > 0:                       # QoS1/2 才有报文ID，跳过
        pos += 2
    return topic, frame[pos:]


# ======================================================================
# 自检（不联网）
# ======================================================================
def cmd_selftest() -> int:
    ok = True

    # ① 剩余长度编码
    cases = [(0, b"\x00"), (127, b"\x7f"), (128, b"\x80\x01"),
             (16383, b"\xff\x7f"), (16384, b"\x80\x80\x01")]
    for n, want in cases:
        got = enc_len(n)
        good = got == want
        ok &= good
        print("剩余长度 %-6d -> %-14s %s" % (n, got.hex(" ").upper(), "OK" if good else "FAIL(应 %s)" % want.hex(" ").upper()))

    # ② CONNECT 报文（client id "abc"）：10 0F 0004 'MQTT' 04 02 003C 0003 'abc'
    c = pkt_connect("abc")
    want = bytes.fromhex("100F00044D5154540402003C0003616263")
    print("CONNECT(abc)      %s  %s" % (c.hex(" ").upper(), "OK" if c == want else "FAIL"))
    ok &= (c == want)

    # ③ PUBLISH 报文：topic "t"，payload "hi" → 30 05 0001 74 68 69
    p = pkt_publish("t", b"hi")
    want = bytes.fromhex("30050001746869")
    print("PUBLISH(t,hi)     %s  %s" % (p.hex(" ").upper(), "OK" if p == want else "FAIL"))
    ok &= (p == want)

    # ④ SUBSCRIBE 报文：topic "t"，id=1 → 82 06 0001 0001 74 00
    s = pkt_subscribe("t", 1, 0)
    want = bytes.fromhex("82060001" + "0001" + "74" + "00")
    print("SUBSCRIBE(t)      %s  %s" % (s.hex(" ").upper(), "OK" if s == want else "FAIL"))
    ok &= (s == want)

    # ⑤ 解析：把两条 PUBLISH 粘在一起，按流切开
    stream = pkt_publish("stm32/x/lux", b'{"lux":72.5}') + pkt_publish("stm32/x/lux", b'{"lux":73.1}')
    packets, rest = split_packets(stream)
    good = len(packets) == 2 and rest == b""
    print("切包（两条粘一起）%s" % ("OK" if good else "FAIL"))
    ok &= good
    if good:
        for _, fr in packets:
            topic, payload = parse_publish(fr)
            print("   topic=%-14s payload=%s" % (topic, payload.decode()))

    # ⑥ 半包：切一半进来的数据不能当完整报文
    packets, rest = split_packets(stream[:8])
    good = len(packets) == 0 and len(rest) == 8
    print("半包不误判        %s" % ("OK" if good else "FAIL"))
    ok &= good

    # ⑦ JSON 解析（板子发的是 JSON，不是纯数字）
    try:
        d = json.loads('{"lux":72.5,"thr":200.0,"alarm":0,"logs":42,"seq":7}')
        good = abs(d["lux"] - 72.5) < 1e-6 and d["alarm"] == 0 and d["logs"] == 42
    except Exception:
        good = False
    print("JSON 解析         %s" % ("OK" if good else "FAIL"))
    ok &= good

    print("ALL %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


# ======================================================================
# 联网：订阅 / 发布
# ======================================================================
def open_socket(host: str, port: int, timeout: float = 10.0):
    s = socket.create_connection((host, port), timeout=timeout)
    s.settimeout(1.0)
    return s


def do_connect(sock: socket.socket, client_id: str) -> bool:
    sock.sendall(pkt_connect(client_id))
    buf = b""
    t0 = time.time()
    while time.time() - t0 < 5:
        try:
            chunk = sock.recv(256)
        except socket.timeout:
            continue
        if not chunk:
            return False
        buf += chunk
        packets, buf = split_packets(buf)
        for typ, fr in packets:
            if typ == 2:                                   # CONNACK
                rc = fr[3] if len(fr) >= 4 else 0xFF
                if rc == 0:
                    return True
                codes = {1: "协议版本不支持", 2: "客户端ID被拒", 3: "服务器不可用",
                         4: "用户名或密码错", 5: "未授权"}
                print("连接被拒：%s" % codes.get(rc, "未知码 %d" % rc))
                return False
    return False


def cmd_sub(host: str, port: int, topic: str, client_id: str, limit: int) -> int:
    print("连接 %s:%d ..." % (host, port))
    try:
        sock = open_socket(host, port)
    except OSError as e:
        print("连不上服务器：%s" % e)
        print("  ① 检查网络/防火墙是否允许出站 1883")
        print("  ② 换一个 broker 试试：--host broker.hivemq.com")
        return 1

    try:
        if not do_connect(sock, client_id):
            print("MQTT CONNECT 失败")
            return 1
        print("已连接。订阅 %s" % topic)

        sock.sendall(pkt_subscribe(topic, 1, 0))
        buf = b""
        got_suback = False
        n = 0
        last_ping = time.time()

        while True:
            if time.time() - last_ping > KEEPALIVE // 2:
                try:
                    sock.sendall(pkt_pingreq())
                except OSError:
                    pass
                last_ping = time.time()

            try:
                chunk = sock.recv(512)
            except socket.timeout:
                continue
            except OSError:
                print("连接断开")
                return 1

            if not chunk:
                print("服务器关闭了连接")
                return 1

            buf += chunk
            packets, buf = split_packets(buf)
            for typ, fr in packets:
                if typ == 9:                                # SUBACK
                    got_suback = True
                    print("订阅成功（SUBACK）。等板子上报……（Ctrl+C 退出）")
                elif typ == 3:                              # PUBLISH
                    t, payload = parse_publish(fr)
                    n += 1
                    text = payload.decode("utf-8", "replace")
                    try:
                        d = json.loads(text)
                        print("[%3d] %s  lux=%.1f thr=%.1f alarm=%d logs=%d seq=%d"
                              % (n, time.strftime("%H:%M:%S"),
                                 d.get("lux", float("nan")), d.get("thr", float("nan")),
                                 d.get("alarm", -1), d.get("logs", -1), d.get("seq", -1)))
                    except Exception:
                        print("[%3d] %s  %s" % (n, time.strftime("%H:%M:%S"), text))
                    if limit and n >= limit:
                        print("收到 %d 条，退出" % n)
                        return 0

            if not got_suback and time.time() - last_ping > 30:
                print("等了 30 秒没收到 SUBACK，检查 topic 里有没有通配符写错")
                got_suback = True
    except KeyboardInterrupt:
        print("\n已退出。")
        return 0
    finally:
        sock.close()


def cmd_pub(host: str, port: int, topic: str, message: str, client_id: str) -> int:
    try:
        sock = open_socket(host, port)
    except OSError as e:
        print("连不上服务器：%s" % e)
        return 1
    try:
        if not do_connect(sock, client_id):
            return 1
        sock.sendall(pkt_publish(topic, message.encode("utf-8")))
        print("已发布到 %s：%s" % (topic, message))
        return 0
    finally:
        sock.close()


# ======================================================================
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="极简 MQTT 客户端（订阅/发布，零依赖）")
    ap.add_argument("--host", default=DEFAULT_HOST, help="broker 地址，默认 %s" % DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="端口，默认 1883")
    ap.add_argument("--topic", help="主题，例如 stm32/xxx/lux")
    ap.add_argument("--client-id", default="pc-sub-%d" % (int(time.time()) % 100000),
                    help="客户端 ID（必须唯一，重复会把对方踢下线）")
    ap.add_argument("--pub", help="发布一条消息（配合 --topic）")
    ap.add_argument("--limit", type=int, default=0, help="收到 N 条后退出，0 = 一直收")
    ap.add_argument("--selftest", action="store_true", help="不联网，自检报文编解码")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(cmd_selftest())

    if not args.topic:
        ap.print_help()
        print("\n先跑 --selftest，再 --topic 订阅。")
        sys.exit(2)

    if args.pub is not None:
        sys.exit(cmd_pub(args.host, args.port, args.topic, args.pub, args.client_id))

    sys.exit(cmd_sub(args.host, args.port, args.topic, args.client_id, args.limit))
