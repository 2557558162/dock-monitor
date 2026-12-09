"""
极简 MQTT Broker（纯标准库，零依赖）
====================================
为 dock-monitor 项目提供本地 MQTT 服务，端口 1883。
支持：CONNECT / PUBLISH(QoS0) / SUBSCRIBE / PINGREQ / DISCONNECT
支持 retain 消息（固件上报状态用）和 LWT 遗嘱（掉线检测用）。

启动：python mini_broker.py
停止：Ctrl+C
"""

import asyncio
import struct
import logging
import time
from datetime import datetime

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
log = logging.getLogger("broker")

HOST = "0.0.0.0"
PORT = 1883

# 全局：订阅表 {topic_filter: set(writer)}  和  retain 消息 {topic: payload}
subscriptions: dict[str, set] = {}
retained: dict[str, bytes] = {}


def encode_len(n: int) -> bytes:
    """MQTT 剩余长度变长编码"""
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        if n:
            b |= 0x80
        out.append(b)
        if not n:
            break
    return bytes(out)


async def read_packet(reader: asyncio.StreamReader):
    """读一个 MQTT 包，返回 (类型, 标志, 可变头+载荷)"""
    head = await reader.readexactly(1)
    ptype, flags = head[0] >> 4, head[0] & 0x0F
    mult, remain = 1, 0
    while True:
        b = await reader.readexactly(1)
        remain += (b[0] & 0x7F) * mult
        if not (b[0] & 0x80):
            break
        mult *= 128
    body = await reader.readexactly(remain) if remain else b""
    return ptype, flags, body


def read_str(buf: bytes, pos: int):
    """读一个 MQTT UTF-8 字符串，返回 (str, 新位置)"""
    if pos + 2 > len(buf):
        return None, pos
    ln = struct.unpack("!H", buf[pos:pos + 2])[0]
    pos += 2
    if pos + ln > len(buf):
        return None, pos
    s = buf[pos:pos + ln].decode("utf-8", "replace")
    return s, pos + ln


def topic_match(sub_filter: str, topic: str) -> bool:
    """topic 过滤匹配，支持 + 和 # 通配符"""
    f = sub_filter.split("/")
    t = topic.split("/")
    for i, part in enumerate(f):
        if part == "#":
            return True
        if i >= len(t):
            return False
        if part == "+":
            continue
        if part != t[i]:
            return False
    return len(f) == len(t)


async def publish(topic: str, payload: bytes, retain: bool = False):
    """向所有匹配订阅者推送消息"""
    if retain:
        retained[topic] = payload
    if not topic:
        return
    msg = bytes([0x30]) + encode_len(2 + len(topic) + len(payload))
    msg += struct.pack("!H", len(topic)) + topic.encode() + payload
    sent = set()
    for filt, writers in list(subscriptions.items()):
        if not topic_match(filt, topic):
            continue
        for w in list(writers):
            if w in sent:
                continue
            try:
                w.write(msg)
                await w.drain()
                sent.add(w)
            except Exception:
                pass


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    peer = writer.get_extra_info("peername")
    client_id = "?"
    will = None  # (topic, message, retain)
    keepalive = 0
    last_rx = time.time()
    dropped_by_timeout = False

    async def watchdog():
        """ESP32 直接断电不会发 FIN，TCP 半开连接可能挂很久。
           按 MQTT keepalive 的 1.5 倍判定掉线，主动断开以触发遗嘱。"""
        nonlocal dropped_by_timeout
        if keepalive <= 0:
            return
        limit = keepalive * 1.5
        while not writer.is_closing():
            await asyncio.sleep(1)
            if time.time() - last_rx > limit:
                dropped_by_timeout = True
                log.info("  keepalive 超时 %.0fs，判定掉线 client=%s", limit, client_id)
                try:
                    writer.close()
                except Exception:
                    pass
                return

    wd_task = None
    log.info("客户端连接 %s", peer)
    try:
        while True:
            ptype, flags, body = await read_packet(reader)
            last_rx = time.time()

            if ptype == 1:  # CONNECT
                proto, pos = read_str(body, 0)
                level = body[pos]
                cflags = body[pos + 1]
                keepalive = struct.unpack("!H", body[pos + 2:pos + 4])[0]
                # 可变头：协议名(已读) + level(1) + flags(1) + keepalive(2) = 再跳 4 字节
                pos += 4
                cid, pos = read_str(body, pos)
                client_id = cid or "anonymous"
                if cflags & 0x04:  # 有遗嘱
                    wt, pos = read_str(body, pos)
                    wm, pos = read_str(body, pos)
                    will = (wt or "", (wm or "").encode(), bool(cflags & 0x20))
                # CONNACK: 成功, session present=0
                writer.write(b"\x20\x02\x00\x00")
                await writer.drain()
                log.info("  已连接 client=%s proto=%s level=%d keepalive=%ds",
                         client_id, proto, level, keepalive)
                if keepalive > 0 and wd_task is None:
                    wd_task = asyncio.create_task(watchdog())

            elif ptype == 3:  # PUBLISH
                qos = (flags >> 1) & 0x03
                retain = flags & 0x01
                topic, pos = read_str(body, 0)
                if qos > 0:
                    pos += 2  # packet id
                payload = body[pos:]
                if topic is None:
                    continue
                if qos == 1 and pos >= 2:
                    pid = body[pos - 2:pos]
                    writer.write(b"\x40\x02" + pid)
                    await writer.drain()
                await publish(topic, payload, retain)
                log.info("  PUBLISH %s <- %s (%dB)%s", topic, client_id, len(payload),
                         " [retain]" if retain else "")

            elif ptype == 8:  # SUBSCRIBE
                if len(body) < 2:
                    continue
                pid = body[:2]
                pos = 2
                codes = bytearray()
                while pos < len(body):
                    filt, pos = read_str(body, pos)
                    if filt is None:
                        break
                    pos += 1  # qos
                    subscriptions.setdefault(filt, set()).add(writer)
                    codes.append(0)  # 授予 QoS0
                    # 推送 retain 消息
                    for rt, rp in list(retained.items()):
                        if topic_match(filt, rt):
                            m = bytes([0x30]) + encode_len(2 + len(rt) + len(rp))
                            writer.write(m + struct.pack("!H", len(rt)) + rt.encode() + rp)
                    log.info("  订阅 %s", filt)
                writer.write(b"\x90" + encode_len(2 + len(codes)) + pid + bytes(codes))
                await writer.drain()

            elif ptype == 10:  # UNSUBSCRIBE
                if len(body) < 2:
                    continue
                pid = body[:2]
                pos = 2
                while pos < len(body):
                    filt, pos = read_str(body, pos)
                    if filt is None:
                        break
                    subscriptions.get(filt, set()).discard(writer)
                writer.write(b"\xb0\x02" + pid)
                await writer.drain()

            elif ptype == 12:  # PINGREQ
                writer.write(b"\xd0\x00")
                await writer.drain()

            elif ptype == 14:  # DISCONNECT
                break
            else:
                log.warning("  未知包类型 %d", ptype)
    except (asyncio.IncompleteReadError, ConnectionResetError):
        pass
    except Exception as e:
        log.warning("  异常: %s", e)
    finally:
        if wd_task:
            wd_task.cancel()
        for s in subscriptions.values():
            s.discard(writer)
        if will:
            wt, wm, wr = will
            log.info("  客户端掉线，发布遗嘱 %s", wt)
            await publish(wt, wm, wr)
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass
        log.info("  断开 client=%s", client_id)


def _listen_socket():
    """自己建监听 socket 并开启 SO_REUSEADDR。
    Windows 上如果刚从上次关闭时断开过连接，端口会停留在 TIME_WAIT，
    默认 bind 会报 10048（地址已被使用）而失败十几秒到两分钟。
    开了 SO_REUSEADDR 就能立刻重新监听，用户关了再开不用等。"""
    import socket as _socket
    s = _socket.socket(_socket.AF_INET, _socket.SOCK_STREAM)
    s.setsockopt(_socket.SOL_SOCKET, _socket.SO_REUSEADDR, 1)
    try:
        s.bind((HOST, PORT))
        s.listen(128)
        s.setblocking(False)
    except OSError:
        s.close()
        raise
    return s


async def main():
    srv = await asyncio.start_server(handle_client, sock=_listen_socket())
    log.info("MQTT Broker 启动: %s:%d  (%s)", HOST, PORT,
             datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    async with srv:
        await srv.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        log.info("已停止")
