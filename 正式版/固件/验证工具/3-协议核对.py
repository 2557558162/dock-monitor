# -*- coding: utf-8 -*-
"""
协议核对：用官方《LD2410C 串口通信协议 V1.09》手册里的示例字节，
逐字节核对固件 radarCmdAck 的发送帧构造与 ACK 解析。

直接运行：python 3-协议核对.py
全部通过才说明协议实现与官方一致。
"""

def build(cmd, val=b""):
    """复刻固件 radarCmdAck 的发送帧构造"""
    dlen = 2 + len(val)                      # 帧内数据长度 = 命令字(2) + 命令值
    return (bytes([0xFD, 0xFC, 0xFB, 0xFA, dlen & 0xFF, dlen >> 8,
                   cmd & 0xFF, cmd >> 8]) + val + bytes([0x04, 0x03, 0x02, 0x01]))


def parse(rx, cmd):
    """复刻固件 radarCmdAck 的 ACK 解析，返回 (是否成功, 状态码, 返回值)"""
    expect = cmd | 0x0100                   # ★ ACK 命令字 = 发送命令字 | 0x0100
    for i in range(0, len(rx) - 9):
        if rx[i:i+4] != bytes([0xFD, 0xFC, 0xFB, 0xFA]):
            continue
        alen = rx[i+4] | (rx[i+5] << 8)
        if alen < 4 or alen > 64:
            continue
        tl = i + 6 + alen
        if tl + 4 > len(rx):
            continue
        if rx[tl:tl+4] != bytes([0x04, 0x03, 0x02, 0x01]):
            continue
        got = rx[i+6] | (rx[i+7] << 8)
        status = rx[i+8] | (rx[i+9] << 8)
        if got != expect:
            continue
        return status == 0, status, rx[i+10:i+6+alen]
    return False, None, b""


SENS = 20      # 固件里的 SENS_ALL_GATES
ok = True


def chk(name, got, want):
    global ok
    good = (got == want)
    ok &= good
    print(("✔ " if good else "✘ ") + name)
    if not good:
        print("   实际:", got.hex(" ").upper())
        print("   官方:", want.hex(" ").upper())


print("=== 发送帧核对（官方手册 2.2.1 / 2.2.2 / 2.2.4 / 2.2.7）===")
chk("使能配置 0x00FF", build(0x00FF, bytes([0x01, 0x00])),
    bytes.fromhex("FD FC FB FA 04 00 FF 00 01 00 04 03 02 01"))
chk("结束配置 0x00FE", build(0x00FE),
    bytes.fromhex("FD FC FB FA 02 00 FE 00 04 03 02 01"))
chk("读取参数 0x0061", build(0x0061),
    bytes.fromhex("FD FC FB FA 02 00 61 00 04 03 02 01"))

sv = bytes([0x00, 0x00,                    # 距离门字 0x0000
            0xFF, 0xFF, 0x00, 0x00,        # 距离门值 0x0000FFFF = 所有门
            0x01, 0x00, SENS & 0xFF, SENS >> 8, 0x00, 0x00,   # 运动灵敏度
            0x02, 0x00, SENS & 0xFF, SENS >> 8, 0x00, 0x00])  # 静止灵敏度
official = bytes.fromhex("FD FC FB FA 14 00 64 00 00 00 FF FF 00 00 01 00 28 00 00 00 02 00 28 00 00 00 04 03 02 01")
chk("灵敏度 0x0064（结构同官方，仅值 20 vs 官方示例 40）", build(0x0064, sv),
    official.replace(bytes([0x28, 0x00, 0x00, 0x00]), bytes([SENS, 0x00, 0x00, 0x00])))

print("\n=== ACK 解析核对（官方手册 ACK 示例）===")
cases = [
    ("使能配置 ACK", 0x00FF, "FD FC FB FA 08 00 FF 01 00 00 01 00 40 00 04 03 02 01"),
    ("结束配置 ACK", 0x00FE, "FD FC FB FA 04 00 FE 01 00 00 04 03 02 01"),
    ("灵敏度 ACK",   0x0064, "FD FC FB FA 04 00 64 01 00 00 04 03 02 01"),
    ("读取参数 ACK", 0x0061, "FD FC FB FA 1C 00 61 01 00 00 AA 08 08 08 14 14 14 14 14 14 14 14 14 "
                            "19 19 19 19 19 19 19 19 19 05 00 04 03 02 01"),
]
for name, cmd, hexs in cases:
    good, status, payload = parse(bytes.fromhex(hexs), cmd)
    print(("✔ " if good else "✘ ") + "%s | 状态=%s | 返回值 %d 字节" % (name, status, len(payload)))
    ok &= good

print("\n=== 读回返回值布局（固件偏移：运动=pl[4+g] 静止=pl[13+g]）===")
_, _, pl = parse(bytes.fromhex(cases[3][2]), 0x0061)
print("头=0x%02X  最大距离门N=%u  配置运动门=%u  配置静止门=%u" % (pl[0], pl[1], pl[2], pl[3]))
print("运动灵敏度 0~8:", list(pl[4:13]))
print("静止灵敏度 0~8:", list(pl[13:22]))
print("无人持续时间:", pl[22] | (pl[23] << 8))
layout_ok = list(pl[4:13]) == [0x14] * 9 and list(pl[13:22]) == [0x19] * 9
print(("✔ " if layout_ok else "✘ ") + "固件读回偏移正确")
ok &= layout_ok

print("\n=== 结论:", "协议实现与官方一致 ✅" if ok else "与官方不一致 ❌", "===")
raise SystemExit(0 if ok else 1)
