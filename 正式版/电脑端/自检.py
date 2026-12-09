# -*- coding: utf-8 -*-
"""
一键自检 —— 不依赖 ESP32/雷达，用假数据验证整条软件链路
==========================================================
检查：broker(1883) → 看板接口(8765) → 网页字段显示

运行前：先双击「1-启动服务.bat」和「2-启动看板.bat」
运行：python 自检.py
"""
import json
import socket
import time
import urllib.request

import paho.mqtt.client as mqtt

HOST = "127.0.0.1"


def port_open(port):
    s = socket.socket()
    s.settimeout(0.5)
    ok = s.connect_ex((HOST, port)) == 0
    s.close()
    return ok


def main():
    print("=" * 50)
    print("  垛口监测 · 全链路自检")
    print("=" * 50)

    ok_broker = port_open(1883)
    ok_web = port_open(8765)
    print(f"[1] MQTT broker 1883 : {'通' if ok_broker else '不通'}")
    print(f"[2] 网页看板   8765 : {'通' if ok_web else '不通'}")
    if not ok_broker or not ok_web:
        print("\n[失败] 请先双击「1-启动服务.bat」和「2-启动看板.bat」")
        return

    # 灌一条固件真实格式的数据
    payload = {
        "dock": 1, "present": True, "state": 3,
        "move_dist": 42, "move_energy": 88,
        "still_dist": 40, "still_energy": 90,
        "dist_cm": 41, "detect_dist": 41, "energy": 90,
        "duration_s": 5, "uptime_s": 60, "radar_online": True,
        "test": True,   # 标记：只用于显示验证，中枢不写CSV、看板不计离场
    }
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="selfcheck")
    c.connect(HOST, 1883, 60)
    c.loop_start()
    c.publish("dock/1/presence", json.dumps(payload))   # 非 retain，不覆盖 ESP32 真实状态
    time.sleep(1.2)
    c.loop_stop()
    c.disconnect()
    print("[3] 已灌入测试数据：有车 / dist=41cm / energy=90")

    try:
        data = json.loads(
            urllib.request.urlopen(f"http://{HOST}:8765/api/status", timeout=5).read()
        )
    except Exception as e:
        print(f"\n[失败] 读看板接口出错：{e}")
        return

    dock1 = next((d for d in data.get("docks", []) if d["dock"] == 1), None)
    print(f"[4] 看板返回：{json.dumps(dock1, ensure_ascii=False)}")

    checks = []
    checks.append(("状态有车", dock1 and dock1["state"] == "occupied"))
    checks.append(("距离=41", dock1 and dock1["dist_cm"] == 41))
    checks.append(("能量=90", dock1 and dock1["energy"] == 90))
    checks.append(("雷达在线字段", dock1 and dock1.get("radar_online") is True))

    print("\n" + "-" * 50)
    all_ok = True
    for name, passed in checks:
        print(f"  [{'PASS' if passed else 'FAIL'}] {name}")
        all_ok = all_ok and bool(passed)
    print("-" * 50)

    # 自动恢复现场：发一条空闲数据，把看板刷回"空闲"，避免残留"有车"误导
    restore = {
        "dock": 1, "present": False, "state": 0,
        "dist_cm": 0, "energy": 0, "radar_online": True,
        "test": True,
    }
    c2 = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="selfcheck-restore")
    c2.connect(HOST, 1883, 60)
    c2.loop_start()
    c2.publish("dock/1/presence", json.dumps(restore))
    time.sleep(1.0)
    c2.loop_stop()
    c2.disconnect()
    print("[5] 已自动恢复现场：看板回到「空闲」，CSV 不记测试记录。")

    if all_ok:
        print("\n[结论] 全链路正常，软件部分无需改动。")
        print("       若 ESP32 已烧录正式固件并通电，人靠近雷达即可看到「有车」。")
    else:
        print("\n[结论] 有项未通过，检查看板程序是否为最新版。")
    print("=" * 50)


if __name__ == "__main__":
    main()
