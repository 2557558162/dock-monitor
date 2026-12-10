"""
dock-monitor 中枢
=================
订阅所有 ESP32 节点上报的 MQTT 状态，汇总为实时垛口看板并归档停留记录。

运行：python hub.py
      默认连 127.0.0.1:1883，可用环境变量 MQTT_HOST 覆盖

数据契约（与 LD2410_DockNode.ino 一致）：
  主题：dock/<ID>/presence
  载荷：{"dock":1,"present":true,"state":3,"move_dist":30,
         "dist_cm":30,"energy":100,"duration_s":12,"uptime_s":1234,
         "radar_online":true}
  遗嘱：dock/<ID>/status  = "offline"（节点掉线时 broker 自动发布）
  注：radar_online=false 表示雷达断线（拔线/断电），固件会自动上报 present=false
"""

import os
import json
import time
import csv
from datetime import datetime
from collections import defaultdict

import paho.mqtt.client as mqtt

MQTT_HOST = os.environ.get("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
LOG_FILE = os.path.join(os.path.dirname(__file__), "dock_events.csv")
BOOT_GRACE_SEC = 20  # 节点开机 20 秒内上报的 present=false 不算离场（开机默认空闲，还没来得及判到车）

# 每个垛口的当前状态与计时
docks: dict[int, dict] = defaultdict(lambda: {
    "present": None, "dist_cm": 0, "rssi": 0,
    "since": None, "last_seen": 0, "online": False,
})
# 停留归档：(dock, arrive_ts, leave_ts, duration_s)
stays: list[tuple] = []


def log(event: str, dock: int, detail: str = ""):
    ts = datetime.now().strftime("%H:%M:%S")
    print(f"[{ts}] {event:<10} 垛口{dock}  {detail}", flush=True)


def write_csv(dock: int, arrive: float, leave: float):
    new = not os.path.exists(LOG_FILE)
    with open(LOG_FILE, "a", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["dock", "arrive_time", "leave_time", "duration_sec"])
        fmt = lambda t: datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S")
        w.writerow([dock, fmt(arrive), fmt(leave), round(leave - arrive)])


def on_connect(client, userdata, flags, reason_code, properties=None):
    client.subscribe("dock/+/presence")
    client.subscribe("dock/+/status")
    print(f"\n=== 中枢已连接 {MQTT_HOST}:{MQTT_PORT} ===")
    print("订阅 dock/+/presence 和 dock/+/status\n")


def on_message(client, userdata, msg):
    parts = msg.topic.split("/")
    if len(parts) < 3 or parts[0] != "dock":
        return
    try:
        dock_id = int(parts[1])
    except ValueError:
        return

    # 遗嘱消息：节点掉线
    if parts[2] == "status":
        payload = msg.payload.decode(errors="replace")
        if payload == "offline":
            d = docks[dock_id]
            d["online"] = False
            log("节点掉线", dock_id, "LWT 遗嘱触发")
        return

    # 状态上报
    try:
        data = json.loads(msg.payload.decode(errors="replace"))
    except json.JSONDecodeError:
        return

    d = docks[dock_id]
    d["online"] = True
    d["last_seen"] = time.time()
    d["dist_cm"] = data.get("dist_cm", 0)
    d["rssi"] = data.get("rssi", 0)
    radar_online = data.get("radar_online", True)
    is_test = bool(data.get("test", False))   # 自检假数据：不记 CSV、不打业务日志
    present = bool(data.get("present", False))

    if is_test:
        # 自检数据照常刷新内存状态（让看板能验证），但不写归档、不打日志
        d["present"] = present
        if present:
            d["since"] = time.time()
        else:
            d["since"] = None
        return

    uptime = data.get("uptime_s")
    if d["present"] is None:
        # 中枢刚启动收到的第一条：只同步状态，不记到位/离场
        d["present"] = present
        d["since"] = time.time() if present else None
        return
    if d["present"] and not present and isinstance(uptime, (int, float)) and uptime < BOOT_GRACE_SEC:
        # 节点刚重启（开机默认空闲）：不是车走了，保留原到车时间，避免一次停靠被拆成两条 CSV
        return

    if present != d["present"]:
        d["present"] = present
        if present:
            d["since"] = time.time()
            log("车辆到位", dock_id, f"距离 {d['dist_cm']}cm")
        else:
            if d["since"]:
                dur = time.time() - d["since"]
                stays.append((dock_id, d["since"], time.time(), dur))
                write_csv(dock_id, d["since"], time.time())
                why = "雷达断线" if not radar_online else "无目标"
                log("车辆离场", dock_id, f"停留 {dur:.0f} 秒，已归档（{why}）")
            else:
                log("车辆离场", dock_id)
            d["since"] = None


def print_dashboard():
    """每 10 秒打印一次实时看板"""
    while True:
        time.sleep(10)
        print("\n" + "=" * 56)
        print(f"  垛口实时状态   {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        print("=" * 56)
        if not docks:
            print("  等待节点上报...")
            continue
        for dock_id in sorted(docks):
            d = docks[dock_id]
            if not d["online"]:
                state = "离线"
            elif d["present"]:
                dur = int(time.time() - d["since"]) if d["since"] else 0
                state = f"有车  已停 {dur // 60}分{dur % 60}秒  距离{d['dist_cm']}cm"
            else:
                state = "空闲"
            print(f"  垛口{dock_id}: {state}")
        print(f"  今日累计离场: {len(stays)} 次")
        print("=" * 56, flush=True)


def main():
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="dock-hub")
    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(MQTT_HOST, MQTT_PORT, 60)
    except Exception as e:
        print(f"连接 MQTT 失败：{e}")
        print("先启动 broker：python mqtt/mini_broker.py")
        return
    client.loop_start()

    import threading
    threading.Thread(target=print_dashboard, daemon=True).start()

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n中枢已停止")
        client.loop_stop()


if __name__ == "__main__":
    main()
