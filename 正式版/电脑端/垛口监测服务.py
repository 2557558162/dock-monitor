# -*- coding: utf-8 -*-
"""
垛口车辆到离场监测 · 一体化服务（单 exe 版）
============================================
把 MQTT 服务、中枢归档、网页看板三件事收进同一个进程的三个线程：

  - 双击即启动，自带 Python 运行时，目标电脑不需要装 Python
  - 任意一路崩溃/退出，5 秒内自动重启（线程级看护）
  - 日志写 logs\\app.log（超过 5MB 自动滚动），停留记录写 dock_events.csv
  - 两个文件都落在 exe 同级目录，拷走整个文件夹即可迁移
  - 关掉本窗口 = 停止服务

命令行：
  --no-browser          启动后不自动打开浏览器
  --crash-once=<服务名>  自检用：让 broker/hub/web 故意崩一次，验证自动重启
"""

import os
import sys
import time
import threading
import traceback
from datetime import datetime

WEB_PORT = 8765
MQTT_PORT = 1883
STOP = threading.Event()
START_TS = time.time()


# ------------------------- 路径：一律以 exe 所在目录为准 -------------------------
def _app_dir() -> str:
    if getattr(sys, "frozen", False):
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


BASE = _app_dir()
try:
    os.chdir(BASE)
except Exception:
    pass

LOG_DIR = os.path.join(BASE, "logs")
CSV_FILE = os.path.join(BASE, "dock_events.csv")
try:
    os.makedirs(LOG_DIR, exist_ok=True)
except Exception:
    pass
LOG_FILE = os.path.join(LOG_DIR, "app.log")


def log(msg: str):
    line = "[{}] {}".format(datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    try:
        print(line, flush=True)
    except Exception:
        pass
    try:
        if os.path.exists(LOG_FILE) and os.path.getsize(LOG_FILE) > 5 * 1024 * 1024:
            os.replace(LOG_FILE, LOG_FILE + ".1")
        with open(LOG_FILE, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except Exception:
        pass


# ---------------------------- 导入三个服务模块 ----------------------------
try:
    import mini_broker
    import hub as hub_mod
    import web_dashboard as web_mod
except Exception:
    log("导入服务模块失败（exe 打包不完整）：")
    log(traceback.format_exc())
    try:
        time.sleep(8)
    except Exception:
        pass
    sys.exit(1)

# 打包成 exe 后，模块里的 __file__ 指向临时解包目录，必须把归档路径改到 exe 同级
hub_mod.LOG_FILE = CSV_FILE

# 默认收敛日志：不刷屏（每条上报都打一行会淹没有用信息）。
# 需要逐条排查时加 --verbose 启动。
VERBOSE = ("--verbose" in sys.argv) or ("-v" in sys.argv)
if not VERBOSE:
    try:
        import logging
        mini_broker.log.setLevel(logging.WARNING)
    except Exception:
        pass
    hub_mod.print_dashboard = lambda: None   # 关掉中枢每 10 秒的大块表格


# ------------------------------ 工具函数 ------------------------------
def port_in_use(port: int) -> bool:
    import socket
    s = socket.socket()
    s.settimeout(0.35)
    try:
        return s.connect_ex(("127.0.0.1", port)) == 0
    except Exception:
        return False
    finally:
        try:
            s.close()
        except Exception:
            pass


CRASH_ONCE = None
for _a in sys.argv[1:]:
    if _a.startswith("--crash-once="):
        CRASH_ONCE = _a.split("=", 1)[1].strip().lower()
_crashed = set()


# ------------------------------ 三个服务入口 ------------------------------
def run_broker():
    import asyncio
    asyncio.run(mini_broker.main())


def run_hub():
    hub_mod.main()


def run_web():
    web_mod.main()


SERVICES = [
    ("broker", "MQTT 服务 :{}".format(MQTT_PORT), run_broker),
    ("hub", "中枢归档 → dock_events.csv", run_hub),
    ("web", "网页看板 :{}".format(WEB_PORT), run_web),
]


def supervise(name: str, label: str, fn):
    """线程级看护：跑完或崩了都自动重启，永不退出（除非收到停止指令）"""
    backoff = 5
    while not STOP.is_set():
        try:
            log("[{}] 启动 → {}".format(name, label))
            if CRASH_ONCE == name and name not in _crashed:
                _crashed.add(name)
                time.sleep(6)
                raise RuntimeError("自检注入的模拟故障（验证自动重启用）")
            fn()
            log("[{}] 意外退出，{} 秒后自动重启".format(name, backoff))
        except Exception as e:
            log("[{}] 崩溃：{}".format(name, e))
            for ln in traceback.format_exc().splitlines()[-3:]:
                log("[{}]   {}".format(name, ln))
        if STOP.wait(backoff):
            break


def heartbeat():
    """每 30 秒打一行状态，让人一眼看出程序还活着"""
    LABEL = {"free": "空闲", "occupied": "有车", "offline": "离线", "radar_off": "雷达断线"}
    while not STOP.wait(30):
        try:
            snap = web_mod.snapshot()
            parts = []
            for d in snap.get("docks", []):
                t = "垛口{}-{}".format(d["dock"], LABEL.get(d["state"], d["state"]))
                if d["state"] in ("occupied", "free") and d.get("dist_cm"):
                    t += "({}cm)".format(d["dist_cm"])
                parts.append(t)
            up = int(time.time() - START_TS)
            log("[心跳] 运行 {}时{}分 | {} | 今日离场 {}".format(
                up // 3600, up % 3600 // 60,
                "；".join(parts) if parts else "等待节点上报",
                snap.get("leave_count", 0)))
        except Exception as e:
            log("[心跳] 读取状态失败：{}".format(e))


def set_title(text: str):
    try:
        import ctypes
        ctypes.windll.kernel32.SetConsoleTitleW(text)
    except Exception:
        pass


# -------------------------------- 主流程 --------------------------------
def main():
    set_title("垛口车辆到离场监测 · 一体化服务（请勿关闭本窗口）")

    log("=" * 62)
    log("  垛口车辆到离场监测 · 一体化服务  v2.0")
    log("  程序目录：{}".format(BASE))
    log("  看板地址：http://127.0.0.1:{}".format(WEB_PORT))
    log("  日志：logs\\app.log     停留记录：dock_events.csv")
    log("  本窗口请勿关闭 —— 关掉即停止全部监测服务")
    log("=" * 62)

    busy = [p for p in (MQTT_PORT, WEB_PORT) if port_in_use(p)]
    if len(busy) == 2:
        # 两个端口都被占 → 服务已经跑着了，不要开第二份（否则会互相抢端口）
        log("[提示] 检测到服务已在运行（1883 和 8765 都被占用）。")
        log("       本窗口不会启动第二份服务，3 秒后自动关闭；看板已为你打开。")
        if "--no-browser" not in sys.argv:
            try:
                import webbrowser
                webbrowser.open("http://127.0.0.1:{}".format(WEB_PORT))
            except Exception:
                pass
        time.sleep(3)
        return
    if busy:
        log("[提示] 端口 {} 已被其他程序占用，本程序会等待其释放后接管。".format(busy))

    # 1) 先起 broker
    threading.Thread(target=supervise, args=SERVICES[0], daemon=True).start()
    for _ in range(20):
        if port_in_use(MQTT_PORT) or STOP.is_set():
            break
        time.sleep(1)

    # 2) 再起中枢与看板
    threading.Thread(target=supervise, args=SERVICES[1], daemon=True).start()
    threading.Thread(target=supervise, args=SERVICES[2], daemon=True).start()
    threading.Thread(target=heartbeat, daemon=True).start()

    # 3) 浏览器
    if "--no-browser" not in sys.argv:
        def open_browser():
            for _ in range(40):
                if STOP.is_set():
                    return
                if port_in_use(WEB_PORT):
                    try:
                        import webbrowser
                        webbrowser.open("http://127.0.0.1:{}".format(WEB_PORT))
                        log("[提示] 已自动打开浏览器看板")
                    except Exception:
                        pass
                    return
                time.sleep(1)
        threading.Thread(target=open_browser, daemon=True).start()

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        log("收到停止指令（Ctrl+C），正在退出...")
    finally:
        STOP.set()
        time.sleep(1)
        log("服务已停止")


if __name__ == "__main__":
    main()
