# -*- coding: utf-8 -*-
"""
垛口实时网页看板
================
订阅 MQTT 的 dock/+/presence，在浏览器里实时显示各垛口状态。
只负责显示，不写 CSV（归档仍由唯一的 hub.py 负责，避免重复记录）。

运行：python web_dashboard.py
然后浏览器打开：http://127.0.0.1:8765
停止：Ctrl+C
"""

import json
import os
import time
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from datetime import datetime
from collections import defaultdict

import paho.mqtt.client as mqtt

MQTT_HOST = os.environ.get("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
HTTP_PORT = 8765
STALE_SEC = 90   # 超过此秒数没收到数据 → 判离线（兜底，防止 LWT 未转达时永久卡「有车」）
BOOT_GRACE_SEC = 20  # 节点开机 20 秒内上报的 present=false 不算离场（开机默认空闲，还没来得及判到车）

# ---------- 局域网 IP 自动探测（缓存 5 分钟，换环境重启即刷新） ----------
_lan_ip = {"v": "127.0.0.1", "t": 0.0}


def get_lan_ip():
    now = time.time()
    if _lan_ip["t"] and now - _lan_ip["t"] < 300:
        return _lan_ip["v"]
    ip = "127.0.0.1"
    try:  # 不真实发包，仅让系统选择出口网卡
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(1)
        s.connect(("223.5.5.5", 80))
        cand = s.getsockname()[0]
        s.close()
        if cand and not cand.startswith("127."):
            ip = cand
    except Exception:
        pass
    if ip == "127.0.0.1":
        try:  # 离线兜底：取本机 hostname 解析
            cand = socket.gethostbyname(socket.gethostname())
            if cand and not cand.startswith("127."):
                ip = cand
        except Exception:
            pass
    _lan_ip["v"], _lan_ip["t"] = ip, now
    return ip


_qr = {"ip": None, "svg": None}


def qrcode_svg():
    """看板地址二维码 SVG；qrcode 库缺失时返回 None（页面仍显示地址文字）"""
    ip = get_lan_ip()
    if _qr["ip"] == ip and _qr["svg"]:
        return _qr["svg"]
    try:
        import io
        import qrcode
        import qrcode.image.svg
        qr = qrcode.QRCode(image_factory=qrcode.image.svg.SvgPathImage,
                           box_size=10, border=2)
        qr.add_data(f"http://{ip}:{HTTP_PORT}")
        qr.make(fit=True)
        buf = io.BytesIO()  # lxml 环境下 SVG 按 bytes 写入，必须用二进制流
        qr.make_image().save(buf)
        svg = buf.getvalue().decode("utf-8")
        _qr["ip"], _qr["svg"] = ip, svg
        return svg
    except Exception:
        return None

docks = defaultdict(lambda: {
    "present": None, "dist_cm": 0, "rssi": 0, "energy": 0,
    "since": None, "online": False, "last_seen": 0, "radar_online": True,
    "fw": "",
})
leave_count = 0
_count_day = datetime.now().strftime("%Y-%m-%d")   # 「今日离场」所属日期，跨天清零
lock = threading.Lock()
events = []          # 最近事件流：让页面能看见"到位/离场/雷达断线/恢复/掉线"
EVENTS_MAX = 30


def add_event(kind: str, dock_id: int, text: str):
    """记录一条事件（最新的在最前面）"""
    events.insert(0, {
        "time": datetime.now().strftime("%H:%M:%S"),
        "kind": kind,
        "dock": dock_id,
        "text": text,
    })
    del events[EVENTS_MAX:]


def on_connect(client, userdata, flags, reason_code, properties=None):
    client.subscribe("dock/+/presence")
    client.subscribe("dock/+/status")
    print(f"[web] 已连 MQTT {MQTT_HOST}:{MQTT_PORT}")


def _roll_day():
    """跨过零点把「今日离场」清零（调用方需持有 lock）"""
    global leave_count, _count_day
    today = datetime.now().strftime("%Y-%m-%d")
    if today != _count_day:
        _count_day = today
        leave_count = 0


def on_message(client, userdata, msg):
    global leave_count
    parts = msg.topic.split("/")
    if len(parts) < 3 or parts[0] != "dock":
        return
    try:
        dock_id = int(parts[1])
    except ValueError:
        return

    if parts[2] == "status":
        if msg.payload.decode(errors="replace") == "offline":
            with lock:
                if docks[dock_id]["online"]:
                    docks[dock_id]["online"] = False
                    add_event("offline", dock_id, "节点掉线（断电/断网）")
        return

    try:
        data = json.loads(msg.payload.decode(errors="replace"))
    except json.JSONDecodeError:
        return

    with lock:
        d = docks[dock_id]
        d["online"] = True
        d["last_seen"] = time.time()
        # 固件字段：move_dist / detect_dist / energy；兼容旧版 dist_cm / rssi
        dist = data.get("dist_cm")
        if dist in (None, 0):
            dist = data.get("move_dist", data.get("detect_dist", 0))
        d["dist_cm"] = dist
        d["rssi"] = data.get("rssi", 0)
        # 记录能量值，页面作为信号强度参考显示
        d["energy"] = data.get("energy", data.get("move_energy", 0))
        prev_radar = d["radar_online"]
        d["radar_online"] = data.get("radar_online", True)  # 固件新版字段；老固件缺省视为在线
        d["fw"] = str(data.get("fw", "") or "")             # 固件版本号；老固件无此字段则为空
        is_test = bool(data.get("test", False))  # 自检假数据：显示但不计离场
        present = bool(data.get("present", False))
        _roll_day()
        uptime = data.get("uptime_s")
        if d["present"] is None:
            d["present"] = present                   # 看板刚启动的第一条：只同步状态，不算到位/离场
            if present:
                d["since"] = time.time()
        elif (d["present"] and not present and isinstance(uptime, (int, float))
              and uptime < BOOT_GRACE_SEC):
            pass                                     # 节点刚重启：开机默认空闲，不是车走了，等它重新判定
        elif present != d["present"]:
            d["present"] = present
            if present:
                d["since"] = time.time()
                add_event("arrive", dock_id, f"车辆到位 · 距离 {dist} cm")
            else:
                dur = int(time.time() - d["since"]) if d["since"] else 0
                if d["since"] and not is_test:
                    leave_count += 1
                d["since"] = None
                if d["radar_online"]:
                    add_event("leave", dock_id, f"车辆离场 · 停留 {dur//60}分{dur%60}秒")
                else:
                    add_event("leave", dock_id, f"车辆离场 · 雷达已断线（{dur//60}分{dur%60}秒）")
        # 雷达在线状态翻转也记一条
        if prev_radar != d["radar_online"]:
            if d["radar_online"]:
                add_event("radar_on", dock_id, "雷达恢复在线")
            else:
                add_event("radar_off", dock_id, "⚠ 雷达断线（拔线/断电）")


def snapshot():
    now = time.time()
    out = []
    with lock:
        for dock_id in sorted(docks):
            d = docks[dock_id]
            stale = d["last_seen"] == 0 or (now - d["last_seen"]) > STALE_SEC
            if not d["online"] or stale:
                state = "offline"       # 掉线或超时无数据
                dur = 0
            elif not d["radar_online"]:
                state = "radar_off"     # 节点在线，但雷达断线：明确标出，不混成"空闲"
                dur = int(now - d["since"]) if (d["present"] and d["since"]) else 0
            elif d["present"]:
                state = "occupied"
                dur = int(now - d["since"]) if d["since"] else 0
            else:
                state = "free"
                dur = 0
            out.append({
                "dock": dock_id,
                "state": state,
                "duration": dur,
                "dist_cm": d["dist_cm"],
                "rssi": d["rssi"],
                "energy": d["energy"],
                "radar_online": d["radar_online"] and not stale,
                "fw": d.get("fw", ""),
                "stale": stale,
            })
    with lock:
        _roll_day()
        cnt = leave_count
    lan_ip = get_lan_ip()
    return {"docks": out, "leave_count": cnt,
            "events": list(events),
            "lan_ip": lan_ip,
            "board_url": f"http://{lan_ip}:{HTTP_PORT}",
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S")}


PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>垛口实时看板</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: "Microsoft YaHei", sans-serif; background:#0e1524; color:#e8eef7; min-height:100vh; padding:28px; }
  h1 { font-size:22px; font-weight:600; letter-spacing:1px; }
  .sub { color:#7d8ba3; font-size:13px; margin-top:6px; }
  .bar { display:flex; justify-content:space-between; align-items:flex-end; margin-bottom:24px; }
  .stat { display:flex; gap:28px; }
  .stat b { display:block; font-size:26px; color:#4fd1c5; }
  .stat span { font-size:12px; color:#7d8ba3; }
  .grid { display:grid; grid-template-columns:repeat(auto-fill,minmax(220px,1fr)); gap:18px; }
  .card { background:#151f33; border:1px solid #24324c; border-radius:14px; padding:20px; position:relative; overflow:hidden; }
  .card::before { content:""; position:absolute; left:0; top:0; bottom:0; width:4px; background:#3a4a66; }
  .card.free::before { background:#38b97a; }
  .card.occupied::before { background:#e2524f; }
  .card.offline::before { background:#5a6474; }
  .card.radar_off::before { background:#f0a742; }
  .dock-no { font-size:13px; color:#9fb0c8; }
  .state { font-size:24px; font-weight:700; margin:10px 0 6px; }
  .free .state { color:#4ade80; }
  .occupied .state { color:#ff6b68; }
  .offline .state { color:#6b7688; }
  .radar_off .state { color:#f0a742; }
  .detail { font-size:13px; color:#8fa0b8; line-height:1.9; }
  .fw { font-size:11px; color:#5f708a; margin-top:8px; letter-spacing:.3px; }
  .dot { display:inline-block; width:8px; height:8px; border-radius:50%; margin-right:6px; background:#3a4a66; }
  .free .dot{background:#38b97a;box-shadow:0 0 8px #38b97a;}
  .occupied .dot{background:#e2524f;box-shadow:0 0 8px #e2524f;}
  .radar_off .dot{background:#f0a742;box-shadow:0 0 8px #f0a742;}
  .empty { color:#7d8ba3; font-size:14px; padding:40px 0; }
  .events { margin-top:26px; background:#131c2c; border:1px solid #24324c; border-radius:14px; padding:18px 20px; }
  .events h2 { font-size:14px; color:#9fb0c8; font-weight:600; margin-bottom:12px; letter-spacing:.5px; }
  .ev { display:flex; gap:10px; font-size:13px; padding:6px 0; border-bottom:1px solid #1d283a; }
  .ev:last-child { border-bottom:none; }
  .ev .t { color:#5f6d84; font-family:Consolas,monospace; flex:0 0 66px; }
  .ev .d { color:#7f8fa8; flex:0 0 58px; }
  .ev .m { flex:1; }
  .ev.arrive .m { color:#ff8a87; }
  .ev.leave .m { color:#6ee7a0; }
  .ev.radar_off .m { color:#f0a742; }
  .ev.radar_on .m { color:#4fd1c5; }
  .ev-empty { color:#5f6d84; font-size:13px; }
  #qrbtn { background:#1b2a45; color:#4fd1c5; border:1px solid #2d4160; border-radius:10px; padding:10px 16px; font-size:13px; cursor:pointer; font-family:inherit; }
  #qrbtn:hover { background:#22345a; }
  #qrmodal { display:none; position:fixed; left:0; top:0; right:0; bottom:0; background:rgba(5,10,20,.66); z-index:99; align-items:center; justify-content:center; }
  #qrmodal.show { display:flex; }
  #qrmodal .panel { background:#151f33; border:1px solid #24324c; border-radius:14px; padding:26px 30px; text-align:center; max-width:340px; }
  #qrmodal img { width:250px; height:250px; background:#fff; border-radius:10px; padding:8px; display:block; margin:0 auto; }
  #qrmodal .u { margin-top:12px; font-family:Consolas,monospace; color:#4fd1c5; font-size:15px; }
  #qrmodal .tip { margin-top:8px; color:#7d8ba3; font-size:12px; line-height:1.6; }
</style>
</head>
<body>
  <div class="bar">
    <div>
      <h1>垛口实时看板</h1>
      <div class="sub" id="clock">连接中...</div>
    </div>
    <div class="stat">
      <button id="qrbtn" type="button" onclick="document.getElementById('qrmodal').classList.add('show')">手机扫码</button>
      <div><b id="total">0</b><span>今日离场</span></div>
      <div><b id="online">0</b><span>在线节点</span></div>
    </div>
  </div>
  <div class="grid" id="grid"><div class="empty">等待节点上报...</div></div>
  <div class="events">
    <h2>事件流（最近 30 条）</h2>
    <div id="events"><div class="ev-empty">暂无事件</div></div>
  </div>
  <div id="qrmodal" onclick="document.getElementById('qrmodal').classList.remove('show')">
    <div class="panel" onclick="event.stopPropagation()">
      <div style="font-size:14px;color:#9fb0c8;margin-bottom:14px;">手机连同一 WiFi 后扫码打开</div>
      <img id="qrimg" src="/qrcode.svg" alt="看板二维码">
      <div class="u" id="qrurl"></div>
      <div class="tip">二维码永远指向当前这台电脑，IP 变了不用改任何配置</div>
      <div style="margin-top:14px;"><button id="qrbtn" type="button" onclick="document.getElementById('qrmodal').classList.remove('show')">关闭</button></div>
    </div>
  </div>
<script>
const LABEL = {free:"空闲", occupied:"有车", offline:"离线", radar_off:"雷达断线"};
async function refresh(){
  try{
    const r = await fetch("/api/status?t="+Date.now());
    const d = await r.json();
    document.getElementById("clock").textContent = "最后更新 " + d.time + "  ·  自动刷新 2 秒";
    const bu = document.getElementById("qrurl");
    if(bu && d.board_url) bu.textContent = d.board_url;
    document.getElementById("total").textContent = d.leave_count;
    document.getElementById("online").textContent = d.docks.filter(x=>x.state==="occupied"||x.state==="free").length;
    const grid = document.getElementById("grid");
    if(!d.docks.length){ grid.innerHTML = '<div class="empty">等待节点上报...</div>'; }
    else {
      grid.innerHTML = d.docks.map(x=>{
        let detail = "";
        if(x.state==="occupied"){
          const m=Math.floor(x.duration/60), s=x.duration%60;
          detail = `已停 ${m}分${s}秒<br>距离 ${x.dist_cm} cm<br>能量 ${x.energy}`;
        } else if(x.state==="free"){
          detail = "等待车辆进入";
        } else if(x.state==="radar_off"){
          detail = `<span style="color:#f0a742">⚠ 雷达断线，无法检测<br>检查雷达 V5/GND/TX/RX</span>`;
        } else {
          detail = "节点无上报" + (x.stale?"（超时）":"");
        }
        return `<div class="card ${x.state}">
          <div class="dock-no"><span class="dot"></span>垛口 ${x.dock}</div>
          <div class="state">${LABEL[x.state]}</div>
          <div class="detail">${detail}</div>
          ${x.fw ? `<div class="fw">固件 v${x.fw}</div>` : ""}
        </div>`;
      }).join("");
    }
    const evs = d.events||[];
    document.getElementById("events").innerHTML = evs.length
      ? evs.map(e=>`<div class="ev ${e.kind}"><span class="t">${e.time}</span><span class="d">垛口${e.dock}</span><span class="m">${e.text}</span></div>`).join("")
      : '<div class="ev-empty">暂无事件</div>';
  }catch(e){}
}
refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/api/status"):
            body = json.dumps(snapshot(), ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/qrcode.svg"):
            svg = qrcode_svg()
            if svg:
                body = svg.encode("utf-8")
                ctype = "image/svg+xml"
                code = 200
            else:
                body = "qrcode library missing".encode("utf-8")
                ctype = "text/plain; charset=utf-8"
                code = 503
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    def log_message(self, *args):
        pass


def main():
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="dock-web")
    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(MQTT_HOST, MQTT_PORT, 60)
    except Exception as e:
        print(f"[web] 连 MQTT 失败：{e}")
        print("先启动 broker：python mqtt/mini_broker.py")
        return
    client.loop_start()

    srv = ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler)
    print(f"[web] 看板已启动：http://127.0.0.1:{HTTP_PORT}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[web] 已停止")
    finally:
        client.loop_stop()
        srv.shutdown()


if __name__ == "__main__":
    main()
