/*
 * LD2410_DockNode —— 智慧装卸垛口「车辆到离场」检测节点
 * =========================================================
 * 当前版本：见下方 FIRMWARE_VERSION 宏（唯一版本号来源，勿在本注释里另写版本）
 * 历史版本：v1.0 首版 / v1.1 断线检测 / v1.2 门限自动下发 / v1.3 配置协议修正+盲区过滤+防抖加固
 *
 * 硬件：ESP32 DevKit (CP2102) + HLK-LD2410C (UART 版)
 *
 * 接线（LD2410C → ESP32 DevKit）：
 *   雷达 VCC/V5 → 5V / VIN    （雷达必须 5V，别接 3V3）
 *   雷达 GND    → GND         （必须共地）
 *   雷达 TX     → GPIO16      （交叉）
 *   雷达 RX     → GPIO17      （交叉）
 *
 * 判定逻辑（v1.3 最终版）：
 *   有效目标 = 雷达报告有目标(target!=0) 且 三个距离字段(detect/still/move)中
 *             至少一个落在 [MIN_DIST_CM, MAX_DIST_CM] 内 且 能量>=MIN_ENERGY。
 *   有车 = 有效目标持续 ARRIVE_HOLD_SEC 秒（带 GLITCH_MS 粘滞，抗单帧抖动）。
 *   离场 = 距上一次有效目标 ≥ LEAVE_HOLD_SEC 秒（只看时间，不受抖动影响）。
 *   雷达断线 = 超过 RADAR_TIMEOUT_MS 无数据帧 → 1 秒快速离场 + 看板橙色告警。
 *   ★ 开机默认空闲：没车时盲区自反射(约4cm)被 MIN_DIST_CM 挡掉，永远凑不满 2 秒。
 *
 * v1.2 关键修复 —— 静止目标误判离场：
 *   LD2410C 出厂默认静态门限约 50，静止人体/停稳车辆（呼吸级微动，能量常为
 *   20~46）会被雷达自身滤掉 → target=0 → 30 秒后误判离场。
 *   v1.2 启动时自动下发配置：所有距离段运动/静态门限 = SENS值（默认20），
 *   并把离场防抖加到 60 秒。配置失败不影响主流程（仅打印提示）。
 *
 * v1.3 关键修复（5 项）：
 *   1. 配置协议彻底修正：LD2410C 用标准帧 FD FC FB FA + len + cmd + 04 03 02 01，
 *      且 0x10/0x11 设置门限每次只能设一个距离段（门限值 2 字节小端）。
 *      v1.2 误用了旧版 FF 开头协议 + 9 段一帧 → 雷达不认 → 全 FAIL。
 *      v1.3 逐门限（0~8 段）下发，ACK 按自带长度定位帧尾，校验命令码+状态码。
 *   2. 新增 MIN_DIST_CM 盲区过滤：雷达会"看见"自己（约 4cm 处，能量 69 级别的
 *      自反射噪声）。没有下限过滤时，垛口明明没车也会被判"有车"。
 *   3. pickValid() 逐候选挑选有效距离：detect/still/move 三个字段里只要有一个
 *      落在有效区间就采用——避免真目标被占据 detectDist 的自噪声顶掉。
 *   4. 防抖抗抖动：离场改为「距上次有效目标多久」（单帧抖动不再重置计时）；
 *      到车按「真实有效帧累计时长」判定，GLITCH_MS 粘滞只保持状态、不计入累计
 *      （否则 1.4 秒有效 + 1 秒粘滞会凑满 2 秒误判到车）。
 *   5. 兜底自愈：enter-cfg 失败重试一次；启动 5 秒仍无数据帧则重发退出配置命令。
 *
 * MQTT 主题（hub.py / web_dashboard.py 订阅）：
 *   dock/<DOCK_ID>/presence  状态 JSON（变化时 + 每 HEARTBEAT_SEC 心跳，retain）
 *   dock/<DOCK_ID>/status    online/offline（LWT 遗嘱，掉线自动 offline）
 *
 * 依赖：无第三方库（MQTT 用同目录 MiniMqtt.h）；开发板 esp32 by Espressif。
 * 多垛口：同一份代码，只改 DOCK_ID 后分别烧录。
 */

#include <WiFi.h>
#include "MiniMqtt.h"

/* ==================== 配置区 ==================== */
#define DOCK_ID        1        // 垛口编号：1、2、3…（每个节点必须不同）

/* ★★ 固件版本号 —— 以后每次烧录只改这一处 ★★
 *   改法：只改下面的 FIRMWARE_VERSION 字符串，文件头注释、串口启动横幅、
 *   MQTT 上报的 "fw" 字段会自动跟着变，不用再到处找。
 *   版本规则：改了判定逻辑/参数 → 次版本 +1（1.3 → 1.4）；
 *             只改注释/打印 → 修订号 +1（1.3.0 → 1.3.1）；
 *             接线或协议结构变化 → 主版本 +1（1.x → 2.0）。
 *   烧完务必在串口第一行确认：=== LD2410_DockNode 正式版 v<版本号> === */
#define FIRMWARE_VERSION  "1.3.0"      // 固件版本号（字符串，必须带引号）
#define FIRMWARE_BUILD    "2026-12-10" // 烧录/发布日期，改版本时顺手更新

const char* WIFI_SSID  = "1401";
const char* WIFI_PASS  = "87188376";
const char* MQTT_HOST  = "192.168.2.15";   // 运行 hub.py 的电脑 IP（局域网有线 IP）
const uint16_t MQTT_PORT = 1883;

/* 检测参数 —— 正式值（已按 LD2410C 物理特性校准） */
#define MIN_DIST_CM       40     // 有效检测距离下限(cm)：低于此值为盲区自反射（雷达"看见"自己），不算车
#define MAX_DIST_CM      350     // 有效检测距离上限(cm)：超过判无车
#define MIN_ENERGY        20     // 能量门限：低于此值视为噪声
#define ARRIVE_HOLD_SEC    2     // 连续「有目标」2 秒 → 判定到车（防抖）
#define LEAVE_HOLD_SEC    60     // 连续「无目标」60 秒 → 判定离场（v1.2: 30→60，防静止目标偶发丢失）
#define GLITCH_MS       1000     // 到车防抖粘滞(ms)：容忍自噪声/真目标交替造成的单帧抖动
#define HEARTBEAT_SEC     30     // 心跳上报间隔(秒)
#define RADAR_TIMEOUT_MS  3000   // 雷达无数据超过 3 秒 → 视为雷达断线，立即离场（拔线/断电检测）
#define FRAME_FRESH_MS    500    // 数据新鲜度：超过此毫数无新帧 → 旧数据作废（防断线后陈旧值继续参与判定）

/* v1.2 门限自动配置 —— 解决「静止目标被雷达滤掉」 */
#define SENS_ALL_GATES    20     // 全部距离段（0~8）运动+静态门限统一设为此值
/* ==================================================================== */

#define LED_PIN 2               // 板载 LED（多数 DevKit 低电平点亮）

// 帧头：主动上报 F4F3F2F1；配置应答 FDFCFBFA。两种都认。
static bool isHeader(const uint8_t *b) {
  return (b[0]==0xF4 && b[1]==0xF3 && b[2]==0xF2 && b[3]==0xF1) ||
         (b[0]==0xFD && b[1]==0xFC && b[2]==0xFB && b[3]==0xFA);
}
static const uint8_t ENDF[4] = {0xF8, 0xF7, 0xF6, 0xF5};

WiFiClient net;
MiniMqtt mqtt(net);

struct RadarState {
  uint8_t  target = 0;          // 0=none 1=moving 2=still 3=both
  uint16_t moveDist = 0;  uint8_t moveEnergy = 0;
  uint16_t stillDist = 0; uint8_t stillEnergy = 0;
  uint16_t detectDist = 0;
  bool     valid = false;
} st;

uint8_t buf[256];
size_t  blen = 0;

bool     present = false;       // 最终判定：有车
bool     lastRaw = false;      // 「粘滞后的有效目标」上一次状态（到车防抖用）
uint32_t lastValidMs = 0;      // 最近一次出现有效目标的时间（离场判定只看它）
bool     everValid = false;    // 开机以来是否出现过有效目标
uint32_t presentSince = 0;
uint32_t lastPublish = 0;
uint32_t lastMqttTry = 0;
uint32_t lastFrameMs = 0;       // 最近一次收到有效雷达帧的时间（用于断线检测）

char topicData[48];
char topicStatus[48];

static const char *stateName(uint8_t s) {
  switch (s) {
    case 0: return "none"; case 1: return "moving";
    case 2: return "still"; case 3: return "both";
    default: return "?";
  }
}

/* ---------------- 雷达帧解析 ---------------- */
void handleFrame(const uint8_t *p, uint16_t n) {
  // 数据区前导两种兼容：02 AA ... 或 AA 00 ...
  const uint8_t *q = NULL;
  if (n >= 11 && p[0] == 0x02 && p[1] == 0xAA) q = p + 2;
  else if (n >= 11 && p[0] == 0xAA)             q = p + 2;
  if (!q) return;
  st.target      = q[0];
  st.moveDist    = (uint16_t)q[1] | ((uint16_t)q[2] << 8);
  st.moveEnergy  = q[3];
  st.stillDist   = (uint16_t)q[4] | ((uint16_t)q[5] << 8);
  st.stillEnergy = q[6];
  st.detectDist  = (uint16_t)q[7] | ((uint16_t)q[8] << 8);
  st.valid = true;
  lastFrameMs = millis();       // 收到有效帧，刷新雷达在线时间
}

void parseBuffer() {
  while (true) {
    int idx = -1;
    for (size_t k = 0; k + 3 < blen; k++) {
      if (isHeader(&buf[k])) { idx = (int)k; break; }
    }
    if (idx < 0) { if (blen > 3) { memmove(buf, buf+blen-3, 3); blen = 3; } return; }
    if (idx > 0) { memmove(buf, buf+idx, blen-idx); blen -= idx; }
    if (blen < 6) return;

    uint16_t dlen = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    if (dlen > 200) { memmove(buf, buf+1, blen-1); blen -= 1; continue; }
    if (blen < (size_t)(6 + dlen + 4)) return;

    if (buf[6+dlen]==ENDF[0] && buf[7+dlen]==ENDF[1] &&
        buf[8+dlen]==ENDF[2] && buf[9+dlen]==ENDF[3]) {
      handleFrame(&buf[6], dlen);
    }
    size_t used = (size_t)(6 + dlen + 4);
    memmove(buf, buf+used, blen-used);
    blen -= used;
  }
}

/* 取"有效目标"的距离与能量（v1.3）：
   雷达一帧里有三个距离：detectDist（综合）、stillDist（静态）、moveDist（运动）。
   盲区自反射（约 4cm）常占据 detectDist，而真目标在 still/move 里。
   ★ 必须逐个挑「落在 [MIN_DIST_CM, MAX_DIST_CM] 内」的候选，
     而不是只取 detectDist 再判断——否则真目标会被自噪声顶掉。
   能量取 move/still 中较大者（与 v1.2 语义一致）。
   返回 true = 存在有效距离；返回 false 时 dist 仍给出最近候选，仅供打印/上报。 */
static bool pickValid(uint16_t &dist, uint8_t &energy) {
  const uint16_t cand[3] = { st.detectDist, st.stillDist, st.moveDist };
  energy = (st.stillEnergy > st.moveEnergy) ? st.stillEnergy : st.moveEnergy;
  for (uint8_t i = 0; i < 3; i++) {
    if (cand[i] >= MIN_DIST_CM && cand[i] <= MAX_DIST_CM) {
      dist = cand[i];
      return true;
    }
  }
  dist = cand[0];
  if (dist == 0) dist = (cand[1] > 0) ? cand[1] : cand[2];
  return false;
}

/* ---------------- v1.3 雷达门限自动配置（标准协议） ----------------
   LD2410C 命令帧格式（官方协议）：
     发送：FD FC FB FA + len(2字节小端) + data + 04 03 02 01
     应答：FD FC FB FA + 02 00           + [命令码, 状态码] + 04 03 02 01
           状态码 0x00 = 成功
   关键命令：
     0x01            进入配置模式（无参数）
     0x10 门,00,值L,值H   设置「运动」门限——一次只能设一个距离段
     0x11 门,00,值L,值H   设置「静态」门限——同上
     0x02 00         退出配置模式并写入 Flash（永久生效）
   v1.2 误用旧版 FF 开头协议且 9 段一帧 → 雷达不认 → 全 FAIL。 */

// 发命令并等 ACK；ACK 必须是：头 FD FC FB FA、长度 02 00、命令码匹配、状态 0x00、尾 04 03 02 01
static bool radarCmdAck(const uint8_t *data, uint16_t n, const char *name) {
  uint8_t f[20];
  f[0] = 0xFD; f[1] = 0xFC; f[2] = 0xFB; f[3] = 0xFA;
  f[4] = (uint8_t)(n & 0xFF); f[5] = (uint8_t)(n >> 8);
  memcpy(f + 6, data, n);
  f[6 + n] = 0x04; f[7 + n] = 0x03; f[8 + n] = 0x02; f[9 + n] = 0x01;

  while (Serial2.available()) Serial2.read();     // 冲掉残留字节（周期数据帧片段）
  Serial2.write(f, n + 10);

  uint8_t  r[48];
  size_t   rn = 0;
  uint32_t t0 = millis();
  bool     ok = false;
  while (millis() - t0 < 300) {                   // ACK 通常 10ms 内返回，300ms 兜底
    while (Serial2.available() && rn < sizeof(r)) r[rn++] = Serial2.read();
    for (size_t i = 0; i + 10 <= rn; i++) {
      if (r[i] != 0xFD || r[i+1] != 0xFC || r[i+2] != 0xFB || r[i+3] != 0xFA) continue;
      uint16_t alen = (uint16_t)r[i+4] | ((uint16_t)r[i+5] << 8);  // ACK 数据长度（标准为 2）
      if (alen < 2 || alen > 16) continue;
      size_t tail = i + 6 + alen;
      if (tail + 4 > rn) continue;                                 // 帧未收全
      if (r[i+6] != data[0] || r[i+7] != 0x00) continue;           // 命令码匹配 + 状态成功
      if (r[tail] == 0x04 && r[tail+1] == 0x03 &&
          r[tail+2] == 0x02 && r[tail+3] == 0x01) { ok = true; break; }
    }
    if (ok) break;
    delay(5);
  }
  Serial.printf("[RADAR-CFG] %-10s %s\n", name, ok ? "OK" : "FAIL");
  return ok;
}

void configureRadarSensitivity() {
  delay(300);                                     // 雷达上电稳定
  while (Serial2.available()) Serial2.read();

  const uint8_t enter[] = {0x01};                 // 进入配置模式
  bool ok1 = radarCmdAck(enter, 1, "enter-cfg");
  if (!ok1) {                                     // 雷达上电慢时首次会失败，500ms 后重试一次
    delay(500);
    ok1 = radarCmdAck(enter, 1, "enter-retry");
  }

  bool ok2 = true, ok3 = true;
  if (ok1) {
    for (uint8_t g = 0; g <= 8; g++) {            // 0~8 共 9 个距离段，逐段下发
      uint8_t mv[5] = {0x10, g, 0x00, (uint8_t)(SENS_ALL_GATES & 0xFF),
                       (uint8_t)(SENS_ALL_GATES >> 8)};
      if (!radarCmdAck(mv, 5, "move-set"))  ok2 = false;
      uint8_t sv[5] = {0x11, g, 0x00, (uint8_t)(SENS_ALL_GATES & 0xFF),
                       (uint8_t)(SENS_ALL_GATES >> 8)};
      if (!radarCmdAck(sv, 5, "still-set")) ok3 = false;
    }
  }
  const uint8_t exitCmd[] = {0x02, 0x00};         // 退出并写入 Flash（永久生效）
  radarCmdAck(exitCmd, 2, "exit-save");

  Serial.printf("[RADAR-CFG] 门限=%u/段(运动+静态) 配置%s\n", SENS_ALL_GATES,
                (ok1 && ok2 && ok3) ? "成功" : "失败(仍用出厂门限)");
}

/* ---------------- MQTT ---------------- */
void publishState(bool force) {
  if (!mqtt.connected()) return;
  if (!force && millis() - lastPublish < (uint32_t)HEARTBEAT_SEC * 1000UL) return;

  uint16_t dist; uint8_t energy; pickValid(dist, energy);
  unsigned long dur = present ? (millis() - presentSince) / 1000UL : 0;

  char payload[384];
  snprintf(payload, sizeof(payload),
           "{\"dock\":%d,\"fw\":\"%s\",\"present\":%s,\"state\":%u,"
           "\"move_dist\":%u,\"move_energy\":%u,"
           "\"still_dist\":%u,\"still_energy\":%u,"
           "\"dist_cm\":%u,\"detect_dist\":%u,\"energy\":%u,"
           "\"duration_s\":%lu,\"uptime_s\":%lu,\"radar_online\":%s}",
           DOCK_ID, FIRMWARE_VERSION, present ? "true" : "false", st.target,
           st.moveDist, st.moveEnergy, st.stillDist, st.stillEnergy,
           dist, st.detectDist, energy, dur, millis()/1000UL,
           (st.valid && (millis()-lastFrameMs <= RADAR_TIMEOUT_MS)) ? "true" : "false");

  mqtt.publish(topicData, payload, true);   // retain：新订阅者立刻拿到最新状态
  lastPublish = millis();
  Serial.printf("[MQTT] -> %s %s\n", topicData, payload);
}

void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  static uint32_t lastTry = 0;
  if (millis() - lastTry < 5000) return;
  lastTry = millis();
  Serial.printf("[WIFI] 连接 %s ...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void ensureMqtt() {
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastMqttTry < 5000) return;
  lastMqttTry = millis();

  Serial.printf("[MQTT] 连接 %s:%u ...\n", MQTT_HOST, MQTT_PORT);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);

  char clientId[32];
  snprintf(clientId, sizeof(clientId), "dock-%d-%06X", DOCK_ID,
           (uint32_t)(ESP.getEfuseMac() & 0xFFFFFF));
  char willPayload[] = "offline";   // hub.py / 看板按此字符串判掉线

  bool ok = mqtt.connect(clientId, topicStatus, willPayload);
  if (ok) {
    mqtt.publish(topicStatus, "online", true);
    Serial.printf("[MQTT] 已连接 clientId=%s\n", clientId);
    publishState(true);
  } else {
    Serial.printf("[MQTT] 失败 rc=%d\n", mqtt.state());
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  snprintf(topicData, sizeof(topicData), "dock/%d/presence", DOCK_ID);
  snprintf(topicStatus, sizeof(topicStatus), "dock/%d/status", DOCK_ID);

  Serial.println();
  Serial.printf("=== LD2410_DockNode 正式版 v%s (build %s) ===\n",
                FIRMWARE_VERSION, FIRMWARE_BUILD);
  Serial.printf("DOCK_ID=%d  DIST=%d~%dcm  MIN_ENERGY=%d  "
                "ARRIVE_HOLD=%ds  LEAVE_HOLD=%ds  SENS=%d\n",
                DOCK_ID, MIN_DIST_CM, MAX_DIST_CM, MIN_ENERGY, ARRIVE_HOLD_SEC,
                LEAVE_HOLD_SEC, SENS_ALL_GATES);

  Serial2.begin(256000, SERIAL_8N1, 16, 17);
  configureRadarSensitivity();   // v1.3: 标准协议逐门限下发，降低运动/静态门限防静止目标被滤掉
  ensureWifi();
  lastMqttTry = millis() - 5000;   // 允许立刻尝试一次
}

void loop() {
  // 1) 收雷达数据
  while (Serial2.available()) {
    uint8_t b = (uint8_t)Serial2.read();
    if (blen < sizeof(buf)) buf[blen++] = b;
    else { memmove(buf, buf+1, sizeof(buf)-1); buf[sizeof(buf)-1] = b; }
  }
  parseBuffer();

  // 2) 雷达在线判定：收到首帧后，超过 RADAR_TIMEOUT_MS 无新帧 = 雷达断线（拔线/断电）
  bool radarOnline = st.valid && (lastFrameMs > 0) &&
                     (millis() - lastFrameMs <= RADAR_TIMEOUT_MS);

  // 2.1) ★ 雷达在线状态一翻转就立即上报（不等心跳），让看板马上显示"雷达断线/恢复"
  static bool lastRadarOnline = true;
  static bool radarInit = false;
  if (!radarInit) { lastRadarOnline = radarOnline; radarInit = true; }
  if (radarOnline != lastRadarOnline) {
    lastRadarOnline = radarOnline;
    publishState(true);
  }

  // 2.2) ★ 兜底自愈：启动 5 秒后雷达仍无任何数据帧 → 可能卡在配置模式，重发退出命令
  static bool exitRetried = false;
  if (!exitRetried && millis() > 5000 && lastFrameMs == 0) {
    exitRetried = true;
    const uint8_t exitCmd[] = {0x02, 0x00};
    radarCmdAck(exitCmd, 2, "exit-retry");
  }

  // 3) 原始判定：雷达在线 + 有目标 + 存在有效距离(40~350cm) + 能量够
  //    ★ 盲区自反射（约 4cm 能量 69）由 pickValid() 的 MIN_DIST_CM 下限挡掉
  uint16_t dist; uint8_t energy;
  bool hasValid = pickValid(dist, energy);
  // ★ 数据新鲜度：雷达停发帧后 st 里的旧值必须作废，否则断线后的 3 秒超时窗口内
  //   会继续按陈旧数据累计有效时长，凑满 2 秒误判到车
  bool frameFresh = (lastFrameMs > 0) && (millis() - lastFrameMs <= FRAME_FRESH_MS);
  bool rawNow = radarOnline && frameFresh && (st.target != 0) && hasValid &&
                (energy >= MIN_ENERGY);

  // 3.1) 记录「最近一次有效目标」的时间 —— 离场只看它，不受单帧抖动影响
  if (rawNow) { lastValidMs = millis(); everValid = true; }
  uint32_t sinceValid = everValid ? (millis() - lastValidMs) : millis();

  // 3.2) 到车防抖：累计「真实有效帧」时长，凑满 ARRIVE_HOLD_SEC 才算到车
  //      · 粘滞(GLITCH_MS)只用于保持状态不中断，不计入累计 —— 防断线/抖动凑满 2 秒误判
  //      · 累计步长封顶 200ms —— 防 loop 阻塞(如重发配置命令)造成大步长误累计
  static uint32_t validAccum = 0;
  static uint32_t lastStepMs = 0;
  uint32_t dt = (lastStepMs == 0) ? 0 : (millis() - lastStepMs);
  if (dt > 200) dt = 0;
  lastStepMs = millis();

  bool rawHold = rawNow || (radarOnline && everValid &&
                            (millis() - lastValidMs <= GLITCH_MS));
  if (rawHold != lastRaw) { lastRaw = rawHold; validAccum = 0; }
  if (rawNow) validAccum += dt;                 // ★ 只累计真实有效目标

  // 3.3) 状态机
  if (!present && rawHold && validAccum >= (uint32_t)ARRIVE_HOLD_SEC * 1000UL) {
    present = true;
    presentSince = millis();
    Serial.printf("[STATE] 到车 DOCK=%d dist=%ucm energy=%u\n", DOCK_ID, dist, energy);
    publishState(true);
  }
  // 离场：距上次有效目标 ≥ 防抖时长（雷达断线时 1 秒快速离场）
  uint32_t leaveHold = radarOnline ? (uint32_t)LEAVE_HOLD_SEC * 1000UL : 1000UL;
  if (present && sinceValid >= leaveHold) {
    unsigned long dur = (millis() - presentSince) / 1000UL;
    present = false;
    Serial.printf("[STATE] 离场 DOCK=%d 停留 %lus%s\n", DOCK_ID, dur,
                  radarOnline ? "" : " (雷达断线)");
    publishState(true);
  }

  // 4) 网络维持
  ensureWifi();
  ensureMqtt();
  mqtt.loop();

  // 5) 心跳
  if (mqtt.connected() && millis() - lastPublish >= (uint32_t)HEARTBEAT_SEC * 1000UL)
    publishState(true);

  // 6) LED：有车常亮，无车慢闪
  static uint32_t lastBlink = 0;
  if (present) digitalWrite(LED_PIN, LOW);
  else if (millis() - lastBlink >= 1000) {
    lastBlink = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // 7) 每 5 秒一行状态
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 5000) {
    lastPrint = millis();
    Serial.printf("[STATE] DOCK=%d present=%s raw=%s radar=%s state=%s(%u) dist=%ucm energy=%u\n",
                  DOCK_ID, present ? "true" : "false", rawNow ? "1" : "0",
                  radarOnline ? "ON" : "OFF",
                  stateName(st.target), st.target, dist, energy);
  }

  delay(20);
}
