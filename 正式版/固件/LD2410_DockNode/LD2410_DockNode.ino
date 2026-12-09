/*
 * LD2410_DockNode —— 智慧装卸垛口「车辆到离场」检测节点  [正式版 v1.1]
 * =========================================================
 * 硬件：ESP32 DevKit (CP2102) + HLK-LD2410C (UART 版)
 *
 * 接线（LD2410C → ESP32 DevKit）：
 *   雷达 VCC/V5 → 5V / VIN    （雷达必须 5V，别接 3V3）
 *   雷达 GND    → GND         （必须共地）
 *   雷达 TX     → GPIO16      （交叉）
 *   雷达 RX     → GPIO17      （交叉）
 *
 * 判定逻辑（正式版，与测试版的区别）：
 *   有车 = 雷达报告有目标(target!=0) 且 距离在 MAX_DIST_CM 内 且 能量>=MIN_ENERGY，
 *          持续 ARRIVE_HOLD_SEC 秒。
 *   离场 = 雷达报告无目标(target=0)，持续 LEAVE_HOLD_SEC 秒。
 *   ★ 距离是「上限」不是「卡死值」：LD2410C 最近只能测到约 30cm（物理盲区），
 *     所以 MAX_DIST_CM 必须 > 30，否则永远判不出有车。正式值 350cm 覆盖垛口范围。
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

const char* WIFI_SSID  = "1401";
const char* WIFI_PASS  = "87188376";
const char* MQTT_HOST  = "192.168.2.15";   // 运行 hub.py 的电脑 IP（局域网有线 IP）
const uint16_t MQTT_PORT = 1883;

/* 检测参数 —— 正式值（已按 LD2410C 物理特性校准，勿低于 30cm） */
#define MAX_DIST_CM      350     // 有效检测距离上限(cm)：超过判无车。必须 > 30（雷达盲区）
#define MIN_ENERGY        20     // 能量门限：低于此值视为噪声
#define ARRIVE_HOLD_SEC    2     // 连续「有目标」2 秒 → 判定到车（防抖）
#define LEAVE_HOLD_SEC    30     // 连续「无目标」30 秒 → 判定离场（防车停稳误判）
#define HEARTBEAT_SEC     30     // 心跳上报间隔(秒)
#define RADAR_TIMEOUT_MS  3000   // 雷达无数据超过 3 秒 → 视为雷达断线，立即离场（拔线/断电检测）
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
bool     lastRaw = false;
uint32_t rawSince = 0;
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

/* 供判定与上报共用的距离/能量取值：
   距离优先 detectDist（雷达综合检测距离），为 0 时回退 still/move；
   能量取 move/still 中较大者。*/
static void pick(uint16_t &dist, uint8_t &energy) {
  dist = st.detectDist;
  if (dist == 0) dist = (st.stillDist > 0) ? st.stillDist : st.moveDist;
  energy = (st.stillEnergy > st.moveEnergy) ? st.stillEnergy : st.moveEnergy;
}

/* ---------------- MQTT ---------------- */
void publishState(bool force) {
  if (!mqtt.connected()) return;
  if (!force && millis() - lastPublish < (uint32_t)HEARTBEAT_SEC * 1000UL) return;

  uint16_t dist; uint8_t energy; pick(dist, energy);
  unsigned long dur = present ? (millis() - presentSince) / 1000UL : 0;

  char payload[320];
  snprintf(payload, sizeof(payload),
           "{\"dock\":%d,\"present\":%s,\"state\":%u,"
           "\"move_dist\":%u,\"move_energy\":%u,"
           "\"still_dist\":%u,\"still_energy\":%u,"
           "\"dist_cm\":%u,\"detect_dist\":%u,\"energy\":%u,"
           "\"duration_s\":%lu,\"uptime_s\":%lu,\"radar_online\":%s}",
           DOCK_ID, present ? "true" : "false", st.target,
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
  Serial.println("=== LD2410_DockNode 正式版 v1.1 ===");
  Serial.printf("DOCK_ID=%d  MAX_DIST_CM=%d  MIN_ENERGY=%d  "
                "ARRIVE_HOLD=%ds  LEAVE_HOLD=%ds\n",
                DOCK_ID, MAX_DIST_CM, MIN_ENERGY, ARRIVE_HOLD_SEC, LEAVE_HOLD_SEC);

  Serial2.begin(256000, SERIAL_8N1, 16, 17);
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

  // 3) 原始判定：雷达在线 + 有目标 + 距离在范围 + 能量够
  uint16_t dist; uint8_t energy; pick(dist, energy);
  bool rawNow = radarOnline && (st.target != 0) && (dist > 0) &&
                (dist <= MAX_DIST_CM) && (energy >= MIN_ENERGY);

  if (rawNow != lastRaw) { lastRaw = rawNow; rawSince = millis(); }
  uint32_t settle = millis() - rawSince;

  // 3) 防抖状态机
  if (!present && rawNow && settle >= (uint32_t)ARRIVE_HOLD_SEC * 1000UL) {
    present = true;
    presentSince = millis();
    Serial.printf("[STATE] 到车 DOCK=%d dist=%ucm energy=%u\n", DOCK_ID, dist, energy);
    publishState(true);
  }
  // 雷达断线时快速离场（1秒），正常无目标走防抖（LEAVE_HOLD_SEC）
  uint32_t leaveHold = radarOnline ? (uint32_t)LEAVE_HOLD_SEC * 1000UL : 1000UL;
  if (present && !rawNow && settle >= leaveHold) {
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
