/*
 * LD2410_DockNode —— 智慧装卸垛口「车辆到离场」检测节点
 * =========================================================
 * 当前版本：见下方 FIRMWARE_VERSION 宏（唯一版本号来源，勿在本注释里另写版本）
 * 历史版本：v1.0 首版 / v1.1 断线检测 / v1.2 门限自动下发 / v1.3 盲区过滤+防抖加固
 *           / v1.4 雷达配置协议按官方手册彻底重写（v1.2/v1.3 的命令字是错的）
 *           / v1.5 有效目标的能量改为与选中的距离字段配对（不再取两者最大值）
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
 *   1. 配置协议修正（★后来证明仍是错的，见 v1.4）：当时以为命令字是单字节 0x01/0x10/0x11。
 *   2. 新增 MIN_DIST_CM 盲区过滤：雷达会"看见"自己（约 4cm 处，能量 69 级别的
 *      自反射噪声）。没有下限过滤时，垛口明明没车也会被判"有车"。
 *   3. pickValid() 逐候选挑选有效距离：detect/still/move 三个字段里只要有一个
 *      落在有效区间就采用——避免真目标被占据 detectDist 的自噪声顶掉。
 *   4. 防抖抗抖动：离场改为「距上次有效目标多久」（单帧抖动不再重置计时）；
 *      到车按「真实有效帧累计时长」判定，GLITCH_MS 粘滞只保持状态、不计入累计
 *      （否则 1.4 秒有效 + 1 秒粘滞会凑满 2 秒误判到车）。
 *   5. 兜底自愈：进入配置失败重试一次；启动 5 秒仍无数据帧则重发结束配置命令。
 *
 * v1.4 关键修复 —— 雷达门限配置终于能真正下发（实机 [RADAR-CFG] 全 FAIL 的根因）：
 *   查官方《LD2410C 串口通信协议 V1.09》确认：命令字是「2 字节小端」，v1.2/v1.3 用的
 *   单字节 0x01 / 0x10 / 0x11 在协议里根本不存在 → 雷达不认 → 不回 ACK → 全 FAIL。
 *   1. 使能配置 0x00FF（命令值 0x0001）；结束配置 0x00FE；距离门灵敏度 0x0064；
 *      读取参数 0x0061（配置后读回校验）。
 *   2. 0x0064 一次设置「所有距离门」（距离门值 0xFFFF），命令值 = 距离门字 0x0000
 *      + 距离门值(4) + 运动灵敏度字 0x0001 + 值(4) + 静止灵敏度字 0x0002 + 值(4)。
 *   3. ACK 校验重写：ACK 命令字 = 发送命令字 | 0x0100，返回值前 2 字节是状态(0 成功)。
 *   4. 配置后用 0x0061 读回 0~8 门运动/静止灵敏度并打印、比对；不一致会明确告警。
 *   5. 配置失败会在 loop 中最多重试 2 次（间隔 30 秒）；失败时打印收到的原始字节。
 *   ★ 门限没下发成功时，雷达仍用出厂门限，静止目标会被它自己滤掉 → 60 秒后误判离场。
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
#define FIRMWARE_VERSION  "1.5.0"      // 固件版本号（字符串，必须带引号）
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
bool     everFrame = false;     // 是否收到过真实数据帧（配置后会重置 lastFrameMs，不能用它判断）

char topicData[48];
char topicStatus[48];

static const char *stateName(uint8_t s) {
  switch (s) {
    case 0: return "none"; case 1: return "moving";
    case 2: return "still"; case 3: return "both";
    default: return "?";
  }
}

/* ---------------- 雷达帧解析 ----------------
   官方《LD2410C 串口通信协议 V1.09》2.3.1 / 2.3.2：
     帧内数据 = 数据类型(1) + 头部 0xAA + 目标数据(9) + 尾部 0x55 0x00
     数据类型：0x02 = 目标基本信息；0x01 = 工程模式（基本数据仍在最前面，后面追加各门能量）
     目标数据（表13）= 目标状态(1) + 运动距离(2,小端) + 运动能量(1)
                      + 静止距离(2,小端) + 静止能量(1) + 探测距离(2,小端)
   官方示例：02 AA | 02 51 00 00 00 00 3B 00 00 | 55 00
             → 状态=02(静止) 运动距离=81cm 运动能量=0 静止距离=0 静止能量=59 探测距离=0 */
void handleFrame(const uint8_t *p, uint16_t n) {
  // ★ 只认官方格式：数据类型 0x01/0x02 + 头部 0xAA
  //   v1.3 之前还有个「p[0]==0xAA 就 q=p+2」的兼容分支，会造成字段错位，已删除
  if (n < 11) return;
  if (!((p[0] == 0x02 || p[0] == 0x01) && p[1] == 0xAA)) return;
  const uint8_t *q = p + 2;

  st.target      = q[0];
  st.moveDist    = (uint16_t)q[1] | ((uint16_t)q[2] << 8);
  st.moveEnergy  = q[3];
  st.stillDist   = (uint16_t)q[4] | ((uint16_t)q[5] << 8);
  st.stillEnergy = q[6];
  st.detectDist  = (uint16_t)q[7] | ((uint16_t)q[8] << 8);
  st.valid = true;
  lastFrameMs = millis();       // 收到有效帧，刷新雷达在线时间
  everFrame = true;             // 记录"确实收到过真实数据帧"（区别于配置后重置的时间戳）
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

/* 取"有效目标"的距离与能量（v1.5）：
   雷达一帧里有三个距离：detectDist（综合）、stillDist（静态）、moveDist（运动）。
   盲区自反射（约 4cm）常占据 detectDist，而真目标在 still/move 里。
   ★ 必须逐个挑「落在 [MIN_DIST_CM, MAX_DIST_CM] 内」的候选，
     而不是只取 detectDist 再判断——否则真目标会被自噪声顶掉。
   ★ 能量必须和被选中的那个距离配对（运动距离配运动能量，静止距离配静止能量）。
     v1.4 及之前取 move/still 两者中较大者：静止距离有效但能量只有 5、运动能量却有
     80 时，会被错判成有效目标。探测距离没有自己的能量，配两者中较大者。
   返回 true = 存在有效距离；返回 false 时 dist 仍给出最近候选，仅供打印/上报。 */
static bool pickValid(uint16_t &dist, uint8_t &energy) {
  const uint16_t cand[3] = { st.detectDist, st.stillDist, st.moveDist };
  const uint8_t  candE[3] = {
    (st.stillEnergy > st.moveEnergy) ? st.stillEnergy : st.moveEnergy,
    st.stillEnergy, st.moveEnergy };
  for (uint8_t i = 0; i < 3; i++) {
    if (cand[i] >= MIN_DIST_CM && cand[i] <= MAX_DIST_CM) {
      dist = cand[i];
      energy = candE[i];
      return true;
    }
  }
  dist = cand[0];
  energy = candE[0];
  if (dist == 0) dist = (cand[1] > 0) ? cand[1] : cand[2];
  return false;
}

static bool radarCfgOk = false;   // 门限配置是否成功（失败时 loop 里会有限次重试）

/* ---------------- v1.4 雷达门限自动配置（官方 LD2410C 协议 V1.09） ----------------
   ★ v1.2 / v1.3 配置全 FAIL 的根因：命令字写错了。
     LD2410C 的命令字是「2 字节小端」，不是单字节。v1.3 用的 0x01 / 0x10 / 0x11 在官方
     协议里根本不存在（0x01 也不是"进入配置模式"）→ 雷达收到不认识的帧 → 不回 ACK → 全 FAIL。

   帧格式（官方 2.1.2）：
     发送：FD FC FB FA + 帧内数据长度(2字节小端，含命令字) + 命令字(2字节小端) + 命令值 + 04 03 02 01
     ACK ：FD FC FB FA + 长度(2字节小端) + ACK命令字(2字节) + 返回值 + 04 03 02 01
           ★ ACK 命令字 = 发送命令字 | 0x0100；返回值前 2 字节 = ACK 状态（0 成功 / 1 失败）

   用到的命令（官方 2.2.1 / 2.2.7 / 2.2.4 / 2.2.2）：
     0x00FF 使能配置   命令值 0x0001
            FD FC FB FA 04 00 FF 00 01 00 04 03 02 01
     0x0064 距离门灵敏度 命令值 = 距离门字(2) + 距离门值(4) + 运动灵敏度字(2) + 运动灵敏度值(4)
            + 静止灵敏度字(2) + 静止灵敏度值(4)
            参数字：距离门 0x0000 / 运动灵敏度 0x0001 / 静止灵敏度 0x0002
            距离门值 = 0xFFFF 表示「所有距离门同时设置」
     0x0061 读取参数   配置后读回校验用
     0x00FE 结束配置   无命令值，雷达恢复工作模式（配置值掉电不丢失） */

/* 发命令并等 ACK。
   cmdWord        : 发送命令字（如 0x00FF）
   val / valLen   : 命令值（可为 NULL / 0）
   name           : 日志名
   ackBuf / ackLen: 收到完整 ACK 后，把「返回值」部分（状态之后）拷出来，可为 NULL */
static bool radarCmdAck(uint16_t cmdWord, const uint8_t *val, uint16_t valLen,
                        const char *name, uint8_t *ackBuf = nullptr, uint16_t *ackLen = nullptr) {
  uint8_t  f[40];
  uint16_t dlen = 2 + valLen;                       // 帧内数据长度 = 命令字(2) + 命令值
  f[0] = 0xFD; f[1] = 0xFC; f[2] = 0xFB; f[3] = 0xFA;
  f[4] = (uint8_t)(dlen & 0xFF); f[5] = (uint8_t)(dlen >> 8);
  f[6] = (uint8_t)(cmdWord & 0xFF); f[7] = (uint8_t)(cmdWord >> 8);
  if (valLen) memcpy(f + 8, val, valLen);
  uint16_t tail = 8 + valLen;
  f[tail] = 0x04; f[tail+1] = 0x03; f[tail+2] = 0x02; f[tail+3] = 0x01;

  while (Serial2.available()) Serial2.read();       // 冲掉残留字节（周期数据帧片段）
  Serial2.write(f, tail + 4);

  const uint16_t expectAck = cmdWord | 0x0100;      // ★ ACK 命令字 = 发送命令字 | 0x0100
  uint8_t  r[96];
  size_t   rn = 0;
  uint32_t t0 = millis();
  bool     ok = false;
  uint16_t gotCmd = 0, gotStatus = 0xFFFF;

  while (millis() - t0 < 400) {                     // ACK 通常 10ms 内返回，400ms 兜底
    while (Serial2.available() && rn < sizeof(r)) r[rn++] = Serial2.read();
    for (size_t i = 0; i + 10 <= rn; i++) {
      if (r[i] != 0xFD || r[i+1] != 0xFC || r[i+2] != 0xFB || r[i+3] != 0xFA) continue;
      uint16_t alen = (uint16_t)r[i+4] | ((uint16_t)r[i+5] << 8);
      if (alen < 4 || alen > 64) continue;          // 至少 命令字(2) + 状态(2)
      size_t tl = i + 6 + alen;
      if (tl + 4 > rn) continue;                    // 帧未收全
      if (r[tl] != 0x04 || r[tl+1] != 0x03 || r[tl+2] != 0x02 || r[tl+3] != 0x01) continue;
      gotCmd    = (uint16_t)r[i+6] | ((uint16_t)r[i+7] << 8);
      gotStatus = (uint16_t)r[i+8] | ((uint16_t)r[i+9] << 8);
      if (gotCmd != expectAck) continue;            // 不是本命令的 ACK，继续找
      ok = (gotStatus == 0);
      if (ok && ackBuf && ackLen) {                 // 返回值 = 状态之后的字节
        uint16_t vlen = alen - 4;
        if (vlen > 48) vlen = 48;
        memcpy(ackBuf, r + i + 10, vlen);
        *ackLen = vlen;
      }
      break;
    }
    if (ok || gotCmd == expectAck) break;
    delay(5);
  }

  if (ok) {
    Serial.printf("[RADAR-CFG] %-14s OK\n", name);
  } else if (gotCmd == expectAck) {
    Serial.printf("[RADAR-CFG] %-14s FAIL (雷达应答状态=%u，命令被拒绝)\n", name, gotStatus);
  } else {
    Serial.printf("[RADAR-CFG] %-14s FAIL (无应答，收到 %u 字节)\n", name, (unsigned)rn);
    if (rn) {                                       // 打印原始字节，方便下次定位
      Serial.print("[RADAR-CFG]   rx=");
      for (size_t k = 0; k < rn && k < 24; k++) Serial.printf("%02X ", r[k]);
      Serial.println();
    }
  }
  return ok;
}

/* 配置全部门限并读回校验（v1.4 官方协议）。返回是否全部成功。
   ★ 这是内部实现，外层请调用 configureRadarSensitivity()（它负责配置前后的状态清理）。 */
static bool configureRadarInner() {
  delay(300);                                       // 雷达上电稳定
  while (Serial2.available()) Serial2.read();

  // 1) 使能配置模式：命令字 0x00FF，命令值 0x0001
  const uint8_t enableVal[] = {0x01, 0x00};
  bool ok = radarCmdAck(0x00FF, enableVal, 2, "enable-cfg");
  if (!ok) {                                        // 雷达上电慢时首次可能失败，500ms 后重试一次
    delay(500);
    ok = radarCmdAck(0x00FF, enableVal, 2, "enable-retry");
  }
  if (!ok) {
    Serial.println("[RADAR-CFG] 进不了配置模式 → 保持出厂门限（静止目标可能被雷达自身滤掉）");
    return false;
  }

  // 2) 一次性设置所有距离门：运动 + 静止灵敏度 = SENS_ALL_GATES
  //    命令值 = 距离门字 0x0000 + 距离门值 0x0000FFFF（所有门）
  //           + 运动灵敏度字 0x0001 + 值(4字节小端) + 静止灵敏度字 0x0002 + 值(4字节小端)
  uint8_t sensVal[18];
  sensVal[0]  = 0x00; sensVal[1]  = 0x00;           // 距离门字 0x0000
  sensVal[2]  = 0xFF; sensVal[3]  = 0xFF;           // 距离门值低 2 字节 = 0xFFFF（所有门）
  sensVal[4]  = 0x00; sensVal[5]  = 0x00;           // 距离门值高 2 字节
  sensVal[6]  = 0x01; sensVal[7]  = 0x00;           // 运动灵敏度字 0x0001
  sensVal[8]  = (uint8_t)(SENS_ALL_GATES & 0xFF);
  sensVal[9]  = (uint8_t)(SENS_ALL_GATES >> 8);
  sensVal[10] = 0x00; sensVal[11] = 0x00;
  sensVal[12] = 0x02; sensVal[13] = 0x00;           // 静止灵敏度字 0x0002
  sensVal[14] = (uint8_t)(SENS_ALL_GATES & 0xFF);
  sensVal[15] = (uint8_t)(SENS_ALL_GATES >> 8);
  sensVal[16] = 0x00; sensVal[17] = 0x00;
  bool okSet = radarCmdAck(0x0064, sensVal, 18, "sens-set");

  // 3) 读回校验：0x0061 读取参数
  //    返回值 = 头 0xAA + 最大距离门 N + 配置最大运动门 + 配置最大静止门
  //           + 0~N 运动灵敏度 + 0~N 静止灵敏度 + 无人持续时间(2字节)
  uint8_t  rb[48]; uint16_t rlen = 0;
  bool okRead = radarCmdAck(0x0061, nullptr, 0, "read-back", rb, &rlen);
  bool match = false;
  if (okRead && rlen >= 22) {
    Serial.printf("[RADAR-CFG] 读回: 最大门=%u 配置运动门=%u 配置静止门=%u\n", rb[1], rb[2], rb[3]);
    Serial.print("[RADAR-CFG] 运动灵敏度:");
    for (uint8_t g = 0; g <= 8 && (uint16_t)(4 + g) < rlen; g++) Serial.printf(" %u", rb[4 + g]);
    Serial.print("\n[RADAR-CFG] 静止灵敏度:");
    for (uint8_t g = 0; g <= 8 && (uint16_t)(13 + g) < rlen; g++) Serial.printf(" %u", rb[13 + g]);
    Serial.println();
    // 门 0/门 1 的静止灵敏度出厂不可设置，校验时跳过
    match = true;
    for (uint8_t g = 0; g <= 8; g++) {
      if ((uint16_t)(4 + g) < rlen && rb[4 + g] != SENS_ALL_GATES) match = false;
      if (g >= 2 && (uint16_t)(13 + g) < rlen && rb[13 + g] != SENS_ALL_GATES) match = false;
    }
  }

  // 4) 结束配置：命令字 0x00FE（配置值掉电不丢失）
  bool okExit = radarCmdAck(0x00FE, nullptr, 0, "end-cfg");

  if (okSet && match) {
    Serial.printf("[RADAR-CFG] 门限=%u/全部门(运动+静止) 配置成功，读回校验一致\n", SENS_ALL_GATES);
  } else if (okSet) {
    Serial.printf("[RADAR-CFG] 门限=%u 下发成功，但读回校验不一致（见上方读回值）\n", SENS_ALL_GATES);
  } else {
    Serial.printf("[RADAR-CFG] 门限=%u 配置失败（仍用出厂门限，静止目标可能被滤掉）\n", SENS_ALL_GATES);
  }
  return okSet && okExit;
}

/* 对外入口：配置前清空解析缓冲，配置后修复时间戳与旧数据，避免误判。
   ★ 为什么必须包一层：配置是阻塞调用，最坏耗时约 2.8 秒（4 次 ACK 超时 + 2 次延时），
     而 RADAR_TIMEOUT_MS 只有 3 秒。若不处理：
       1) 配置结束后 lastFrameMs 仍是几秒前的值 → 立刻误判「雷达断线」→ 1 秒快速离场；
       2) 解析缓冲里配置前的残留帧会被当成新帧 → 旧数据参与判定。
     因此配置后：清空缓冲与硬件 FIFO、丢弃旧目标数据、给 3 秒宽限再重新计超时。 */
static bool configureRadarSensitivity() {
  blen = 0;                                         // 清空解析缓冲（配置前残留帧作废）
  bool ok = configureRadarInner();

  while (Serial2.available()) Serial2.read();       // 冲掉硬件 FIFO 里的残留字节
  blen = 0;
  st.target = 0;                                    // 旧目标数据作废，等下一帧真实数据
  st.moveDist = 0; st.stillDist = 0; st.detectDist = 0;
  st.moveEnergy = 0; st.stillEnergy = 0;
  lastFrameMs = millis();                           // 给予 RADAR_TIMEOUT_MS 的宽限，避免误判断线
  return ok;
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
  radarCfgOk = configureRadarSensitivity();   // v1.4: 官方协议一次性下发全部门限 + 读回校验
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

  // 2.2) ★ 兜底自愈：启动 5 秒后仍没收到任何真实数据帧 → 可能卡在配置模式，重发结束配置命令
  //      ★ 必须用 everFrame 判断：配置结束后 lastFrameMs 会被重置为当前时间，不能代表"收到过帧"
  static bool exitRetried = false;
  if (!exitRetried && millis() > 5000 && !everFrame) {
    exitRetried = true;
    radarCmdAck(0x00FE, nullptr, 0, "end-retry");   // v1.4 官方结束配置命令
  }

  // 2.3) ★ 配置失败自愈：门限没下发成功会让静止目标被雷达自身滤掉 → 最多再试 2 次，间隔 30 秒
  static uint8_t  cfgRetry  = 0;
  static uint32_t lastCfgMs = millis();
  if (!radarCfgOk && cfgRetry < 2 && everFrame && millis() - lastCfgMs > 30000) {
    cfgRetry++; lastCfgMs = millis();
    Serial.printf("[RADAR-CFG] 第 %u 次重试配置...\n", cfgRetry);
    radarCfgOk = configureRadarSensitivity();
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
    Serial.printf("[STATE] DOCK=%d present=%s raw=%s radar=%s state=%s(%u) dist=%ucm%s energy=%u\n",
                  DOCK_ID, present ? "true" : "false", rawNow ? "1" : "0",
                  radarOnline ? "ON" : "OFF",
                  stateName(st.target), st.target, dist,
                  hasValid ? "" : "(无效:不在40~350cm)", energy);
  }

  delay(20);
}
