/*
 * MiniMqtt.h —— 极简 MQTT 客户端（零依赖，只用 ESP32 自带 WiFiClient）
 * ====================================================================
 * 为什么不用 PubSubClient：那是个第三方库，Arduino IDE 要联网从 GitHub 装，
 * 国内经常装不上。这个头文件把用到的几个函数自己实现了，不用装任何库。
 *
 * 实现的功能（够本项目用）：
 *   - connect(clientId, willTopic, willPayload)  连接 + LWT 遗嘱
 *   - publish(topic, payload, retain)            发布（QoS0，支持 retain）
 *   - loop()                                     保活 PING
 *   - connected() / state()                      状态查询
 *
 * 兼容项目自带的 mini_broker.py（MQTT 3.1.1 子集）。
 */

#pragma once
#include <Arduino.h>
#include <WiFi.h>

class MiniMqtt {
 private:
  WiFiClient *_client;
  const char *_host;
  uint16_t    _port;
  bool        _connected;
  uint32_t    _lastPing;
  int         _lastState;

  // 剩余长度变长编码
  static size_t encodeLen(uint32_t n, uint8_t *out) {
    size_t p = 0;
    do {
      uint8_t b = n % 128;
      n /= 128;
      if (n) b |= 0x80;
      out[p++] = b;
    } while (n);
    return p;
  }

  // 写一个 UTF-8 字符串（2字节长度 + 内容）
  static void writeStr(uint8_t *buf, size_t &pos, const char *s) {
    size_t n = strlen(s);
    buf[pos++] = (n >> 8) & 0xFF;
    buf[pos++] = n & 0xFF;
    memcpy(buf + pos, s, n);
    pos += n;
  }

  // 读一个 MQTT 包，带超时，返回是否成功
  bool readPacket(uint8_t *buf, size_t maxLen, size_t *outLen, uint32_t timeout) {
    uint32_t t0 = millis();
    int b = -1;
    while (millis() - t0 < timeout) {
      if (_client->available()) { b = _client->read(); break; }
      delay(1);
    }
    if (b < 0) return false;
    buf[0] = (uint8_t)b;

    uint32_t remain = 0;
    uint8_t mult = 1;
    size_t pos = 1;
    while (true) {
      int c = -1;
      t0 = millis();
      while (millis() - t0 < timeout) {
        if (_client->available()) { c = _client->read(); break; }
        delay(1);
      }
      if (c < 0 || pos >= maxLen) return false;
      buf[pos++] = (uint8_t)c;
      remain += (uint32_t)(c & 0x7F) * mult;
      if (!(c & 0x80)) break;
      mult *= 128;
      if (mult > 128UL * 128UL * 128UL) return false;
    }
    if (pos + remain > maxLen) return false;

    size_t got = 0;
    while (got < remain) {
      t0 = millis();
      while (millis() - t0 < timeout && !_client->available()) delay(1);
      if (!_client->available()) return false;
      buf[pos + got++] = (uint8_t)_client->read();
    }
    *outLen = pos + got;
    return true;
  }

 public:
  MiniMqtt(WiFiClient &c)
      : _client(&c), _host(nullptr), _port(1883),
        _connected(false), _lastPing(0), _lastState(0) {}

  void setServer(const char *host, uint16_t port) {
    _host = host;
    _port = port;
  }

  // 连接。willTopic / willPayload 可传 NULL 表示不设遗嘱。
  bool connect(const char *clientId, const char *willTopic, const char *willPayload) {
    _connected = false;
    if (!_host) { _lastState = 1; return false; }
    if (!_client->connect(_host, _port)) { _lastState = 2; return false; }

    bool hasWill = (willTopic && willPayload);
    size_t cidLen = strlen(clientId);
    size_t wtLen  = hasWill ? strlen(willTopic)  : 0;
    size_t wmLen  = hasWill ? strlen(willPayload) : 0;

    uint8_t flags = 0x02;                       // clean session
    if (hasWill) flags |= 0x04 | 0x20;          // will flag + will retain

    size_t payloadLen = 2 + cidLen;
    if (hasWill) payloadLen += 2 + wtLen + 2 + wmLen;
    size_t remainLen = 10 + payloadLen;         // 6协议名 + 1级别 + 1标志 + 2保活 + payload

    uint8_t pkt[640];
    size_t pos = 0;
    pkt[pos++] = 0x10;                          // CONNECT
    pos += encodeLen(remainLen, pkt + pos);
    pkt[pos++] = 0x00; pkt[pos++] = 0x04;
    pkt[pos++] = 'M'; pkt[pos++] = 'Q';
    pkt[pos++] = 'T'; pkt[pos++] = 'T';
    pkt[pos++] = 0x04;                          // MQTT 3.1.1
    pkt[pos++] = flags;
    pkt[pos++] = 0x00; pkt[pos++] = 0x0F;       // keepalive 15s（掉电后 broker 20 多秒即可判掉线）
    writeStr(pkt, pos, clientId);
    if (hasWill) {
      writeStr(pkt, pos, willTopic);
      writeStr(pkt, pos, willPayload);
    }
    _client->write(pkt, pos);
    _client->flush();

    uint8_t resp[64];
    size_t rlen = 0;
    if (!readPacket(resp, sizeof(resp), &rlen, 4000)) {
      _lastState = 3; return false;
    }
    if (resp[0] != 0x20 || rlen < 4 || resp[3] != 0) {
      _lastState = 4; return false;
    }

    _connected = true;
    _lastPing = millis();
    _lastState = 0;
    return true;
  }

  bool connected() const {
    return _connected && _client && _client->connected();
  }

  int state() const { return _lastState; }

  bool publish(const char *topic, const char *payload, bool retain) {
    if (!connected()) return false;
    size_t tl = strlen(topic);
    size_t pl = strlen(payload);
    uint8_t pkt[640];
    size_t pos = 0;
    pkt[pos++] = retain ? 0x31 : 0x30;          // PUBLISH + retain
    pos += encodeLen(2 + tl + pl, pkt + pos);
    pkt[pos++] = (tl >> 8) & 0xFF;
    pkt[pos++] = tl & 0xFF;
    memcpy(pkt + pos, topic, tl);  pos += tl;
    memcpy(pkt + pos, payload, pl); pos += pl;
    _client->write(pkt, pos);
    _client->flush();
    return true;
  }

  void loop() {
    if (!connected()) return;
    // 丢弃服务器下发的数据（本项目没有订阅，只会收到 PINGRESP）
    while (_client->available()) { _client->read(); }
    if (millis() - _lastPing > 5000UL) {        // 5 秒一次 PING，配合 keepalive 15s
      uint8_t ping[2] = {0xC0, 0x00};
      _client->write(ping, 2);
      _client->flush();
      _lastPing = millis();
    }
  }
};
