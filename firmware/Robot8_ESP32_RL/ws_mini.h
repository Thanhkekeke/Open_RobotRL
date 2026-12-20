#pragma once
// ws_mini.h — WebSocket server mini RFC6455 (0 thu vien ngoai: WiFiServer + mbedtls sha1/base64).
// - Non-blocking: khong co delay(); doc byte available(), ghi khi availableForWrite() du.
// - 1 client chinh dang dieu khien; ket noi moi chi thay the khi handshake HOP LE.
// - Text frame client->server (masked, payload < 256B), Ping(0x9)->Pong(0xA), Close(0x8).
// - sendText(): server->client, unmasked, nhanh (telemetry 15-20 Hz).
#include <Arduino.h>
#include <WiFi.h>
#include <mbedtls/sha1.h>
#include <mbedtls/base64.h>
#include <string.h>
#include <stdint.h>

namespace wsmini {

static const char WS_GUID[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
static const size_t WS_MAX_PAYLOAD = 256;   // byte (lenh ngan)

// Case-insensitive prefix compare (khong dung strncasecmp de portable host/ESP32).
static inline bool ciPrefix(const char *a, const char *b, size_t n) {
  for (size_t i = 0; i < n; i++) {
    char x = a[i], y = b[i];
    if (x >= 'A' && x <= 'Z') x = (char)(x - 'A' + 'a');
    if (y >= 'A' && y <= 'Z') y = (char)(y - 'A' + 'a');
    if (x != y) return false;
    if (x == 0) return true;
  }
  return true;
}

// RFC6455 Sec-WebSocket-Accept = base64(sha1(key + GUID))
static inline bool acceptKey(const char *key, char *out, size_t outsz) {
  char buf[160];
  size_t kl = strlen(key), gl = strlen(WS_GUID);
  if (kl == 0 || kl + gl + 1 > sizeof(buf)) return false;
  memcpy(buf, key, kl);
  memcpy(buf + kl, WS_GUID, gl);
  unsigned char digest[20];
  mbedtls_sha1_context ctx;
  mbedtls_sha1_init(&ctx);
  mbedtls_sha1_starts(&ctx);
  mbedtls_sha1_update(&ctx, (const unsigned char *)buf, kl + gl);
  mbedtls_sha1_finish(&ctx, digest);
  mbedtls_sha1_free(&ctx);
  unsigned char b64[40];
  size_t olen = 0;
  if (mbedtls_base64_encode(b64, sizeof(b64), &olen, digest, 20) != 0) return false;
  if (olen + 1 > outsz) return false;
  memcpy(out, b64, olen);
  out[olen] = 0;
  return true;
}

// Lay gia tri header (khong phan biet hoa thuong ten header) tu request HTTP.
static inline bool extractHeader(const char *req, const char *name, char *out, size_t outsz) {
  size_t nl = strlen(name);
  const char *p = req;
  while (p && *p) {
    const char *eol = strstr(p, "\r\n");
    if (!eol || eol == p) break;
    if (ciPrefix(p, name, nl) && p[nl] == ':') {
      const char *v = p + nl + 1;
      while (v < eol && (*v == ' ' || *v == '\t')) v++;
      size_t len = (size_t)(eol - v);
      if (len + 1 > outsz) return false;
      memcpy(out, v, len);
      out[len] = 0;
      return true;
    }
    p = eol + 2;
  }
  return false;
}

// Build server->client frame (unmasked). out can chua hs+len. Tra ve so byte, 0 neu loi.
static inline size_t buildFrame(uint8_t opcode, const uint8_t *payload, size_t len,
                                uint8_t *out, size_t outsz) {
  if (len > 0xFFFF) return 0;
  size_t hs = (len < 126) ? 2 : 4;
  if (outsz < hs + len) return 0;
  out[0] = (uint8_t)(0x80 | (opcode & 0x0F));
  if (len < 126) {
    out[1] = (uint8_t)len;
  } else {
    out[1] = 126;
    out[2] = (uint8_t)((len >> 8) & 0xFF);
    out[3] = (uint8_t)(len & 0xFF);
  }
  if (payload && len) memcpy(out + hs, payload, len);
  return hs + len;
}

// Parse 1 frame client->server (MASK bit bat buoc).
// Tra ve: >0 = so byte da tieu thu; 0 = chua du; -1 = loi protocol.
static inline int parseFrame(const uint8_t *buf, size_t n, uint8_t &opcode, bool &fin,
                             uint8_t *payload, size_t maxPayload, size_t &plen) {
  if (n < 2) return 0;
  fin = (buf[0] & 0x80) != 0;
  opcode = buf[0] & 0x0F;
  bool masked = (buf[1] & 0x80) != 0;
  uint64_t l7 = (uint64_t)(buf[1] & 0x7F);
  size_t pos = 2, len;
  if (l7 == 126) {
    if (n < 4) return 0;
    len = ((size_t)buf[2] << 8) | (size_t)buf[3];
    pos = 4;
  } else if (l7 == 127) {
    if (n < 10) return 0;
    len = 0;
    for (int i = 0; i < 8; i++) len = (len << 8) | (size_t)buf[2 + i];
    if (len > maxPayload) return -1;
    pos = 10;
  } else {
    len = (size_t)l7;
  }
  if (len > maxPayload) return -1;
  if (!masked) return -1;               // RFC6455: client MUST mask
  if (n < pos + 4) return 0;
  size_t total = pos + 4 + len;
  if (n < total) return 0;
  const uint8_t *m = buf + pos;
  const uint8_t *src = buf + pos + 4;
  for (size_t i = 0; i < len; i++) payload[i] = (uint8_t)(src[i] ^ m[i & 3]);
  plen = len;
  return (int)total;
}

}  // namespace wsmini

class WsMini {
 public:
  typedef void (*TextCb)(const char *msg, size_t len);

  explicit WsMini(uint16_t port = 81) : _srv(port) {}

  void setOnText(TextCb cb) { _onText = cb; }

  void begin() {
    _srv.begin();
    _srv.setNoDelay(true);
  }
  void end() {
    closeClient();
    if (_pend) { _pend.stop(); _pend = WiFiClient(); }
    _pendRxN = 0;
    _srv.end();
  }

  bool connected() { return _hs && _cl && _cl.connected(); }

  // ---------------- non-blocking service ----------------
  void poll() {
    // 1) nhan ket noi moi (chi giu 1 candidate dang bat tay)
    if (!_pend) {
      WiFiClient nc = _srv.accept();
      if (nc) {
        nc.setTimeout(1);      // 100% non-blocking: timeout doc = 1 ms
        _pend = nc;
        _pendRxN = 0;
        _pendT0 = millis();
      }
    }
    // 2) handshake candidate
    if (_pend) {
      if (!_pend.connected()) {
        _pend = WiFiClient();
        _pendRxN = 0;
      } else {
        while (_pend.available() > 0 && _pendRxN < sizeof(_pendRx) - 1) {
          int c = _pend.read();
          if (c < 0) break;
          _pendRx[_pendRxN++] = (char)c;
        }
        _pendRx[_pendRxN] = 0;
        if (strstr(_pendRx, "\r\n\r\n") != nullptr) {
          char key[96];
          char acc[48];
          bool ok = wsmini::extractHeader(_pendRx, "Sec-WebSocket-Key", key, sizeof(key)) &&
                    wsmini::acceptKey(key, acc, sizeof(acc));
          if (ok) {
            char resp[200];
            int rn = snprintf(resp, sizeof(resp),
                              "HTTP/1.1 101 Switching Protocols\r\n"
                              "Upgrade: websocket\r\n"
                              "Connection: Upgrade\r\n"
                              "Sec-WebSocket-Accept: %s\r\n\r\n", acc);
            if (rn > 0) {
              // NetworkClient::write dung MSG_DONTWAIT + select ngan -> khong block lau
              size_t w = _pend.write((const uint8_t *)resp, (size_t)rn);
              if (w == (size_t)rn) {
                // thay the client cu (dong gon)
                if (_cl) _cl.stop();
                _cl = _pend;
                _hs = true;
                _rxN = 0;
                _fragN = 0;
                _fragOp = 0;
                _pend = WiFiClient();
                _pendRxN = 0;
              }
            }
          } else {
            _pend.stop();
            _pend = WiFiClient();
            _pendRxN = 0;
          }
        } else if (millis() - _pendT0 > 3000) {
          _pend.stop();
          _pend = WiFiClient();
          _pendRxN = 0;
        }
      }
    }
    // 3) doc frame tu client chinh
    if (!_hs || !_cl) return;
    if (!_cl.connected()) {
      closeClient();
      return;
    }
    while (_cl.available() > 0 && _rxN < sizeof(_rx)) {
      int c = _cl.read();
      if (c < 0) break;
      _rx[_rxN++] = (uint8_t)c;
    }
    while (_rxN > 0) {
      uint8_t op = 0;
      bool fin = false;
      size_t plen = 0;
      int consumed = wsmini::parseFrame(_rx, _rxN, op, fin, _payload, sizeof(_payload), plen);
      if (consumed == 0) break;
      if (consumed < 0) {
        closeClient();
        return;
      }
      handleFrame(op, fin, plen);
      if (!_cl) {            // Close/loi protocol da dong client -> bo buffer rx
        _rxN = 0;
        break;
      }
      memmove(_rx, _rx + consumed, _rxN - (size_t)consumed);
      _rxN -= (size_t)consumed;
    }
  }

  // gui text frame (unmasked). write() dung MSG_DONTWAIT; frame ngan (~120B) khong block.
  bool sendText(const char *msg, size_t len) {
    if (!connected()) return false;
    uint8_t out[8 + 320];
    if (len > 320) return false;
    size_t n = wsmini::buildFrame(0x1, (const uint8_t *)msg, len, out, sizeof(out));
    if (n == 0) return false;
    size_t w = _cl.write(out, n);
    if (w != n) {          // ghi thieu -> dong client de khong hong stream frame
      closeClient();
      return false;
    }
    return true;
  }

 private:
  void _sendRaw(uint8_t opcode, const uint8_t *payload, size_t len) {
    if (!_cl || !_cl.connected()) return;
    uint8_t out[8 + 256];
    size_t n = wsmini::buildFrame(opcode, payload, len, out, sizeof(out));
    if (n == 0) return;
    size_t w = _cl.write(out, n);
    if (w != n) closeClient();
  }

  void handleFrame(uint8_t op, bool fin, size_t plen) {
    if (op == 0x8) {                       // Close
      _sendRaw(0x8, nullptr, 0);
      closeClient();
      return;
    }
    if (op == 0x9) {                       // Ping -> Pong (cung payload)
      _sendRaw(0xA, _payload, plen);
      return;
    }
    if (op == 0xA) return;                 // Pong -> bo qua
    if (op == 0x1) {                       // Text
      if (fin) {
        if (_onText) _onText((const char *)_payload, plen);
      } else {
        _fragOp = 0x1;
        _fragN = 0;
        appendFrag(plen);
      }
      return;
    }
    if (op == 0x0) {                       // Continuation
      if (_fragOp == 0x1) {
        appendFrag(plen);
        if (fin) {
          if (_onText) _onText((const char *)_frag, _fragN);
          _fragOp = 0;
          _fragN = 0;
        }
      }
      return;
    }
    // opcode khac: bo qua
  }

  void appendFrag(size_t plen) {
    if (plen == 0) return;
    if (_fragN + plen > sizeof(_frag)) {
      _fragOp = 0;
      _fragN = 0;
      return;
    }
    memcpy(_frag + _fragN, _payload, plen);
    _fragN += plen;
  }

  void closeClient() {
    if (_cl) _cl.stop();
    _cl = WiFiClient();
    _hs = false;
    _rxN = 0;
    _fragN = 0;
    _fragOp = 0;
  }

  WiFiServer _srv;
  WiFiClient _cl;                 // client chinh da handshake
  WiFiClient _pend;               // candidate dang bat tay
  bool _hs = false;
  bool _fragOp = 0;
  uint32_t _pendT0 = 0;
  uint32_t _lastRxMs = 0;
  uint8_t _rx[512];
  size_t _rxN = 0;
  uint8_t _payload[wsmini::WS_MAX_PAYLOAD];
  uint8_t _frag[wsmini::WS_MAX_PAYLOAD];
  size_t _fragN = 0;
  char _pendRx[768];
  size_t _pendRxN = 0;
  TextCb _onText = nullptr;
};
