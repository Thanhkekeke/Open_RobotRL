// test_ws_mini.cpp — unit test encode/decode frame RFC6455 cua ws_mini.h (host, zig c++)
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "Arduino.h"
#include "WiFi.h"
#include "ws_mini.h"

static int g_fail = 0;
#define CHECK(cond, msg)                                         \
  do {                                                           \
    if (!(cond)) { printf("[FAIL] %s\n", msg); g_fail++; }       \
    else { printf("[ok]   %s\n", msg); }                         \
  } while (0)

static std::string g_last;
static int g_count = 0;
static void onText(const char *m, size_t n) {
  g_last.assign(m, n);
  g_count++;
}

static std::string maskedFrame(uint8_t opcode, const std::string &payload, bool fin = true) {
  std::string f;
  f.push_back((char)((fin ? 0x80 : 0x00) | (opcode & 0x0F)));
  size_t len = payload.size();
  if (len < 126) {
    f.push_back((char)(0x80 | len));
  } else {
    f.push_back((char)(0x80 | 126));
    f.push_back((char)((len >> 8) & 0xFF));
    f.push_back((char)(len & 0xFF));
  }
  const uint8_t mask[4] = {0x37, 0xFA, 0x21, 0x3D};
  f.append((const char *)mask, 4);
  for (size_t i = 0; i < len; i++) f.push_back((char)((uint8_t)payload[i] ^ mask[i & 3]));
  return f;
}

static std::string handshake(const char *key) {
  return std::string("GET / HTTP/1.1\r\nHost: 192.168.4.1:80\r\nUpgrade: websocket\r\n"
                     "Connection: Upgrade\r\nSec-WebSocket-Key: ") +
         key + "\r\nSec-WebSocket-Version: 13\r\n\r\n";
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  printf("start\n");
  // ---- 1) SHA1 + base64 sanity ----
  {
    mbedtls_sha1_context c;
    unsigned char out[20];
    char hex[41];
    mbedtls_sha1_init(&c);
    mbedtls_sha1_starts(&c);
    mbedtls_sha1_update(&c, (const unsigned char *)"abc", 3);
    mbedtls_sha1_finish(&c, out);
    for (int i = 0; i < 20; i++) sprintf(hex + 2 * i, "%02x", out[i]);
    CHECK(std::string(hex) == "a9993e364706816aba3e25717850c26c9cd0d89d", "SHA1('abc') = a9993e36... (dung de tinh accept)");
  }
  // ---- 2) acceptKey RFC6455 ----
  {
    char acc[48];
    bool ok = wsmini::acceptKey("dGhlIHNhbXBsZSBub25jZQ==", acc, sizeof(acc));
    CHECK(ok && std::string(acc) == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=", "acceptKey RFC6455: dGhl... -> s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
  }
  // ---- 3) buildFrame (server->client, unmasked) ----
  {
    uint8_t out[200];
    size_t n = wsmini::buildFrame(0x1, (const uint8_t *)"hello", 5, out, sizeof(out));
    CHECK(n == 7 && out[0] == 0x81 && out[1] == 5 && memcmp(out + 2, "hello", 5) == 0, "buildFrame text 'hello' = 81 05 ...");
    uint8_t small[16];
    n = wsmini::buildFrame(0x1, (const uint8_t *)"hello", 5, small, sizeof(small));
    CHECK(n == 7, "buildFrame fits 16B buffer");
    std::vector<uint8_t> big(130, 'x');
    n = wsmini::buildFrame(0x1, big.data(), big.size(), out, sizeof(out));
    CHECK(n == 134 && out[0] == 0x81 && out[1] == 126 && out[2] == 0 && out[3] == 130, "buildFrame 130B -> 126 + 16-bit len");
    n = wsmini::buildFrame(0x9, (const uint8_t *)"hi", 2, out, sizeof(out));
    CHECK(n == 4 && out[0] == 0x89 && out[1] == 2 && out[2] == 'h' && out[3] == 'i', "buildFrame ping (0x9)");
  }
  // ---- 4) parseFrame (client->server, masked) ----
  {
    uint8_t pl[300];
    size_t plen = 999;
    uint8_t op = 0;
    bool fin = false;
    std::string f = maskedFrame(0x1, "ARM");
    int c = wsmini::parseFrame((const uint8_t *)f.data(), f.size(), op, fin, pl, sizeof(pl), plen);
    CHECK(c == (int)f.size() && op == 1 && fin && plen == 3 && memcmp(pl, "ARM", 3) == 0, "parseFrame masked text 'ARM'");
    // incomplete -> 0
    c = wsmini::parseFrame((const uint8_t *)f.data(), f.size() - 1, op, fin, pl, sizeof(pl), plen);
    CHECK(c == 0, "parseFrame incomplete -> 0");
    // unmasked -> error (-1)
    {
      uint8_t raw[8] = {0x81, 0x03, 'A', 'R', 'M', 0, 0, 0};
      c = wsmini::parseFrame(raw, 5, op, fin, pl, sizeof(pl), plen);
      CHECK(c == -1, "parseFrame unmasked client frame -> -1 (protocol error)");
    }
    // oversized -> error
    {
      std::string f2 = maskedFrame(0x1, std::string(300, 'x'));
      c = wsmini::parseFrame((const uint8_t *)f2.data(), f2.size(), op, fin, pl, 256, plen);
      CHECK(c == -1, "parseFrame payload > max (256) -> -1");
    }
    // ping payload
    {
      std::string f3 = maskedFrame(0x9, "hi");
      c = wsmini::parseFrame((const uint8_t *)f3.data(), f3.size(), op, fin, pl, sizeof(pl), plen);
      CHECK(c == (int)f3.size() && op == 9 && plen == 2 && memcmp(pl, "hi", 2) == 0, "parseFrame ping 'hi'");
    }
    // multi-packet: 2 frames trong 1 chunk
    {
      std::string f4 = maskedFrame(0x1, "ARM") + maskedFrame(0x1, "STOP");
      int c1 = wsmini::parseFrame((const uint8_t *)f4.data(), f4.size(), op, fin, pl, sizeof(pl), plen);
      int c2 = wsmini::parseFrame((const uint8_t *)f4.data() + c1, f4.size() - c1, op, fin, pl, sizeof(pl), plen);
      CHECK(c1 == 9 && c2 == 10 && plen == 4 && memcmp(pl, "STOP", 4) == 0, "parseFrame multi-packet (2 frames 1 chunk)");
    }
  }
  // ---- 5) WsMini whole flow ----
  WiFiServer::queue.clear();
  auto A = std::make_shared<wsmock::Conn>();
  A->rx = handshake("dGhlIHNhbXBsZSBub25jZQ==");
  WiFiServer::queue.push_back(A);
  WsMini ws;
  ws.setOnText(onText);
  ws.begin();
  ws.poll();
  CHECK(ws.connected(), "WsMini: nhan ket noi + handshake hop le -> connected");
  CHECK(A->tx.find("HTTP/1.1 101 Switching Protocols") != std::string::npos, "WsMini: gui 101 Switching Protocols");
  CHECK(A->tx.find("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos, "WsMini: header Accept dung RFC");
  // masked text C packet
  g_count = 0;
  A->rx = maskedFrame(0x1, "C,0.10,0.00,0.50,0.0,0");
  ws.poll();
  CHECK(g_count == 1 && g_last == "C,0.10,0.00,0.50,0.0,0", "WsMini: text frame (masked) -> onText dung");
  // ping -> pong
  size_t tx0 = A->tx.size();
  A->rx = maskedFrame(0x9, "hi");
  ws.poll();
  std::string add = A->tx.substr(tx0);
  CHECK(add.size() == 4 && (uint8_t)add[0] == 0x8A && (uint8_t)add[1] == 2 && add.substr(2) == "hi",
        "WsMini: Ping 0x9 -> Pong 0xA cung payload (unmasked)");
  // multi-packet chunk
  g_count = 0;
  g_last = "";
  A->rx = maskedFrame(0x1, "ARM") + maskedFrame(0x1, "STOP");
  ws.poll();
  CHECK(g_count == 2 && g_last == "STOP", "WsMini: 2 frame trong 1 chunk -> 2 message");
  // sendText server->client
  tx0 = A->tx.size();
  ws.sendText("T,0,1.0", 7);
  add = A->tx.substr(tx0);
  CHECK(add.size() == 9 && (uint8_t)add[0] == 0x81 && (uint8_t)add[1] == 7 && add.substr(2) == "T,0,1.0",
        "WsMini::sendText -> frame 81 07 (unmasked)");
  // partial frame -> waits, byte cuoi hoan tat
  std::string f1 = maskedFrame(0x1, "ARM");
  g_count = 0;
  A->rx = f1.substr(0, f1.size() - 1);
  ws.poll();
  CHECK(g_count == 0, "WsMini: frame thieu 1 byte -> chua ban message");
  A->rx = f1.substr(f1.size() - 1);
  ws.poll();
  CHECK(g_count == 1 && g_last == "ARM", "WsMini: byte cuoi -> hoan tat message");
  // new valid handshake closes old client
  auto B = std::make_shared<wsmock::Conn>();
  B->rx = handshake("dGhlIHNhbXBsZSBub25jZQ==");
  WiFiServer::queue.push_back(B);
  ws.poll();
  CHECK(ws.connected() && !A->open && B->open, "WsMini: handshake moi hop le -> dong gon client cu, thay bang client moi");
  // close frame
  tx0 = B->tx.size();
  B->rx = maskedFrame(0x8, "");
  ws.poll();
  add = B->tx.substr(tx0);
  CHECK(add.size() == 2 && (uint8_t)add[0] == 0x88, "WsMini: Close 0x8 -> tra Close 0x8");
  CHECK(!ws.connected() && !B->open, "WsMini: Close -> ngat ket noi");
  // oversized payload -> protocol error -> close
  auto C = std::make_shared<wsmock::Conn>();
  C->rx = handshake("dGhlIHNhbXBsZSBub25jZQ==");
  WiFiServer::queue.push_back(C);
  ws.poll();
  CHECK(ws.connected() && C->open, "WsMini: client C connected");
  C->rx = maskedFrame(0x1, std::string(300, 'x'));
  ws.poll();
  CHECK(!ws.connected() && !C->open, "WsMini: payload > 256 -> loi protocol -> ngat");
  printf("RESULT: %s (%d fail)\n", g_fail ? "FAIL" : "PASS", g_fail);
  return g_fail ? 1 : 0;
}
