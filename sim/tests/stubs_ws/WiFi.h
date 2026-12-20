#pragma once
// Host test mock WiFiClient/WiFiServer (buffer-based) cho ws_mini.h
#include "Arduino.h"

namespace wsmock {
struct Conn {
  std::string rx;   // client -> server
  std::string tx;   // server -> client
  bool open = true;
};
}

class WiFiClient {
 public:
  std::shared_ptr<wsmock::Conn> c;
  WiFiClient() {}
  explicit WiFiClient(std::shared_ptr<wsmock::Conn> x) : c(x) {}
  int available() { return (c && c->open) ? (int)c->rx.size() : 0; }
  int read() {
    if (!c || c->rx.empty()) return -1;
    int v = (unsigned char)c->rx[0];
    c->rx.erase(0, 1);
    return v;
  }
  int read(uint8_t *b, size_t n) {
    if (!c) return 0;
    size_t k = std::min<size_t>(n, c->rx.size());
    memcpy(b, c->rx.data(), k);
    c->rx.erase(0, k);
    return (int)k;
  }
  size_t write(const uint8_t *b, size_t n) {
    if (!c || !c->open) return 0;
    c->tx.append((const char *)b, n);
    return n;
  }
  size_t write(const char *b, size_t n) { return write((const uint8_t *)b, n); }
  int availableForWrite() { return 100000; }
  void setTimeout(uint32_t) {}
  uint8_t connected() { return (c && c->open) ? 1 : 0; }
  void stop() {
    if (c) c->open = false;
  }
  operator bool() const { return c && c->open; }
};

class WiFiServer {
 public:
  inline static std::vector<std::shared_ptr<wsmock::Conn>> queue;
  WiFiServer(uint16_t = 80) {}
  void begin() {}
  void begin(uint16_t) {}
  void setNoDelay(bool) {}
  WiFiClient accept() {
    if (queue.empty()) return WiFiClient();
    auto x = queue.front();
    queue.erase(queue.begin());
    return WiFiClient(x);
  }
  void end() {}
  void stop() {}
};

