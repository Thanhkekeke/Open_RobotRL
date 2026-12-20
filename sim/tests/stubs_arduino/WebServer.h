#pragma once
#include <functional>
#include "Arduino.h"
#include "WiFi.h"
#define HTTP_GET 1
#define HTTP_POST 2
class WebServer {
 public:
  WebServer(int=80) {}
  void on(const char*, int, std::function<void()>) {}
  void onNotFound(std::function<void()>) {}
  void send(int, const char*, const char*) {}
  void send_P(int, const char*, const char*, size_t) {}
  void sendHeader(const char*, const char*) {}
  void begin() {}
  void handleClient() {}
};
