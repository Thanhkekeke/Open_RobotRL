#pragma once
// Host test stub cho ws_mini.h (khong phu thuoc ESP32)
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
#include <memory>
inline uint32_t g_now_ms = 1000;
static inline uint32_t millis() { return g_now_ms; }
static inline uint32_t micros() { return g_now_ms * 1000; }
