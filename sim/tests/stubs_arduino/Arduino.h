#pragma once
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>
#define PI 3.14159265358979323846f
#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
#define F(x) (x)
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define constrain(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
template <typename T> T max(T a, T b) { return a > b ? a : b; }
static inline void pinMode(int,int){}
static inline void delay(int){}
static inline uint32_t millis(){return 0;}
static inline uint32_t micros(){return 0;}
struct SerialClass { void begin(int){} void println(const char*){} void println(){} int printf(const char*, ...){return 0;} int available(){return 0;} int read(){return -1;} };
extern SerialClass Serial;
struct SPISettings { SPISettings(int,int,int){} };
struct SPIClass { void begin(int,int,int,int){} void beginTransaction(SPISettings){} void endTransaction(){} int transfer(int){return 0;} };
extern SPIClass SPI;
static inline void ledcAttach(int,int,int){}
static inline void ledcWrite(int,uint32_t){}
#define MSBFIRST 1
#define SPI_MODE0 0

static inline void digitalWrite(int,int){}


// ---- host stubs cho FreeRTOS 2 nhan ----
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
static inline void taskENTER_CRITICAL(portMUX_TYPE*) {}
static inline void taskEXIT_CRITICAL(portMUX_TYPE*) {}
static inline void vTaskDelay(int) {}
typedef void (*TaskFunction_t)(void*);
static inline int xTaskCreatePinnedToCore(TaskFunction_t, const char*, uint32_t, void*, int, void*, int) { return 0; }

typedef int BaseType_t;
#define pdPASS 1


#define pdMS_TO_TICKS(ms) (ms)

