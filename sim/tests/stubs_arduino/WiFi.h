#pragma once
#include "Arduino.h"
struct IPAddress {
  struct Str { const char* c_str() const { return "0.0.0.0"; } };
  uint8_t b[4];
  IPAddress() { b[0]=b[1]=b[2]=b[3]=0; }
  IPAddress(uint8_t a,uint8_t c,uint8_t d,uint8_t e){b[0]=a;b[1]=c;b[2]=d;b[3]=e;}
  uint8_t& operator[](int i){return b[i];}
  bool operator!=(const IPAddress&o) const { return b[0]!=o.b[0]||b[1]!=o.b[1]||b[2]!=o.b[2]||b[3]!=o.b[3]; }
  bool operator==(const IPAddress&o) const { return !(*this!=o); }
  Str toString() const { return Str(); }
};
#define WL_STA 1
#define WIFI_STA 1
#define WIFI_MODE_STA 1
#define WL_CONNECTED 3
#define WIFI_POWER_15dBm 0
#define WIFI_AP 2
#define WIFI_AP_STA 3
#define WIFI_AP_STA_MODE 3
class WiFiClient {
 public:
  int available(){return 0;}
  int read(){return -1;}
  int read(uint8_t*,size_t){return 0;}
  size_t write(const uint8_t*,size_t){return 0;}
  size_t write(uint8_t){return 0;}
  size_t write(const char*,size_t){return 0;}
  int availableForWrite(){return 4096;}
  void setTimeout(uint32_t){}
  uint8_t connected(){return 0;}
  void stop(){}
  operator bool() const {return false;}
};
class WiFiServer {
 public:
  WiFiServer(uint16_t=80){}
  void begin(){}
  void begin(uint16_t){}
  void setNoDelay(bool){}
  WiFiClient accept(){return WiFiClient();}
  void end(){}
  void stop(){}
};
struct WiFiClass {
  void mode(int){} void persistent(bool){} void disconnect(bool,bool){} bool softAP(const char*,const char*){return true;} bool softAPConfig(IPAddress,IPAddress,IPAddress,IPAddress=IPAddress(0,0,0,0),IPAddress=IPAddress(0,0,0,0)){return true;} IPAddress softAPIP(){return IPAddress(192,168,4,1);} bool softAPdisconnect(bool=false){return true;} uint8_t softAPgetStationNum(){return 0;}
  void setAutoReconnect(bool){} void setHostname(const char*){} void begin(const char*,const char*){}
  void setTxPower(int){} void setSleep(bool){} int status(){return 0;}
  IPAddress localIP(){return IPAddress(0,0,0,0);} IPAddress broadcastIP(){return IPAddress(0,0,0,0);}
};
extern WiFiClass WiFi;
struct WiFiUDP {
  void begin(int){} int parsePacket(){return 0;} int read(char*,int){return 0;}
  void beginPacket(const IPAddress&,int){} void beginPacket(const char*,int){}
  size_t write(const uint8_t*,size_t){return 0;} void endPacket(){}
  IPAddress remoteIP(){return IPAddress();} uint16_t remotePort(){return 0;}
};
struct MDNSClass { void end(){} bool begin(const char*){return true;} };
extern MDNSClass MDNS;


