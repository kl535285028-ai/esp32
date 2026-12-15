// Host-side stub of the Arduino/ESP32 API, just enough to compile and drive pet_cup_b.ino.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <algorithm>
using std::min;
using std::max;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define INPUT_PULLUP 2
#define OUTPUT 1

struct Sim {
  uint32_t now = 0;
  int level[64];          // externally driven pin levels (inputs)
  int out[64];            // output pin levels
  Sim() { for (int i = 0; i < 64; ++i) level[i] = out[i] = 0; }
};
extern Sim sim;
inline uint32_t millis() { return sim.now; }
inline void pinMode(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t p) { return sim.level[p]; }
inline void digitalWrite(uint8_t p, int v) { sim.out[p] = v; }
inline bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
inline void ledcWrite(uint8_t, uint32_t) {}

class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& c) : s(c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(unsigned long long v) : s(std::to_string(v)) {}
  String(long long v) : s(std::to_string(v)) {}
  const char* c_str() const { return s.c_str(); }
  size_t length() const { return s.size(); }
  char operator[](size_t i) const { return s[i]; }
  long toInt() const { return atol(s.c_str()); }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(char c) { s += c; return *this; }
  String& operator+=(const char* c) { s += c; return *this; }
  friend String operator+(const String& a, const String& b) { return String(a.s + b.s); }
  friend String operator+(const String& a, const char* b) { return String(a.s + b); }
  friend String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
  bool operator==(const char* o) const { return s == o; }
  bool operator!=(const char* o) const { return s != o; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator!=(const String& o) const { return s != o.s; }
};

struct IPAddress {
  IPAddress() {}
  IPAddress(int, int, int, int) {}
  String toString() const { return "0.0.0.0"; }
};

enum wl_status_t { WL_IDLE_STATUS = 0, WL_NO_SSID_AVAIL = 1, WL_SCAN_COMPLETED = 2, WL_CONNECTED = 3,
                   WL_CONNECT_FAILED = 4, WL_CONNECTION_LOST = 5, WL_DISCONNECTED = 6 };
enum { WIFI_AP_STA = 3 };

struct WiFiClass {
  wl_status_t st = WL_DISCONNECTED;  // router never connects in the simulation
  wl_status_t status() { return st; }
  void persistent(bool) {}
  void setSleep(bool) {}
  void setAutoReconnect(bool) {}
  void mode(int) {}
  void setHostname(const char*) {}
  bool softAPConfig(IPAddress, IPAddress, IPAddress) { return true; }
  bool softAP(const char*, const char*, int, bool, int) { return true; }
  IPAddress softAPIP() { return IPAddress(); }
  IPAddress localIP() { return IPAddress(); }
  String macAddress() { return "00:00:00:00:00:00"; }
  void begin(const char*, const char*) {}
  void disconnect(bool, bool) {}
  int RSSI() { return 0; }
  int channel() { return 1; }
  int softAPgetStationNum() { return 0; }
};
extern WiFiClass WiFi;

struct SerialClass {
  void begin(int) {}
  void println(const char* s = "") { if (verbose) puts(s); }
  void println(const IPAddress&) {}
  void println(const String&) {}
  void print(const char*) {}
  void print(const IPAddress&) {}
  template <typename... A> void printf(const char* f, A... a) { if (verbose) ::printf(f, a...); }
  bool verbose = false;
};
extern SerialClass Serial;
#define PROGMEM
