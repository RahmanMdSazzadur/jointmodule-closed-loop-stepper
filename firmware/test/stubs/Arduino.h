// Host simulation of the Arduino-ESP32 API subset used by the joint firmware (software-in-the-loop tests).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <string>
#include <algorithm>
#include <functional>

#define IRAM_ATTR
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define INPUT 0
#define ADC_11db 3
typedef int esp_err_t;
#define ESP_OK 0

namespace sim {
extern uint64_t now_us;
extern int pin_level[32];
extern uint32_t vm_mv;                 // simulated motor supply
void advance(uint64_t us);             // runs the 40 kHz timer ISR while time passes
}
inline uint32_t millis() { return (uint32_t)(sim::now_us / 1000); }
inline uint32_t micros() { return (uint32_t)sim::now_us; }
inline void delay(uint32_t ms) { sim::advance((uint64_t)ms * 1000); }
inline void delayMicroseconds(uint32_t us) { (void)us; }
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { sim::pin_level[p] = v; }
inline void noInterrupts() {}
inline void interrupts() {}
inline uint32_t analogReadMilliVolts(int) { return sim::vm_mv * 10 / 110; }
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int, int) {}
template <class T, class L, class H> inline T constrain(T x, L lo, H hi) { return x < lo ? (T)lo : (x > hi ? (T)hi : x); }
using std::min;
using std::max;

class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c) {}
  String(const std::string &x) : s(x) {}
  String &operator+=(char c) { s += c; return *this; }
  bool operator==(const char *c) const { return s == c; }
  void trim() { while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back(); size_t i = 0; while (i < s.size() && isspace((unsigned char)s[i])) i++; s = s.substr(i); }
  unsigned length() const { return (unsigned)s.size(); }
  int indexOf(char c) const { size_t p = s.find(c); return p == std::string::npos ? -1 : (int)p; }
  String substring(int a, int b = -1) const { return String(b < 0 ? s.substr(a) : s.substr(a, b - a)); }
  float toFloat() const { return (float)atof(s.c_str()); }
};

class HardwareSerial {
 public:
  std::string in;
  bool quiet = false;
  void begin(unsigned long, int = 0, int = -1, int = -1) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; char c = in[0]; in.erase(0, 1); return c; }
  void println(const char *t) { if (!quiet) printf("%s\n", t); }
  int printf(const char *fmt, ...) {
    if (quiet) return 0;
    va_list a; va_start(a, fmt); int n = vprintf(fmt, a); va_end(a); return n;
  }
};
extern HardwareSerial Serial, Serial1;
#define SERIAL_8N1 0

typedef struct hw_timer_s hw_timer_t;
hw_timer_t *timerBegin(uint32_t frequency);
void timerAttachInterrupt(hw_timer_t *t, void (*fn)(void));
void timerAlarm(hw_timer_t *t, uint64_t alarm, bool autoreload, uint64_t count);
