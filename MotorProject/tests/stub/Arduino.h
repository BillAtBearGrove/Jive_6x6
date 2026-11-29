// Host stand-in for Arduino.h: fake clock, Serial that captures output AND models the Mega's
// 64-byte TX buffer draining at 115200 baud (a print that overflows it blocks, like the real thing).
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string>
#include <deque>

#define F(x) x
#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
#define max(a,b) ((a)>(b)?(a):(b))
#define min(a,b) ((a)<(b)?(a):(b))

extern unsigned long g_us;
unsigned long millis();
unsigned long micros();
inline void delay(unsigned long ms) { g_us += ms * 1000UL; }

struct FakeSerial {
  std::string out;
  std::deque<char> in;
  double txLevel = 0.0;              // bytes currently waiting in the 64-byte TX buffer
  unsigned long txLast = 0;
  unsigned long blockedUs = 0;       // total time print() spent waiting for the buffer
  long blockEvents = 0;

  void begin(long) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; int c = in.front(); in.pop_front(); return c; }
  int availableForWrite() {
    double drained = (double)(g_us - txLast) * 0.01152;
    double lvl = txLevel > drained ? txLevel - drained : 0.0;
    int f = 63 - (int)(lvl + 0.999);
    return f < 0 ? 0 : f;
  }
  void feed(const char* s) { while (*s) in.push_back(*s++); }

  void emit(const char* s, size_t n) {
    out.append(s, n);
    double drained = (double)(g_us - txLast) * 0.01152;      // 11.52 bytes per ms at 115200 baud
    txLevel = txLevel > drained ? txLevel - drained : 0.0;
    txLast = g_us;
    txLevel += (double)n;
    if (txLevel > 64.0) {
      unsigned long waitUs = (unsigned long)((txLevel - 64.0) / 0.01152);
      g_us += waitUs; blockedUs += waitUs; blockEvents++;
      txLevel = 64.0; txLast = g_us;
    }
  }
  size_t print(const char* s) { emit(s, strlen(s)); return strlen(s); }
  size_t print(char c) { emit(&c, 1); return 1; }
  size_t print(int v) { char b[24]; int n = snprintf(b, 24, "%d", v); emit(b, n); return n; }
  size_t print(unsigned int v) { char b[24]; int n = snprintf(b, 24, "%u", v); emit(b, n); return n; }
  size_t print(long v) { char b[24]; int n = snprintf(b, 24, "%ld", v); emit(b, n); return n; }
  size_t print(unsigned long v) { char b[24]; int n = snprintf(b, 24, "%lu", v); emit(b, n); return n; }
  size_t print(float v, int d = 2) { char b[40]; int n = snprintf(b, 40, "%.*f", d, (double)v); emit(b, n); return n; }
  size_t print(double v, int d = 2) { return print((float)v, d); }
  size_t println() { emit("\r\n", 2); return 2; }
  size_t println(const char* s) { print(s); return println(); }
  size_t println(int v) { print(v); return println(); }
  size_t println(unsigned int v) { print(v); return println(); }
  size_t println(long v) { print(v); return println(); }
  size_t println(unsigned long v) { print(v); return println(); }
  size_t println(float v, int d = 2) { print(v, d); return println(); }
};
extern FakeSerial Serial;
