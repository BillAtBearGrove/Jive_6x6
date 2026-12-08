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
#include <utility>

#define F(x) x
#define HIGH 1
#define LOW 0
#define INPUT 0
static int g_btState __attribute__((unused)) = 1;      // level the HC-05 STATE pin reads
inline void pinMode(int, int) {}
static int g_conState __attribute__((unused)) = 1;    // console HC-05 STATE (pin 23)
inline int digitalRead(int p) { return p == 23 ? g_conState : g_btState; }
#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
#define max(a,b) ((a)>(b)?(a):(b))
#define min(a,b) ((a)<(b)?(a):(b))

extern unsigned long g_us;
static unsigned char ADCSRA = 0x87;      // ADC control register: low 3 bits = clock prescaler (7 = /128 default, 5 = /32)
#define ADCSRA ADCSRA
unsigned long millis();
unsigned long micros();
inline void delay(unsigned long ms) { g_us += ms * 1000UL; }

// Minimal Stream, so MotorLink (which takes a Stream&) compiles against the fake ports.
struct Stream {
  virtual ~Stream() {}
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int availableForWrite() = 0;
  virtual size_t write(const uint8_t* b, size_t n) = 0;
};

struct FakeSerial : Stream {
  std::string out;
  bool capture = true;               // keep a copy of everything sent in `out`
  std::deque<char> in;
  // ---- cable model: set peer to the port at the other end ----
  FakeSerial* peer = nullptr;        // bytes sent from here arrive at peer's receive side
  bool cut = false;                  // cable pulled: everything sent is lost
  double dropProb = 0.0;             // per-byte probability that a byte is lost
  double flipProb = 0.0;             // per-byte probability that one bit is flipped
  unsigned long wireFreeUs = 0;      // when the wire is free again (87 us per byte at 115200)
  std::deque<std::pair<unsigned long, unsigned char>> wire;   // bytes in flight: arrival time, value
  long bytesSent = 0, bytesLost = 0, bytesFlipped = 0;
  double txLevel = 0.0;              // bytes currently waiting in the 64-byte TX buffer
  unsigned long txLast = 0;
  unsigned long blockedUs = 0;       // total time print() spent waiting for the buffer
  long blockEvents = 0;

  void begin(long) {}
  void pump() { while (!wire.empty() && wire.front().first <= g_us) { in.push_back((char)wire.front().second); wire.pop_front(); } }
  int available() override { pump(); return (int)in.size(); }
  int read() override { pump(); if (in.empty()) return -1; int c = (unsigned char)in.front(); in.pop_front(); return c; }
  size_t write(const uint8_t* b, size_t n) override { emit((const char*)b, n); return n; }
  void deliver(const char* s, size_t n) {
    if (!peer) return;
    unsigned long t = wireFreeUs > g_us ? wireFreeUs : g_us;
    for (size_t i = 0; i < n; i++) {
      t += 87;
      bytesSent++;
      unsigned char c = (unsigned char)s[i];
      if (cut || (dropProb > 0 && rand() / (double)RAND_MAX < dropProb)) { bytesLost++; continue; }
      if (flipProb > 0 && rand() / (double)RAND_MAX < flipProb) { c ^= (unsigned char)(1u << (rand() % 8)); bytesFlipped++; }
      peer->wire.push_back({t, c});
    }
    wireFreeUs = t;
  }
  int availableForWrite() override {
    double drained = (double)(g_us - txLast) * 0.01152;
    double lvl = txLevel > drained ? txLevel - drained : 0.0;
    int f = 63 - (int)(lvl + 0.999);
    return f < 0 ? 0 : f;
  }
  void feed(const char* s) { while (*s) in.push_back(*s++); }

  void emit(const char* s, size_t n) {
    if (capture) out.append(s, n);
    deliver(s, n);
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
