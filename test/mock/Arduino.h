// Minimal Arduino API mock so the sketch can be compiled and tested on a PC.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <algorithm>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

using std::min;
using std::max;

namespace mock {
extern unsigned long nowMs;
extern int distanceCm;          // what the fake sensor sees; -1 = no echo
extern int pins[20];
extern std::string serialOut;
extern std::string serialIn;
}

inline unsigned long millis() { return mock::nowMs; }
inline void delayMicroseconds(unsigned int) {}
inline void delay(unsigned long ms) { mock::nowMs += ms; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int v) { mock::pins[pin] = v; }
inline unsigned long pulseIn(int, int, unsigned long timeout = 1000000UL) {
  if (mock::distanceCm < 0) return 0;
  unsigned long us = (unsigned long)mock::distanceCm * 58UL + 29UL;
  return us > timeout ? 0 : us;
}

struct MockSerial {
  void begin(long) {}
  int available() { return (int)mock::serialIn.size(); }
  char read() { char c = mock::serialIn[0]; mock::serialIn.erase(0, 1); return c; }
  void print(const char* s) { mock::serialOut += s; }
  void print(int v) { mock::serialOut += std::to_string(v); }
  void print(unsigned long v) { mock::serialOut += std::to_string(v); }
  void println(const char* s) { print(s); mock::serialOut += "\n"; }
  void println(int v) { print(v); mock::serialOut += "\n"; }
  void println(unsigned long v) { print(v); mock::serialOut += "\n"; }
};
extern MockSerial Serial;
