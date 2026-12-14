#pragma once
#include <cstdint>
#include <cstddef>
enum {LOW, HIGH, OUTPUT, INPUT};
inline void digitalWrite(int,int) {}
inline void pinMode(int,int) {}
inline void analogWrite(int,int) {}
inline void delayMicroseconds(unsigned) {}
constexpr int MSBFIRST=1;
inline void shiftOut(int,int,int,int) {}
