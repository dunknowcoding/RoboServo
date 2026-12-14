#pragma once
#include <vector>
#include "Arduino.h"
class TwoWire {
 public:
    unsigned transaction = 0, failAt = 0;
    int rejectByte = -1, mode = 0x20;
    std::vector<uint8_t> data;
    void begin() {}
    void beginTransmission(uint8_t) { ++transaction; data.clear(); }
    size_t write(uint8_t v) {
        if (int(data.size()) == rejectByte) return 0;
        data.push_back(v);
        return 1;
    }
    int endTransmission(bool = true) { return transaction == failAt ? 2 : 0; }
    int requestFrom(int,int) { return 1; }
    int read() { return mode; }
};
extern TwoWire Wire;
