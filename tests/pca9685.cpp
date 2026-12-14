#include "RoboDrivers.h"
#include <cassert>
TwoWire Wire;

int main() {
    RoboPca9685 pwm;
    assert(pwm.begin());
    Wire.rejectByte = 3;
    assert(!pwm.writeTicks(0, 0, 100));
    Wire.rejectByte = -1;
    assert(pwm.writeMicroseconds(0, 0));
    assert(Wire.data == std::vector<uint8_t>({6,0,0,0,0x10}));
    assert(!pwm.writeTicks(0, 12, 12));
    assert(!pwm.writeTicks(16, 0, 10));
    assert(pwm.writeTicks(15, 4095, 1));
    assert(Wire.data == std::vector<uint8_t>({0x42,255,15,1,0}));
    assert(pwm.setFrequency(1000));
    // 25 MHz / (PRE_SCALE + 1), divisor 6. 500 us rounds to 2083 ticks.
    assert(pwm.writeMicroseconds(0, 500));
    assert(Wire.data == std::vector<uint8_t>({6,0,0,0x23,8}));
    // 1049 * 1000 * 4096 used to wrap around a 32-bit unsigned long.
    assert(pwm.writeMicroseconds(0, 1049));
    assert(Wire.data == std::vector<uint8_t>({6,0,0,255,15}));
    Wire.mode = -1;
    assert(!pwm.setFrequency(100));
    Wire.mode = 0x20;
    Wire.failAt = Wire.transaction + 4; // PRE_SCALE during begin
    assert(!pwm.begin());
    assert(!pwm.writeTicks(0, 0, 200));
    assert(pwm.begin());
    Wire.rejectByte = 1;
    assert(!pwm.begin());
    assert(!pwm.writeMicroseconds(0, 1500));
    Wire.rejectByte = -1;
    assert(pwm.begin());
    Wire.failAt = Wire.transaction + 4; // wake after PRE_SCALE
    assert(!pwm.setFrequency(60));
    assert(!pwm.writeMicroseconds(0, 1500));
    assert(pwm.begin());
    assert(!pwm.begin(Wire, 0x20));
    assert(!pwm.writeTicks(0, 0, 12));
}
