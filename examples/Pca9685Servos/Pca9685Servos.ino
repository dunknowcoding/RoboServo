#include <RoboDrivers.h>

RoboPca9685 servos;

void setup() {
  if (!servos.begin(Wire, 0x40)) {
    for (;;) { }
  }
  // begin() already selected 50 Hz.
}

void loop() {
  const uint16_t pulses[] = {1000, 1500, 2000};
  for (uint16_t pulse : pulses) {
    if (!servos.writeMicroseconds(0, pulse)) {
      servos.allOff();
      for (;;) { }
    }
    delay(500);
  }
}
