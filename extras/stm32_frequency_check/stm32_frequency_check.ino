/*
 * NUCLEO-F446RE PWM regression. Use a logic analyzer only; no actuators.
 * TIM1: PA8 CH1 and PA9 CH2. TIM3: PA6 CH1.
 * After the rejected change, PA8/PA9 must keep their 20 ms periods and
 * 1500/1000 us high times. After PA9 detaches, PA8 must reach ~16.67 ms
 * period and still be high for 1500 us. PA6 stays at 20 kHz/50% throughout.
 */
#include <RoboMotor.h>
#include <RoboServo.h>

RoboServo first, sibling;
RoboMotor independent;

void setup() {
  Serial.begin(115200);
  if (first.attach(PA8) == ROBOSERVO_INVALID_SERVO ||
      sibling.attach(PA9) == ROBOSERVO_INVALID_SERVO ||
      independent.attach(PA6, 20000) == ROBOMOTOR_INVALID) {
    Serial.println("INVALID: baseline attach failed");
    return;
  }
  first.writeMicroseconds(1500);
  sibling.writeMicroseconds(1000);
  independent.write(50);
  Serial.println("BASELINE: PA8/PA9 50 Hz, PA6 20 kHz");
  delay(3000);
  first.setFrequency(60);
  if (!first.attached() || first.getFrequency() != 50 ||
      first.readMicroseconds() != 1500 || !sibling.attached() ||
      sibling.getFrequency() != 50 || !independent.attached() ||
      independent.getFrequency() != 20000) {
    Serial.println("FAIL: shared timer request changed existing outputs");
    return;
  }
  Serial.println("REJECTED: verify all three waveforms stayed unchanged");
  delay(3000);
  sibling.detach();
  first.setFrequency(60);
  if (!first.attached() || first.getFrequency() != 60 ||
      first.readMicroseconds() != 1500 || !independent.attached() ||
      independent.getFrequency() != 20000) {
    Serial.println("FAIL: lone-channel retune");
    return;
  }
  Serial.println("API PASS: verify PA8 60 Hz / 1500 us and PA6 unchanged");
}

void loop() {}
