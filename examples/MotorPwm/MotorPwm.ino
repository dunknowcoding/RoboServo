/**
 * MotorPwm.ino - High-frequency PWM motor control
 *
 * Drives a motor enable / PWM input at 20kHz duty cycle.
 * Suitable for TB6612FNG, L298N enable pins, or similar drivers.
 *
 * Wiring: Motor PWM -> PA6 on STM32duino, GPIO 14 otherwise, driver logic per module datasheet
 */

#include <RoboMotor.h>

RoboMotor motor;
#if defined(ARDUINO_ARCH_STM32)
// Blue Pill and Nucleo examples. Verify TIM assignments on other variants.
const int MOTOR_PIN = PA6;  // TIM3_CH1
#else
const int MOTOR_PIN = 14;
#endif

void setup() {
    Serial.begin(115200);

    if (motor.attach(MOTOR_PIN) == ROBOMOTOR_INVALID) {
        Serial.println("Failed to attach motor!");
        while (1) delay(1000);
    }

    Serial.print(F("Motor attached at "));
    Serial.print(motor.getFrequency());
    Serial.print(F(" Hz\n"));
    motor.stop();
    delay(500);
}

void loop() {
    // Ramp up 0% -> 100%
    Serial.println("Ramp up");
    for (int duty = 0; duty <= 100; duty += 5) {
        motor.write(duty);
        delay(50);
    }
    delay(500);

    // Ramp down 100% -> 0%
    Serial.println("Ramp down");
    for (int duty = 100; duty >= 0; duty -= 5) {
        motor.write(duty);
        delay(50);
    }
    delay(1000);
}
