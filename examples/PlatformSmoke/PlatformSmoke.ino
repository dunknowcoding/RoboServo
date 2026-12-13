#include <RoboServo.h>

RoboServo myServo;

void setup() {
    Serial.begin(115200);
#if defined(ARDUINO_ARCH_STM32)
    const int pin = PA8;  // TIM1_CH1 on the tested F103 and Nucleo targets
#elif defined(ARDUINO_ARCH_ZEPHYR)
    const int pin = 5;
#else
    const int pin = 13;
#endif
    if (myServo.attach(pin) == ROBOSERVO_INVALID_SERVO) {
        Serial.println(F("Servo attach failed: check PWM pin, timer and board support."));
        return;
    }
    myServo.write(90);
}

void loop() {
}
