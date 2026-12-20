/**
 * BasicServo.ino - Single servo control example
 * 
 * NUCLEO-F303RE/G071RB use D7. NUCLEO-F767ZI uses D6.
 * VENTUNO Q uses D5 (TIM3 CH2). Other boards use GPIO 13.
 * Verify the pin and use a separate servo supply
 * with common ground. Test the signal without a load first.
 */

#include <RoboServo.h>

RoboServo myServo;
#if defined(ARDUINO_NUCLEO_F303RE) || defined(ARDUINO_NUCLEO_G071RB)
const int SERVO_PIN = PA8;
#elif defined(ARDUINO_NUCLEO_F767ZI)
const int SERVO_PIN = PE9;
#elif defined(ARDUINO_VENTUNO_Q)
const int SERVO_PIN = 5;
#else
const int SERVO_PIN = 13;
#endif

void setup() {
    Serial.begin(115200);
    
    if (myServo.attach(SERVO_PIN) == ROBOSERVO_INVALID_SERVO) {
        Serial.println("Failed to attach servo!");
        while (1) delay(1000);
    }
    
    Serial.println("Servo attached. Starting sweep...");
    myServo.write(90);  // Start at center
    delay(500);
}

void loop() {
    // Sweep 0° -> 180°
    for (int angle = 0; angle <= 180; angle += 5) {
        myServo.write(angle);
        delay(30);
    }
    delay(500);
    
    // Sweep 180° -> 0°
    for (int angle = 180; angle >= 0; angle -= 5) {
        myServo.write(angle);
        delay(30);
    }
    delay(500);
}
