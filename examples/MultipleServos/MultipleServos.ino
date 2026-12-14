/**
 * MultipleServos.ino - Control multiple servos independently
 * 
 * NUCLEO-F303RE/G071RB use D7, D8, D5, D9. F767ZI uses D6, D5, D3, D9.
 * Other boards use GPIO 13, 14, 15, 16. Verify all four support PWM.
 */

#include <RoboServo.h>

RoboServo servos[4];
#if defined(ARDUINO_NUCLEO_F303RE) || defined(ARDUINO_NUCLEO_G071RB)
const int pins[] = {PA8, PA9, PB4, PC7};
#elif defined(ARDUINO_NUCLEO_F767ZI)
const int pins[] = {PE9, PE11, PE13, PD15};
#else
const int pins[] = {13, 14, 15, 16};
#endif

void setup() {
    Serial.begin(115200);
    
    // Attach all servos
    for (int i = 0; i < 4; i++) {
        if (servos[i].attach(pins[i]) == ROBOSERVO_INVALID_SERVO) {
            for (int j = 0; j < i; ++j) servos[j].detach();
            Serial.println("Attach failed. Check PWM pins and timer owners.");
            while (true) delay(1000);
        }
        servos[i].write(90);
    }
    Serial.println("4 servos attached");
}

void loop() {
    wavePattern();
    delay(500);
    
    synchronizedSweep();
    delay(500);
    
    opposingMotion();
    delay(500);
}

// Wave: each servo follows the previous
void wavePattern() {
    Serial.println("Wave pattern");
    for (int angle = 0; angle <= 180; angle += 10) {
        for (int i = 0; i < 4; i++) {
            servos[i].write(angle);
            delay(40);
        }
    }
    for (int angle = 180; angle >= 0; angle -= 10) {
        for (int i = 0; i < 4; i++) {
            servos[i].write(angle);
            delay(40);
        }
    }
}

// All servos move together
void synchronizedSweep() {
    Serial.println("Synchronized sweep");
    for (int angle = 0; angle <= 180; angle += 5) {
        for (int i = 0; i < 4; i++) servos[i].write(angle);
        delay(20);
    }
    for (int angle = 180; angle >= 0; angle -= 5) {
        for (int i = 0; i < 4; i++) servos[i].write(angle);
        delay(20);
    }
}

// Alternating servos move in opposite directions
void opposingMotion() {
    Serial.println("Opposing motion");
    for (int angle = 0; angle <= 180; angle += 5) {
        servos[0].write(angle);
        servos[2].write(angle);
        servos[1].write(180 - angle);
        servos[3].write(180 - angle);
        delay(20);
    }
    for (int angle = 180; angle >= 0; angle -= 5) {
        servos[0].write(angle);
        servos[2].write(angle);
        servos[1].write(180 - angle);
        servos[3].write(180 - angle);
        delay(20);
    }
}
