#include "servo.hpp"

// 50 Гц, 14 бит: 500 мкс (0°) = (500 / 20000) * 16384 = 410
#define SERVO_ZERO_DUTY 410

static bool isPushing = false;
static unsigned long pushStartTime = 0;

void SetupServo() {
    Serial.println("In SetupServo");
    ledcAttach(SERVO_PIN, 50, 14);
    ledcWrite(SERVO_PIN, 0); // При старте ротор свободен
}

void MoveServoToZero() {
    Serial.println("Servo: move to 0");
    ledcWrite(SERVO_PIN, SERVO_ZERO_DUTY);
    pushStartTime = millis();
    isPushing = true;
}

void UpdateServo() {
    if (isPushing && (millis() - pushStartTime >= SERVO_PUSH_MS)) {
        ledcWrite(SERVO_PIN, 0); // Отпускаем ротор сервопривода!
        isPushing = false;
        Serial.println("Servo: released");
    }
}

//bool IsServoActive() {
//    return isPushing;
//}
