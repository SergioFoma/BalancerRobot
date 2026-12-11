#pragma once
#include <Arduino.h>

#define SERVO_PIN 13           // Свободный GPIO пин на ESP32
#define SERVO_PUSH_MS 350      // Время одного рывка в 0° (мс), после чего ротор отпускается

void SetupServo();
void MoveServoToZero();
void UpdateServo();            // Вызывать в loop() для освобождения ротора
bool IsServoActive();          // Возвращает true во время рывка, чтобы на 350 мс не дергать колеса
