#pragma once

#include <Arduino.h>

// ==========================================
// MPU6500
// ==========================================

// Инициализация датчика и калибровка нуля гироскопа.
// При ошибке возвращает false, причина выводится в Serial.
bool gyroInit(uint16_t calibrateMs = 3000);

// Повторная калибровка нуля гироскопа.
// Робот во время калибровки должен стоять неподвижно.
// Возвращает false, если не удалось прочитать датчик.
bool calibrateIMU(uint16_t calibrateMs = 3000);

// Чтение датчика и расчёт угла наклона (в градусах).
// При ошибке I2C возвращает последнее корректное значение.
float calculateAngles();

// Код последней ошибки I2C (0 — ошибок нет).
uint8_t gyroLastError();

// millis() последнего успешного чтения датчика.
uint32_t gyroLastSampleMs();

// true, если данных нет дольше maxAgeMs (шина не отвечает или зависла).
inline bool gyroIsStale(uint32_t maxAgeMs) {
  return (millis() - gyroLastSampleMs()) > maxAgeMs;
}

// --- ЭКСПОРТИРУЕМЫЕ ПЕРЕМЕННЫЕ ---
extern float pitchAngle;
