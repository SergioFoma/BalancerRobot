#include <Arduino.h>
#include <Wire.h>
#include "encoder.hpp"

// --- ОПРЕДЕЛЕНИЕ ГЛОБАЛЬНЫХ ПЕРЕМЕННЫХ ---
EncoderData enc1;
EncoderData enc2;
int last_trend_left_motor = 0;
int last_trend_right_motor = 0;
int pwd = 0;

// ============================================================================
// ФУНКЦИИ ИНИЦИАЛИЗАЦИИ
// ============================================================================

void SetupEncoders() {
    //Serial.begin(115200);
    
    // Инициализация Шины I2C №0 (GPIO 21, GPIO 22)
    Wire.begin(21, 22);
    Wire.setClock(400000); // 400 кГц для быстрого опроса

    // Инициализация Шины I2C №1 (GPIO 18, GPIO 19)
    Wire1.begin(18, 19);
    Wire1.setClock(400000);

    enc1.lastTime = micros();
    enc2.lastTime = micros();
}

// ============================================================================
// Две функции управления энкодерами
// ============================================================================

// Функция 1: Чтение сырого абсолютного угла (0 - 4095) с конкретной шины I2C
int readAS5600Raw(TwoWire &wirePort) {
    wirePort.beginTransmission(AS5600_I2C_ADDR);
    wirePort.write(AS5600_REG_ANGLE);
    if (wirePort.endTransmission(false) != 0) {
        return -1; // Ошибка связи с датчиком
    }
    
    wirePort.requestFrom(AS5600_I2C_ADDR, (uint8_t)2);
    if (wirePort.available() >= 2) {
        uint8_t highByte = wirePort.read();
        uint8_t lowByte = wirePort.read();
        return ((highByte & 0x0F) << 8) | lowByte;
    }
    return -1;
}

// Функция 2: Обновление непрерывной позиции и расчет точной скорости колеса
void updateEncoder(TwoWire &wirePort, EncoderData &enc) {
    int currentRaw = readAS5600Raw(wirePort);
    if (currentRaw < 0) return; // Пропуск при ошибке чтения

    unsigned long currentTime = micros();
    float dt = (currentTime - enc.lastTime) / 1000000.0f; // Время в секундах
    if (dt <= 0.0f) return;

    if (enc.lastRawAngle != -1) {
        int delta = currentRaw - enc.lastRawAngle;

        // Обработка перехода через границу датчика (0 <-> 4095) для непрерывного счета
        if (delta > 2048) {
            delta -= 4096;
        } else if (delta < -2048) {
            delta += 4096;
        }

        // Инвертируем дельту, если знак расходится с направлением мотора
        delta = -delta;

        enc.totalAngleRaw += delta;
        
        // Расчет мгновенной скорости (°/с)
        float deltaDegrees = delta * (360.0f / 4096.0f);
        enc.speedDegPerSec = deltaDegrees / dt;

        // Накапливаем сумму и увеличиваем счетчик
        enc.speedSum += enc.speedDegPerSec;
        enc.sampleCount++;

        // Вычисляем среднее: (V_текущее + сумма остальных) / n
        enc.avgSpeedDegPerSec = enc.speedSum / enc.sampleCount;
    }

    enc.lastRawAngle = currentRaw;
    enc.lastTime = currentTime;
}

// ================== Set Speed ==========================

void SetMotorSpeed(int pin_in1, int pin_in2,
                 TwoWire &wire_port, EncoderData &enc,
                 float& expected_speed, int& last_trend) {

    const float epsilon = 2.0;
    const float alpha = 0.05;
     
    // Опрос энкодера
    updateEncoder(wire_port, enc);

    float delta = expected_speed - enc.speedDegPerSec;
    while (abs(delta) > epsilon) {

      //Serial.print("Enc current speed: "); Serial.print(enc.speedDegPerSec);
      //Serial.print(" | Expected speeed: "); Serial.println(expected_speed);
      
      pwd += alpha * delta;
      
      SetMotorPwm(pin_in1, pin_in2, &last_trend, pwd);

      // Опрос энкодера
      updateEncoder(wire_port, enc);

      delta = expected_speed - enc.speedDegPerSec;

      //Serial.print("Enc current speed: "); Serial.print(enc.speedDegPerSec);
      //Serial.print(" | Expected speeed: "); Serial.println(expected_speed);
      //Serial.print(" | pwd: "); Serial.println(pwd);
    }    
}
