#pragma once

#include <Wire.h>
#include "settings.hpp"
#include "motor.hpp"

// --- КОНСТАНТЫ ДАТЧИКА AS5600 ---
const uint8_t AS5600_I2C_ADDR = 0x36;
const uint8_t AS5600_REG_ANGLE = 0x0E;

// --- СТРУКТУРА СОСТОЯНИЯ ЭНКОДЕРА ---
struct EncoderData {
    long totalAngleRaw = 0;   
    int lastRawAngle = -1;         // Последнее сырое значение (0 - 4095)
    unsigned long lastTime = 0;      // Время последнего измерения
    float speedDegPerSec = 0.0f;     // Текущая мгновенная скорость (°/с)
    
    // Поля для накопительного среднего
    float speedSum = 0.0f;           // Общая сумма всех скоростей
    unsigned long sampleCount = 0;   // Счетчик измерений (n)
    float avgSpeedDegPerSec = 0.0f;  // Среднее значение
};

// --- ЭКСПОРТИРУЕМЫЕ ПЕРЕМЕННЫЕ ---
extern EncoderData enc1;
extern EncoderData enc2;
extern int last_trend_left_motor;
extern int last_trend_right_motor;
extern int pwd;
extern float expected_speed;

// --- ОБЪЯВЛЕНИЯ ФУНКЦИЙ ---
void SetupEncoders();
int readAS5600Raw(TwoWire &wirePort);
void updateEncoder(TwoWire &wirePort, EncoderData &enc);
void SetMotorSpeed(int pin_in1, int pin_in2, TwoWire &wire_port, EncoderData &enc,
                   float& expected_speed, int& last_trend);
