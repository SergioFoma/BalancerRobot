#include <Arduino.h>
#include <Wire.h>
#include <MPU9250_asukiaaa.h>
#include <math.h>

#include "gyro.hpp"

// ==========================================
// НАСТРОЙКИ ДАТЧИКА
// ==========================================

constexpr uint32_t GYRO_I2C_CLOCK_HZ = 50000;

// Чем меньше диапазон, тем выше разрешение.
constexpr uint8_t ACCEL_RANGE = ACC_FULL_SCALE_2_G;       // ±2 g
constexpr uint8_t GYRO_RANGE = GYRO_FULL_SCALE_500_DPS;   // ±500 °/с
constexpr float ACCEL_RANGE_G = 2.0f;
constexpr float GYRO_RANGE_DPS = 500.0f;

constexpr float GRAVITY = 9.80665f;                        // м/с²

// ==========================================
// НАСТРОЙКИ РАСЧЁТА УГЛА
// ==========================================

constexpr float GYRO_RAD_TO_DEG = 180.0f / PI;
constexpr float ACCEL_UNCERTAINTY = 3.0f;
constexpr float GYRO_UNCERTAINTY = 4.0f;
constexpr float MAX_DT_MS = 100.0f;                        // защита от рывка при подвисании цикла

// ==========================================
// НАСТРОЙКИ ШИНЫ I2C
// ==========================================

constexpr uint16_t I2C_TIMEOUT_MS = 20;                    // таймаут ОДНОЙ транзакции
constexpr uint8_t RECOVERY_AFTER_ERRORS = 5;               // ошибок подряд до перезапуска шины
constexpr uint32_t RECOVERY_MIN_INTERVAL_MS = 1000;        // не чаще одного перезапуска в секунду

// Регистры MPU6500 (0x3B..0x48: accel 6 + temp 2 + gyro 6)
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr size_t BURST_LEN = 14;

// ==========================================
// СОСТОЯНИЕ МОДУЛЯ
// ==========================================

namespace {

// Библиотека MPU9250_asukiaaa используется только для инициализации:
// горячий путь (чтение данных) реализован ниже одним пакетом.
MPU9250_asukiaaa sensorAt68(0x68);
MPU9250_asukiaaa sensorAt69(0x69);
MPU9250_asukiaaa* sensor = nullptr;

float driftX = 0.0f;
float driftY = 0.0f;
float driftZ = 0.0f;

float kalmanPitch = 0.0f;
float kalmanPitchUncertainty = ACCEL_UNCERTAINTY * ACCEL_UNCERTAINTY;
float accelPitch = 0.0f;

uint32_t prevTimeMs = 0;
bool firstSample = true;

uint8_t lastError = 0;
uint32_t errorCount = 0;
uint32_t nextErrorPrintMs = 0;

uint8_t consecutiveErrors = 0;
uint32_t lastRecoveryMs = 0;
uint32_t lastSampleMs = 0;

constexpr uint32_t ERROR_PRINT_PERIOD_MS = 1000;           // чтобы не засорять порт при обрыве связи

struct Reading {
  float accelMps2[3];
  float gyroDps[3];
};

// ==========================================
// ВЫВОД ОШИБОК В SERIAL
// ==========================================

const char* i2cErrorName(uint8_t code) {
  switch (code) {
    case 0:  return "OK";
    case 1:  return "слишком много данных";
    case 2:  return "NACK адреса (датчик не отвечает)";
    case 3:  return "NACK данных";
    case 4:  return "ошибка шины I2C";
    case 5:  return "таймаут I2C";
    case 6:  return "нет данных при чтении";
    case 7:  return "прочитано меньше байт, чем запрошено";
    default: return "неизвестная ошибка";
  }
}

void printErrorNow(const char* action, uint8_t code) {
  Serial.printf("[GYRO] %s: код %u (%s)\n", action, static_cast<unsigned>(code), i2cErrorName(code));
}

void reportReadError(const char* action, uint8_t code) {
  lastError = code;
  errorCount++;

  const uint32_t now = millis();
  if (now >= nextErrorPrintMs) {
    nextErrorPrintMs = now + ERROR_PRINT_PERIOD_MS;
    Serial.printf("[GYRO] %s: код %u (%s), всего ошибок: %lu\n",
                  action, static_cast<unsigned>(code), i2cErrorName(code),
                  static_cast<unsigned long>(errorCount));
  }
}

// ==========================================
// ЧТЕНИЕ ДАТЧИКА
// ==========================================

// Если слейв «зажал» SDA, прокручиваем до 9 тактов SCL и формируем STOP.
// Без этого шина остаётся занятой и любые транзакции падают по таймауту.
void unstickBus() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(5);

  if (digitalRead(SDA) == LOW) {
    for (uint8_t i = 0; i < 9; i++) {
      pinMode(SCL, OUTPUT);
      digitalWrite(SCL, LOW);
      delayMicroseconds(5);
      pinMode(SCL, INPUT_PULLUP);
      delayMicroseconds(5);
    }

    pinMode(SDA, OUTPUT);
    digitalWrite(SDA, LOW);
    delayMicroseconds(5);
    pinMode(SCL, OUTPUT);
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(5);
    pinMode(SDA, INPUT_PULLUP);
    delayMicroseconds(5);
  }

  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
}

// Полный перезапуск драйвера I2C: снимает залипшее состояние IDF-драйвера.
void restartBus() {
  Serial.println("[GYRO] Перезапуск шины I2C...");

  Wire.end();
  delay(2);
  unstickBus();                 // уже без драйвера: тактируем SCL вручную, если линия зажата
  Wire.begin();
  Wire.setClock(GYRO_I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  if (sensor != nullptr) {
    sensor->beginAccel(ACCEL_RANGE);
    sensor->beginGyro(GYRO_RANGE);
  }

  uint8_t id = 0;
  const uint8_t err = (sensor != nullptr) ? sensor->readId(&id) : 1;
  if (err == 0) {
    Serial.printf("[GYRO] Шина восстановлена, WHO_AM_I = 0x%02X\n", id);
    lastError = 0;
    errorCount = 0;
    nextErrorPrintMs = 0;
    consecutiveErrors = 0;
  } else {
    Serial.printf("[GYRO] Восстановить шину не удалось: код %u (%s)\n",
                  static_cast<unsigned>(err), i2cErrorName(err));
  }
}

// Одно чтение 0x3B..0x48: repeated start + один приём 14 байт.
// Возвращает 0 при успехе, иначе код ошибки (1..7).
uint8_t readBurst(uint8_t address, uint8_t* buf, size_t len) {
  Wire.beginTransmission(address);
  Wire.write(REG_ACCEL_XOUT_H);
  uint8_t err = Wire.endTransmission(false);           // без STOP, адрес запомнен
  if (err != 0) {
    return err;
  }

  const size_t got = Wire.requestFrom(address, len);   // combined write+read
  if (got != len) {
    return (got == 0) ? 6 : 7;
  }

  for (size_t i = 0; i < len; i++) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }
  return 0;
}

bool readSensor(Reading& out) {
  if (sensor == nullptr) {
    return false;
  }

  uint8_t buf[BURST_LEN];
  const uint8_t err = readBurst(sensor->address, buf, BURST_LEN);

  if (err != 0) {
    reportReadError("чтение", err);

    if (++consecutiveErrors >= RECOVERY_AFTER_ERRORS) {
      const uint32_t now = millis();
      if (now - lastRecoveryMs >= RECOVERY_MIN_INTERVAL_MS) {
        lastRecoveryMs = now;
        consecutiveErrors = 0;
        restartBus();
      }
    }
    return false;
  }

  consecutiveErrors = 0;
  lastSampleMs = millis();

  if (lastError != 0) {
    lastError = 0;
    nextErrorPrintMs = 0;
    Serial.printf("[GYRO] Связь восстановлена (было ошибок: %lu)\n",
                  static_cast<unsigned long>(errorCount));
    errorCount = 0;
  }

  const int16_t axRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[0]) << 8) | buf[1]);
  const int16_t ayRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[2]) << 8) | buf[3]);
  const int16_t azRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[4]) << 8) | buf[5]);
  const int16_t gxRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[8]) << 8) | buf[9]);
  const int16_t gyRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[10]) << 8) | buf[11]);
  const int16_t gzRaw = static_cast<int16_t>((static_cast<uint16_t>(buf[12]) << 8) | buf[13]);

  // Знаки сохранены такими же, как в библиотеке MPU9250_asukiaaa (она инвертирует оси).
  const float accelScale = ACCEL_RANGE_G / 32768.0f * GRAVITY;
  out.accelMps2[0] = -static_cast<float>(axRaw) * accelScale;
  out.accelMps2[1] = -static_cast<float>(ayRaw) * accelScale;
  out.accelMps2[2] = -static_cast<float>(azRaw) * accelScale;

  const float gyroScale = GYRO_RANGE_DPS / 32768.0f;
  out.gyroDps[0] = -static_cast<float>(gxRaw) * gyroScale;
  out.gyroDps[1] = -static_cast<float>(gyRaw) * gyroScale;
  out.gyroDps[2] = -static_cast<float>(gzRaw) * gyroScale;

  return true;
}

// ==========================================
// ПОИСК И НАСТРОЙКА ДАТЧИКА
// ==========================================

bool initSensor() {
  sensorAt68.setWire(&Wire);
  sensorAt69.setWire(&Wire);

  MPU9250_asukiaaa* candidates[] = {&sensorAt68, &sensorAt69};
  uint8_t ids[2] = {0, 0};
  uint8_t errors[2] = {0, 0};

  for (uint8_t i = 0; i < 2; i++) {
    errors[i] = candidates[i]->readId(&ids[i]);
    if (errors[i] == 0) {
      sensor = candidates[i];
      break;
    }
  }

  if (sensor == nullptr) {
    Serial.println("[GYRO] MPU6500 не найден на шине I2C");
    for (uint8_t i = 0; i < 2; i++) {
      Serial.printf("[GYRO]   0x%02X: код %u (%s)\n",
                    candidates[i]->address, static_cast<unsigned>(errors[i]),
                    i2cErrorName(errors[i]));
    }
    return false;
  }

  const uint8_t id = (sensor == &sensorAt68) ? ids[0] : ids[1];
  Serial.printf("[GYRO] MPU6500 найден по адресу 0x%02X, WHO_AM_I = 0x%02X\n",
                sensor->address, id);

  if (id != 0x70 && id != 0x71 && id != 0x73 && id != 0x74 && id != 0x75) {
    Serial.printf("[GYRO] Предупреждение: неожиданный WHO_AM_I 0x%02X\n", id);
  }

  sensor->beginAccel(ACCEL_RANGE);
  sensor->beginGyro(GYRO_RANGE);

  // Проверяем, что после настройки данные реально читаются.
  Reading probe;
  if (!readSensor(probe)) {
    printErrorNow("проверка чтения после настройки", lastError);
    sensor = nullptr;
    return false;
  }

  Serial.println("[GYRO] Диапазоны: акселерометр ±2 g, гироскоп ±500 °/с");
  return true;
}

}  // namespace

// ==========================================
// ПУБЛИЧНЫЕ ФУНКЦИИ
// ==========================================

float pitchAngle = 0.0f;

bool gyroInit(uint16_t calibrateMs) {
  Wire.begin();
  Wire.setClock(GYRO_I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  consecutiveErrors = 0;
  lastRecoveryMs = 0;
  lastSampleMs = millis();

  if (!initSensor()) return false;
  if (!calibrateIMU(calibrateMs)) return false;

  prevTimeMs = millis();
  firstSample = true;
  kalmanPitch = 0.0f;
  kalmanPitchUncertainty = ACCEL_UNCERTAINTY * ACCEL_UNCERTAINTY;
  pitchAngle = 0.0f;

  Serial.println("[GYRO] Датчик готов к работе");
  return true;
}

bool calibrateIMU(uint16_t calibrateMs) {
  if (sensor == nullptr) {
    Serial.println("[GYRO] Калибровка невозможна: датчик не инициализирован");
    return false;
  }

  Serial.printf("[GYRO] Калибровка гироскопа (%u мс), робот должен стоять неподвижно...\n",
                static_cast<unsigned>(calibrateMs));

  double sumX = 0.0;
  double sumY = 0.0;
  double sumZ = 0.0;
  uint32_t samples = 0;
  uint32_t errors = 0;
  const uint32_t startMs = millis();

  while (millis() - startMs < calibrateMs) {
    Reading r;
    if (!readSensor(r)) {
      errors++;
      delay(1);
      continue;
    }

    sumX += r.gyroDps[0];
    sumY += r.gyroDps[1];
    sumZ += r.gyroDps[2];
    samples++;
    delay(1);
  }

  if (samples == 0) {
    Serial.printf("[GYRO] Калибровка не удалась: нет успешных чтений (ошибок I2C: %lu)\n",
                  static_cast<unsigned long>(errors));
    return false;
  }

  driftX = static_cast<float>(sumX / samples);
  driftY = static_cast<float>(sumY / samples);
  driftZ = static_cast<float>(sumZ / samples);

  Serial.printf("[GYRO] Смещение нуля: X=%.3f, Y=%.3f, Z=%.3f °/с (выборка %lu)\n",
                driftX, driftY, driftZ,
                static_cast<unsigned long>(samples));

  if (errors > 0) {
    Serial.printf("[GYRO] Предупреждение: во время калибровки было ошибок I2C: %lu\n",
                  static_cast<unsigned long>(errors));
  }

  return true;
}

float calculateAngles() {
  Reading r;
  if (!readSensor(r)) {
    return pitchAngle;
  }

  const uint32_t nowMs = millis();
  const bool isFirst = firstSample;
  float dtMs = isFirst ? 0.0f : static_cast<float>(nowMs - prevTimeMs);
  prevTimeMs = nowMs;
  firstSample = false;

  if (dtMs > MAX_DT_MS) dtMs = MAX_DT_MS;

  const float gyroXDps = r.gyroDps[0] - driftX;

  const float ax = r.accelMps2[0];
  const float ay = r.accelMps2[1];
  const float az = r.accelMps2[2];

  accelPitch = atan2f(az, sqrtf(ax * ax + ay * ay)) * GYRO_RAD_TO_DEG;

  if (isFirst) {
    // Первое измерение берём у акселерометра, чтобы не было скачка из нуля.
    kalmanPitch = accelPitch;
    kalmanPitchUncertainty = ACCEL_UNCERTAINTY * ACCEL_UNCERTAINTY;
  } else if (dtMs > 0.0f) {
    const float dt = dtMs / 1000.0f;

    // Прогноз по гироскопу.
    kalmanPitch += dt * gyroXDps;
    kalmanPitchUncertainty += (dt * GYRO_UNCERTAINTY) * (dt * GYRO_UNCERTAINTY);

    // Коррекция по акселерометру.
    const float kalmanGain =
        kalmanPitchUncertainty / (kalmanPitchUncertainty + ACCEL_UNCERTAINTY * ACCEL_UNCERTAINTY);
    kalmanPitch += kalmanGain * (accelPitch - kalmanPitch);
    kalmanPitchUncertainty = (1.0f - kalmanGain) * kalmanPitchUncertainty;
  }

  pitchAngle = kalmanPitch;
  return pitchAngle;
}

uint8_t gyroLastError() {
  return lastError;
}

uint32_t gyroLastSampleMs() {
  return lastSampleMs;
}
