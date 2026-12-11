#include <Arduino.h>
#include <MPU9250_asukiaaa.h>
#include <Wire.h>
#include "gyro.hpp"

// ========================================== 
// СКРЫТЫЕ КЛАССЫ-ОБЁРТКИ
// ==========================================

MPU9250_asukiaaa mySensor;

class MockAccelSensor : public Adafruit_Sensor {
  public:
    void getEvent(sensors_event_t* event) override {
      mySensor.accelUpdate();
      event->acceleration.x = mySensor.accelX() * 9.80665;
      event->acceleration.y = mySensor.accelY() * 9.80665;
      event->acceleration.z = mySensor.accelZ() * 9.80665;
    }
    void printSensorDetails() override {}
};

class MockGyroSensor : public Adafruit_Sensor {
  public:
    void getEvent(sensors_event_t* event) override {
      mySensor.gyroUpdate();
      float toRad = PI / 180.0;
      event->gyro.x = mySensor.gyroX() * toRad;
      event->gyro.y = mySensor.gyroY() * toRad;
      event->gyro.z = mySensor.gyroZ() * toRad;
    }
    void printSensorDetails() override {}
};

// ВАЖНО: Создаём экземпляры обёрток ПЕРЕД классом Adafruit_LSM6DS3TRC
MockAccelSensor accelSensorObj;
MockGyroSensor gyroSensorObj;

class Adafruit_LSM6DS3TRC {
public:
    bool begin_I2C() {
        Wire.begin(16,4);
        Wire.setTimeOut(50);
        mySensor.setWire(&Wire);
        
        Wire.beginTransmission(0x68);
        uint8_t error1 = Wire.endTransmission();
        Wire.beginTransmission(0x69);
        uint8_t error2 = Wire.endTransmission();
        
        if (error1 != 0 && error2 != 0) return false;

        mySensor.beginAccel();
        mySensor.beginGyro();
        delay(100);
        return true;
    }
    Adafruit_Sensor* getAccelerometerSensor() { return &accelSensorObj; }
    Adafruit_Sensor* getGyroSensor() { return &gyroSensorObj; }
};

// ==========================================
// ГЛОБАЛЬНЫЕ ОБЪЕКТЫ И ПЕРЕМЕННЫЕ
// ==========================================

Adafruit_LSM6DS3TRC IMU;
Adafruit_Sensor *IMU_accel, *IMU_gyro;

// Определяем все экспортируемые переменные
float pitchAngle;
float kalmanPitch = 0;
float accelPitch;
float gyroX, gyroY, gyroZ;
float accelX, accelY, accelZ;
float gyroXDrift, gyroYDrift, gyroZDrift;
float gyroPitch, gyroRoll, gyroYaw;
unsigned int timePrev, timeCurrent, timeDelta;
float kalmanPitchUncertainty;
float accelUncertainty = 3;
float gyroUncertainty = 4;
bool imuCalibrated;

// Заглушка для ArduinoCloud (так как оригинальный код вызывает ArduinoCloud.update())
struct ArduinoCloudStubClass { 
    void update() {} 
} ArduinoCloud;

// ==========================================
// РЕАЛИЗАЦИЯ ФУНКЦИЙ
// ==========================================

void gyroInit() {
  if (!IMU.begin_I2C()) {
    Serial.println("Failed to find IMU chip");
    while (1) { delay(10); }
  }

  Serial.println("IMU Found!");

  IMU_accel = IMU.getAccelerometerSensor();
  IMU_accel->printSensorDetails();

  IMU_gyro = IMU.getGyroSensor();
  IMU_gyro->printSensorDetails();

  calibrateIMU(3000);
  Serial.println("IMU calibrated!");
}

void calibrateIMU(int calibrateTime) {
  int iterations = 0;
  imuCalibrated = 0;
  ArduinoCloud.update();

  for (int i = 0; i < calibrateTime; i++) {
    sensors_event_t accel;
    sensors_event_t gyro;

    IMU_accel->getEvent(&accel);
    IMU_gyro->getEvent(&gyro);

    gyroXDrift += gyro.gyro.x;
    gyroYDrift += gyro.gyro.y;
    gyroZDrift += gyro.gyro.z;

    delay(1);
    iterations++;
  }

  gyroXDrift /= iterations;
  gyroYDrift /= iterations;
  gyroZDrift /= iterations;

  imuCalibrated = 1;
  ArduinoCloud.update();
}

float calculateAngles() {
  sensors_event_t accel;
  sensors_event_t gyro;

  IMU_accel->getEvent(&accel);
  IMU_gyro->getEvent(&gyro);

  accelX = accel.acceleration.x;
  accelY = accel.acceleration.y;
  accelZ = accel.acceleration.z;

  timeCurrent = millis();
  timeDelta = timeCurrent - timePrev;
  timePrev = timeCurrent;

  gyroX = (gyro.gyro.x - gyroXDrift) * (180 / M_PI);
  gyroY = (gyro.gyro.y - gyroYDrift) * (180 / M_PI);
  gyroZ = (gyro.gyro.z - gyroZDrift) * (180 / M_PI);

  accelPitch = atan2(accelZ, sqrt(accelX * accelX + accelY * accelY)) * (180 / M_PI);
  gyroPitch += gyroX / 1000 * timeDelta;

  kalmanFilter(kalmanPitch, kalmanPitchUncertainty, gyroX, accelPitch, accelUncertainty, gyroUncertainty, timeDelta);
  pitchAngle = kalmanPitch;

  //Serial.println(pitchAngle);
  return pitchAngle; 
}

void kalmanFilter(float &kalmanState, float &kalmanUncertainty, float kalmanInput, float kalmanMeasurement, float accelUncertainty, float gyroUncertainty, float timeStepMillis) {
  float kalmanGain;

  kalmanState = kalmanState + timeStepMillis / 1000 * kalmanInput; 
  kalmanUncertainty = kalmanUncertainty + pow((timeStepMillis / 1000 * gyroUncertainty), 2); 
  kalmanGain = kalmanUncertainty / (kalmanUncertainty + pow(accelUncertainty, 2)); 
  kalmanState = kalmanState + kalmanGain * (kalmanMeasurement - kalmanState); 
  kalmanUncertainty = (1 - kalmanGain) * kalmanUncertainty; 
}
