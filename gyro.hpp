#pragma once

// --- СТРУКТУРЫ ДАННЫХ ДАТЧИКА ---
struct Vector3 {
  float x, y, z; 
};

struct sensors_event_t {
  Vector3 acceleration;
  Vector3 gyro;
};

// Базовый класс сенсора
class Adafruit_Sensor {
public:
    virtual void getEvent(sensors_event_t* event) = 0;
    virtual void printSensorDetails() = 0;
    virtual ~Adafruit_Sensor() {}
};

// --- ОБЪЯВЛЕНИЯ ФУНКЦИЙ ---
void gyroInit();
void calibrateIMU(int calibrateTime);
float calculateAngles();
void kalmanFilter(float &kalmanState, float &kalmanUncertainty, float kalmanInput, float kalmanMeasurement, float accelUncertainty, float gyroUncertainty, float timeStepMillis);

// --- ЭКСПОРТИРУЕМЫЕ ПЕРЕМЕННЫЕ ---
extern float pitchAngle;
extern float kalmanPitch;
extern float accelPitch;
extern float gyroX, gyroY, gyroZ;
extern float accelX, accelY, accelZ;
extern float gyroXDrift, gyroYDrift, gyroZDrift;
extern float gyroPitch, gyroRoll, gyroYaw;
extern unsigned int timePrev, timeCurrent, timeDelta;
extern float kalmanPitchUncertainty;
extern float accelUncertainty;
extern float gyroUncertainty;
extern bool imuCalibrated;
