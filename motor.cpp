#include <Arduino.h>
#include "motor.hpp"



void SetupMotors() {
    dacDisable(LEFT_MOTOR_IN1);                                                       // явное отключение ЦАП для пинов моторов (переходим только на ШИМ)
    dacDisable(LEFT_MOTOR_IN2);                                                       //
    dacDisable(RIGHT_MOTOR_IN3);                                                      //
    dacDisable(RIGHT_MOTOR_IN4);                                                      //
    
    ledcAttach(LEFT_MOTOR_IN1, 20000, 8);                                              // инициализация пинов для управления моторами (ставь ~16000Гц для уменьшения скачков тока и тем самым ослабления помех в формуле LdI/dt)
    ledcAttach(LEFT_MOTOR_IN2, 20000, 8);                                              //
    ledcAttach(RIGHT_MOTOR_IN3, 20000, 8);                                             //
    ledcAttach(RIGHT_MOTOR_IN4, 20000, 8);                                             //
    
    ledcWrite(LEFT_MOTOR_IN1, LOW);                                                   // удаление возможного мусора из регистров (например после старой программы)
    ledcWrite(LEFT_MOTOR_IN2, LOW);                                                   //
    ledcWrite(RIGHT_MOTOR_IN3, LOW);                                                  //
    ledcWrite(RIGHT_MOTOR_IN4, LOW);                                                  //
    
    delay(100);                                                                       // подождем на всякий, кто знает эту ESP32...
}

void SetMotorPwmDelay(int pin_in1, int pin_in2, int* ptr_last_trend, int pwm) {
    int trend = (pwm > 0) - (pwm < 0);                                                // при помощи одной переменной кодируем информацию о направлении вращения (-1, 0, 1)

    if ((trend != *ptr_last_trend) && (trend != 0) && (*ptr_last_trend != 0)) {       // задержка при смене направления вращения (так написано в документации к драйверу MX1508)
        ledcWrite(pin_in1, 0);                                                        //
        ledcWrite(pin_in2, 0);                                                        //
        delay(3);                                                                     //
    }                                                                                 //

    if (pwm > 255)  pwm = 255;                                                        // защита от перелимита
    if (pwm < -255) pwm = -255;                                                       //

    if (trend < 0) {                                                                  // подаём ШИМ
        ledcWrite(pin_in1, 0);                                                        //
        ledcWrite(pin_in2, -pwm);                                                     //
    } else {                                                                          //
        ledcWrite(pin_in1, pwm);                                                      //
        ledcWrite(pin_in2, 0);                                                        //
    }                                                                                 //

    *ptr_last_trend = trend;                                                          // сохранение направления вращения на следующие вызовы
}

void SetMotorPwm(int pin_in1, int pin_in2, int* ptr_last_trend, int pwm) {
    static uint32_t pause_start[49] = {0};                                          // момент начала паузы, свой для каждого пина (GPIO 0..48)
    static bool     paused[49]      = {false};                                      // идёт ли пауза у этого мотора

    const int m = pin_in1;                                                          // "номер мотора" = его первый пин
    uint32_t now = millis();                                                        //

    if (pwm > 255)  pwm = 255;                                                      // защита от перелимита
    if (pwm < -255) pwm = -255;                                                     //

    if (paused[m]) {                                                                // у этого мотора идёт пауза при реверсе
        if (now - pause_start[m] < 3) {                                             // 3 мс ещё не прошли (вычитание корректно при переполнении millis())
            ledcWrite(pin_in1, 0);                                                  //
            ledcWrite(pin_in2, 0);                                                  //
            return;                                                                 // выходим сразу — программа не стоит
        }                                                                           //
        paused[m] = false;                                                          // пауза кончилась — едем дальше
    }                                                                               //

    int trend = (pwm > 0) - (pwm < 0);                                              // при помощи одной переменной кодируем информацию о направлении вращения (-1, 0, 1)

    if ((trend != *ptr_last_trend) && (trend != 0) && (*ptr_last_trend != 0)) {     // задержка при смене направления вращения (так написано в документации к драйверу MX1508)
        ledcWrite(pin_in1, 0);                                                      //
        ledcWrite(pin_in2, 0);                                                      //
        paused[m] = true;                                                           // вместо delay(3): запоминаем, что ждём, и когда начали
        pause_start[m] = now;                                                       //
        *ptr_last_trend = 0;                                                        //
        return;                                                                     //
    }                                                                               //

    if (trend < 0) {                                                                // подаём ШИМ
        ledcWrite(pin_in1, 0);                                                      //
        ledcWrite(pin_in2, -pwm);                                                   //
    } else {                                                                        //
        ledcWrite(pin_in1, pwm);                                                    //
        ledcWrite(pin_in2, 0);                                                      //
    }                                                                               //

    *ptr_last_trend = trend;                                                        // сохранение направления вращения на следующие вызовы
}

void SetMotorsPwmDelay(int pin_in1, int pin_in2, int pin_in3, int pin_in4, int* ptr_last_trend, int pwm) {
    int trend = (pwm > 0) - (pwm < 0);                                                // при помощи одной переменной кодируем информацию о направлении вращения (-1, 0, 1)

    if ((trend != *ptr_last_trend) && (trend != 0) && (*ptr_last_trend != 0)) {       // задержка при смене направления вращения (так написано в документации к драйверу MX1508)
        ledcWrite(pin_in1, 0);                                                        //
        ledcWrite(pin_in2, 0);                                                        //
        ledcWrite(pin_in3, 0);                                                        //
        ledcWrite(pin_in4, 0);                                                        //
        delay(3);                                                                     //
    }                                                                                 //

    if (pwm > 255)  pwm = 255;                                                        // защита от перелимита
    if (pwm < -255) pwm = -255;                                                       //

    if (trend < 0) {                                                                  // подаём ШИМ
        ledcWrite(pin_in1, 0);                                                        //
        ledcWrite(pin_in2, -pwm);                                                     //
        ledcWrite(pin_in3, 0);                                                        //
        ledcWrite(pin_in4, -pwm);                                                     //
    } else {                                                                          //
        ledcWrite(pin_in1, pwm);                                                      //
        ledcWrite(pin_in2, 0);                                                        //
        ledcWrite(pin_in3, pwm);                                                      //
        ledcWrite(pin_in4, 0);                                                        //
    }                                                                                 //

    *ptr_last_trend = trend;                                                          // сохранение направления вращения на следующие вызовы
}

void SetMotorsPwm(int pin_in1, int pin_in2, int pin_in3, int pin_in4, int* ptr_last_trend, int pwm) {
    static uint32_t pause_start[SOC_GPIO_PIN_COUNT] = {0};                          // момент начала паузы, свой для каждой пары моторов (индекс = pin_in1)
    static bool     paused[SOC_GPIO_PIN_COUNT]      = {false};                      // идёт ли пауза у этой пары

    const int m = pin_in1;                                                          // "номер пары" = её первый пин
    uint32_t now = millis();                                                        //

    if (pwm > 255)  pwm = 255;                                                      // защита от перелимита
    if (pwm < -255) pwm = -255;                                                     //

    if (paused[m]) {                                                                // у этой пары идёт пауза при реверсе
        if (now - pause_start[m] < 3) {                                             // 3 мс ещё не прошли (вычитание корректно при переполнении millis())
            ledcWrite(pin_in1, 0);                                                  //
            ledcWrite(pin_in2, 0);                                                  //
            ledcWrite(pin_in3, 0);                                                  //
            ledcWrite(pin_in4, 0);                                                  //
            return;                                                                 // выходим сразу — программа не стоит
        }                                                                           //
        paused[m] = false;                                                          // пауза кончилась — едем дальше
    }                                                                               //

    int trend = (pwm > 0) - (pwm < 0);                                              // при помощи одной переменной кодируем информацию о направлении вращения (-1, 0, 1)

    if ((trend != *ptr_last_trend) && (trend != 0) && (*ptr_last_trend != 0)) {     // задержка при смене направления вращения (так написано в документации к драйверу MX1508)
        ledcWrite(pin_in1, 0);                                                      //
        ledcWrite(pin_in2, 0);                                                      //
        ledcWrite(pin_in3, 0);                                                      //
        ledcWrite(pin_in4, 0);                                                      //
        paused[m] = true;                                                           // вместо delay(3): запоминаем, что ждём, и когда начали
        pause_start[m] = now;                                                       //
        *ptr_last_trend = 0;                                                        //
        return;                                                                     //
    }                                                                               //

    if (trend < 0) {                                                                // подаём ШИМ
        ledcWrite(pin_in1, 0);                                                      //
        ledcWrite(pin_in2, -pwm);                                                   //
        ledcWrite(pin_in3, 0);                                                      //
        ledcWrite(pin_in4, -pwm);                                                   //
    } else {                                                                        //
        ledcWrite(pin_in1, pwm);                                                    //
        ledcWrite(pin_in2, 0);                                                      //
        ledcWrite(pin_in3, pwm);                                                    //
        ledcWrite(pin_in4, 0);                                                      //
    }                                                                               //

    *ptr_last_trend = trend;                                                        // сохранение направления вращения на следующие вызовы
}
