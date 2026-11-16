#pragma once
#include "settings.hpp"

//#define PIN_LED 2



extern int last_trend_left_motor;                                                     // пока не используем энкодеры, затем удалить
extern int last_trend_right_motor;                                                    //
extern int pwd;                                                                       //



// --- ОБЪЯВЛЕНИЯ ФУНКЦИЙ ---
void SetupMotors();
void SetMotorPwmDelay(int pin_in1, int pin_in2, int* ptr_last_trend, int pwm);
void SetMotorPwm(int pin_in1, int pin_in2, int* ptr_last_trend, int pwm);
void SetMotorsPwmDelay(int pin_in1, int pin_in2, int pin_in3, int pin_in4, int* ptr_last_trend, int pwm);
void SetMotorsPwm(int pin_in1, int pin_in2, int pin_in3, int pin_in4, int* ptr_last_trend, int pwm);
