#include <WiFi.h>
#include <WebServer.h>
#include "motor.hpp"
#include "gyro.hpp"
#include "servo.hpp"

// web ip:  http://192.168.4.1 (port 80)

float IDEAL_ANGLE = -11.7;       // надо вычислить точнее!
float K_P = 40;
float K_I = 0;
float K_D = 0;
#define ANGLE_ERROR_FOR_INTEGRAL 10
#define DEAD_ZONE_OF_MOTORS 20
#define ALPHA_D 0.15
#define ALPHA_P 0.7

float current_angle = 0;

WebServer server(80);

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: sans-serif; text-align: center; margin-top: 20px; user-select: none; }
    input { width: 120px; font-size: 18px; text-align: center; margin: 8px 0; }
    button {
      width: 240px; height: 65px; font-size: 18px; font-weight: bold;
      color: white; background-color: #d9534f; border: none; border-radius: 10px;
      margin-top: 20px; cursor: pointer; touch-action: manipulation;
    }
    button:active { background-color: #a94442; transform: scale(0.98); }
  </style>
</head>
<body>
  <h2>PID</h2>
  <div>P: <span id="vp">40</span><br>
    <input type="number" step="any" value="40" onchange="upd('p', this.value)">
  </div>
  <div>I: <span id="vi">0</span><br>
    <input type="number" step="any" value="0" onchange="upd('i', this.value)">
  </div>
  <div>D: <span id="vd">0</span><br>
    <input type="number" step="any" value="0" onchange="upd('d', this.value)">
  </div>
  <div>Angle: <span id="va">-8</span><br>
    <input type="number" step="any" value="-11.7" onchange="upd('a', this.value)">
  </div>
  
  <button onclick="openLock()">В НУЛЬ (0°)</button>

  <h3 style="margin-top: 20px;">Current angle: <span id="cur">0</span></h3>
  <script>
    function upd(param, val) {
      document.getElementById('v' + param).innerText = val;
      fetch('/set?' + param + '=' + val);
    }
    function openLock() {
      fetch('/servo');
    }
    setInterval(() => {
      fetch('/angle').then(r => r.text()).then(t => document.getElementById('cur').innerText = t);
    }, 600);
  </script>
</body>
</html>
)rawliteral";

float GetSpeedFromAngle(float current_angle) {
    static float prev_angle = current_angle;
    static uint32_t prev_time = micros();
    static float deriv_comp = 0.0f;
    static float proport_comp = current_angle;


    float angle_error = IDEAL_ANGLE - current_angle;

    
    uint32_t now_time = micros();
    uint32_t d_t = now_time - prev_time;                                                                         // в микросекундах
    
    float now_deriv_comp = 0;
    if (d_t != 0) {
        now_deriv_comp = - K_D * ((current_angle - prev_angle) / d_t);
        prev_angle = current_angle;
        prev_time = now_time;
        
        deriv_comp = ALPHA_D * now_deriv_comp + (1 - ALPHA_D) * deriv_comp;
    }
    
    
    float now_proport_comp = K_P * angle_error;                                                                  // пропорциональная часть
    proport_comp = ALPHA_P * now_proport_comp + (1 - ALPHA_P) * proport_comp;                              //


    float motor_speed = proport_comp + deriv_comp;
    if (abs(motor_speed) < DEAD_ZONE_OF_MOTORS) {                                                                // если (|motor_speed| < DEAD_ZONE_OF_MOTORS), просто выключаем мотор, он всё равно не будет крутиться
        return 0;                                                                                                //
    }                                                                                                            //
    
    return motor_speed;
}

void setup() {
  Serial.begin(115200);

  WiFi.softAP("BalanceRobot", "12345678");
  server.on("/", []() {
    server.send(200, "text/html", index_html);
  });
  server.on("/set", []() {
    if (server.hasArg("p")) K_P = server.arg("p").toFloat();
    if (server.hasArg("i")) K_I = server.arg("i").toFloat();
    if (server.hasArg("d")) K_D = server.arg("d").toFloat();
    if (server.hasArg("a")) IDEAL_ANGLE = server.arg("a").toFloat();
    server.send(200, "text/plain", "OK");
  });
  server.on("/angle", []() {
    server.send(200, "text/plain", String(current_angle, 2));
  });
  server.on("/servo", []() {
    MoveServoToZero();
    server.send(200, "text/plain", "OK");
  });
  server.begin(); 
  
  SetupMotors();
  SetupServo();
  //SetupEncoders();
  gyroInit();
}

void loop() {
    server.handleClient();

    current_angle = calculateAngles();
    float motor_speed = GetSpeedFromAngle(current_angle);

    // На время 350 мс рывка сервопривода не дергаем моторы, чтобы не просаживать питание
    //if (IsServoActive()) {
    //    motor_speed = 0;
    //}

    Serial.print(current_angle);
    Serial.print(" ");
    Serial.println(motor_speed);

    delay(10);

    SetMotorPwm(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, &last_trend_left_motor, motor_speed);
    SetMotorPwm(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, motor_speed);

    UpdateServo(); // Отпустит серво ровно через 350 мс
}
