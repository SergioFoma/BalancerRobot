#include <WiFi.h>
#include <WebServer.h>
#include "motor.hpp"
#include "gyro.hpp"

// web ip:  http://192.168.4.1 (port 80)


float IDEAL_ANGLE = -8;       // надо вычислить точнее!
float K_P = 40;
float K_I = 0;
float K_D = 0;
#define DEAD_ZONE_OF_MOTORS 30

float current_angle = 0;

WebServer server(80);

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: sans-serif; text-align: center; margin-top: 30px; }
    input { width: 120px; font-size: 18px; text-align: center; margin: 10px 0; }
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
    <input type="number" step="any" value="-8" onchange="upd('a', this.value)">
  </div>
  <h3 style="margin-top: 25px;">Current angle: <span id="cur">0</span></h3>
  <script>
    function upd(param, val) {
      document.getElementById('v' + param).innerText = val;
      fetch('/set?' + param + '=' + val);
    }
    setInterval(() => {
      fetch('/angle').then(r => r.text()).then(t => document.getElementById('cur').innerText = t);
    }, 200);
  </script>
</body>
</html>
)rawliteral";



float GetSpeedFromAngle(float current_angle) {
    static float previos_angle_error = 0;
    static float d_t = 0;
    static float prev_time = millis();

    float angle_error = IDEAL_ANGLE - current_angle;
    
    float proportional_component = K_P * angle_error;
    
    float integral_component = 0;                                                                                         // временно

    float now_time = millis();
    float derivative_component = K_D * ((angle_error - previos_angle_error) / (now_time - prev_time));
    previos_angle_error = angle_error;
    prev_time = now_time;

    float motor_speed = (proportional_component + integral_component + derivative_component);                            // минус необходим из-за инверсии пинов моторов
    if (abs(motor_speed) < DEAD_ZONE_OF_MOTORS) {                                                                         // если (|motor_speed| < DEAD_ZONE_OF_MOTORS), просто выключаем мотор, он всё равно не будет крутиться
        return 0;                                                                                                         //
    }                                                                                                                     //
    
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
  server.begin(); 
  
  SetupMotors();
  //SetupEncoders();
  gyroInit();
}



void loop() {
    server.handleClient();

    current_angle = calculateAngles();
    float motor_speed = GetSpeedFromAngle(current_angle);

    Serial.print(current_angle);
    Serial.print(" ");
    Serial.println(motor_speed);

    delay(10);

    //SetMotorsPwm_2(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, motor_speed);

    SetMotorPwm(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, &last_trend_left_motor, motor_speed);                       // временно не motor_speed а ШИМ
    SetMotorPwm(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, motor_speed);                    //
    
    //SetMotorSpeed(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, Wire, enc1, motor_speed, last_trend_left_motor);
    //SetMotorSpeed(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, Wire1, enc2, motor_speed, last_trend_right_motor);
}
