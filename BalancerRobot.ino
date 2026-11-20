#include <WiFi.h>
#include <WebServer.h>
#include "motor.hpp"
#include "gyro.hpp"

#define LOOP_DEBUG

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
  <div>P: <span id="vp">60</span><br>
    <input type="number" step="any" value="60" onchange="upd('p', this.value)">
  </div>
  <div>I: <span id="vi">0</span><br>
    <input type="number" step="any" value="0" onchange="upd('i', this.value)">
  </div>
  <div>D: <span id="vd">20</span><br>
    <input type="number" step="any" value="20" onchange="upd('d', this.value)">
  </div>
  <div>Angle: <span id="va">-9.5</span><br>
    <input type="number" step="any" value="-9.5" onchange="upd('a', this.value)">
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
    static uint32_t prev_time_ms = millis();
    static bool first_call = true;

    float angle_error = IDEAL_ANGLE - current_angle;
    
    float proportional_component = K_P * angle_error;
    
    float integral_component = 0;                                                                                         // временно

    uint32_t now_ms = millis();
    uint32_t dt_ms = now_ms - prev_time_ms;                                                                               // целочисленно и корректно при переполнении millis()
    if (dt_ms == 0) dt_ms = 1;                                                                                            // защита от деления на 0 в derivative

    float derivative_component = 0;
    if (!first_call) {
        derivative_component = K_D * ((angle_error - previos_angle_error) / (float)dt_ms);
    }
    previos_angle_error = angle_error;
    prev_time_ms = now_ms;
    first_call = false;

    float motor_speed = (proportional_component + integral_component + derivative_component);                             // минус необходим из-за инверсии пинов моторов
    if (isnan(motor_speed) || isinf(motor_speed)) {                                                                       // 0 * inf = NaN и т.п.
        return 0;                                                                                                         //
    }                                                                                                                     //
    if (abs(motor_speed) < DEAD_ZONE_OF_MOTORS) {                                                                         // если (|motor_speed| < DEAD_ZONE_OF_MOTORS), просто выключаем мотор, он всё равно не будет крутиться
        return 0;                                                                                                         //
    }                                                                                                                     //
    
    return motor_speed;
}



// ==========================================
// ФОНОВАЯ ЗАДАЧА-«ПУЛЬС»
// ==========================================

#define ALIVE_PERIOD_MS 200
extern TaskHandle_t loopTaskHandle;

void AliveTask(void *parameter) {
    (void)parameter;
    for (;;) {
        Serial.printf("alive: loop state=%d, stack free=%u\n",
                      (loopTaskHandle != nullptr) ? (int)eTaskGetState(loopTaskHandle) : -1,
                      (loopTaskHandle != nullptr) ? (unsigned)uxTaskGetStackHighWaterMark(loopTaskHandle) : 0u);

        vTaskDelay(pdMS_TO_TICKS(ALIVE_PERIOD_MS));
    }
}



void setup() {
  Serial.begin(115200);

  // Отдельная задача на ядре 0, чтобы не мешать циклу балансировки на ядре 1
  xTaskCreatePinnedToCore(AliveTask, "alive", 2048, nullptr, 1, nullptr, 0);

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

  if (!gyroInit()) {
    Serial.println("[MAIN] Гироскоп не готов — движение запрещено");
    while (true) {
      delay(1000);
    }
  }

  enableLoopWDT();   // 5 с; loopTask сам «кормит» WDT перед каждым loop()
}



#define GYRO_STALE_MS 100          // нет данных дольше 100 мс — угол недостоверен
#define LOOP_DEBUG 0               // 1 — печатать метки этапов цикла (для поиска зависаний)

void StopMotors() {
    SetMotorPwm(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, &last_trend_left_motor, 0);
    SetMotorPwm(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, 0);
}

void loop() {
    server.handleClient();

#if LOOP_DEBUG
    Serial.println("calculate angles");
#endif
    current_angle = calculateAngles();

    // Если датчик перестал отвечать, ехать по устаревшему углу нельзя.
    if (gyroIsStale(GYRO_STALE_MS)) {
        StopMotors();

        static uint32_t last_stale_print_ms = 0;
        if (millis() - last_stale_print_ms >= 1000) {
            last_stale_print_ms = millis();
            Serial.printf("[MAIN] Нет данных гироскопа %lu мс — моторы остановлены\n",
                          (unsigned long)(millis() - gyroLastSampleMs()));
        }

        delay(10);
        return;
    }

#if LOOP_DEBUG
    Serial.println("get speed from angle");
#endif
    float motor_speed = GetSpeedFromAngle(current_angle);

    static uint32_t last_print_ms = 0;
    if (millis() - last_print_ms >= 50) {                       // 20 Гц, чтобы не забивать UART
        last_print_ms = millis();
        Serial.print(current_angle);
        Serial.print(" ");
        Serial.println(motor_speed);
    }

    //SetMotorsPwm_2(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, motor_speed);

#if LOOP_DEBUG
    Serial.println("Set motor 1 PWM");
#endif
    //SetMotorPwm(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, &last_trend_left_motor, motor_speed);                       // временно не motor_speed а ШИМ
#if LOOP_DEBUG
    Serial.println("Set motor 2 PWM");
#endif
    //SetMotorPwm(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, &last_trend_right_motor, motor_speed);                    //
    
    //SetMotorSpeed(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, Wire, enc1, motor_speed, last_trend_left_motor);
    //SetMotorSpeed(RIGHT_MOTOR_IN3, RIGHT_MOTOR_IN4, Wire1, enc2, motor_speed, last_trend_right_motor);

    delay(10);
}
