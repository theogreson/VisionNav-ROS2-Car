#include <WiFi.h>
#define MQTT_MAX_PACKET_SIZE 256   // default 256 is usually fine, but the IMU JSON payload
                                   // pushes close to the old 128-byte limit on some
                                   // PubSubClient versions — set explicitly to be safe.
#include <PubSubClient.h>
#include <Wire.h>
#include "secrets.h"   // copy secrets.example.h to secrets.h and fill it in
// =====================================================
// WIFI CONFIG
// =====================================================
const char* WIFI_SSID = SECRET_WIFI_SSID;
const char* WIFI_PASSWORD = SECRET_WIFI_PASSWORD;
// Raspberry Pi IP
const char* MQTT_SERVER = SECRET_MQTT_SERVER;
const int MQTT_PORT = 1883;
const char* MQTT_TOPIC = "robot/cmd";
// New telemetry topics -> consumed by the web dashboard
const char* MQTT_TOPIC_ULTRASONIC = "robot/ultrasonic";
const char* MQTT_TOPIC_IMU        = "robot/imu";
// =====================================================
// MOTOR PINS (4-Wheel Drive Configuration)
// =====================================================
// --- Front Driver ---
#define FL_IN1 27
#define FL_IN2 26
#define FL_ENA 14
#define FR_IN3 25
#define FR_IN4 33
#define FR_ENB 12
// --- Rear Driver ---
#define RL_IN1 18
#define RL_IN2 19
#define RL_ENA 5
#define RR_IN3 21
#define RR_IN4 22
#define RR_ENB 23
// =====================================================
// MOTOR PARAMETERS
// =====================================================
#define DEADBAND 0.05f
#define FORWARD_SPEED 0.35f
#define TURN_SPEED    0.45f
#define FL_DIR  -1
#define FR_DIR  -1
#define RL_DIR  1
#define RR_DIR  1
// =====================================================
// HC-SR04
// =====================================================
#define TRIG_PIN 13
#define ECHO_PIN 15
// =====================================================
// MPU6050 (I2C)
// =====================================================
// GPIO21/22 are already used by RR_IN3/RR_IN4 (rear-right motor), so the
// default ESP32 I2C pins are unavailable — using alternate pins instead.
#define MPU_SDA_PIN 16
#define MPU_SCL_PIN 17
#define MPU_ADDR          0x68
#define MPU_REG_PWR_MGMT1 0x6B
#define MPU_REG_WHO_AM_I  0x75
#define MPU_REG_ACCEL_XOUT_H 0x3B
// Sensitivity for default full-scale ranges (+-2g accel, +-250 deg/s gyro)
#define MPU_ACCEL_LSB_PER_G   16384.0f
#define MPU_GYRO_LSB_PER_DPS  131.0f
bool mpu_ok = false;
float pitch_deg = 0.0f;
float roll_deg  = 0.0f;
float yaw_deg   = 0.0f;   // gyro-integrated only -> will drift, no magnetometer fusion
unsigned long last_imu_micros = 0;
// =====================================================
// GLOBAL OBJECTS
// =====================================================
WiFiClient espClient;
PubSubClient mqttClient(espClient);
bool obstacle_close = false;
unsigned long turn_start_time = 0;
bool is_turning = false;
bool turn_locked = false;
const float SAFE_TURN_SPEED = 0.25f;   // was 0.5 (too strong)
const int MAX_TURN_TIME = 600;         // ms (0.6s turn max)
// =====================================================
// MOTOR FUNCTIONS
// =====================================================
void execute_motor_drive(int in1, int in2, int en, float speed)
{
    speed = constrain(speed, -1.0f, 1.0f);
    int pwm = abs(speed) * 255;
    if (speed > DEADBAND)
    {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    }
    else if (speed < -DEADBAND)
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    }
    else
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
        pwm = 0;
    }
    ledcWrite(en, pwm);
}
void stopAllMotors() {
  execute_motor_drive(FL_IN1, FL_IN2, FL_ENA, 0);
  execute_motor_drive(FR_IN3, FR_IN4, FR_ENB, 0);
  execute_motor_drive(RL_IN1, RL_IN2, RL_ENA, 0);
  execute_motor_drive(RR_IN3, RR_IN4, RR_ENB, 0);
}
// ================= MECANUM KINEMATICS =================
void mecanumDrive(float lx, float ly, float az)
{
    // ---------------------------------------
    // Mecanum inverse kinematics
    // ---------------------------------------
    float speed_FL = lx - ly - az;
    float speed_FR = lx + ly + az;
    float speed_RL = lx + ly - az;
    float speed_RR = lx - ly + az;
    // ---------------------------------------
    // Normalize wheel speeds
    // ---------------------------------------
    float maxSpeed = max(
        max(abs(speed_FL), abs(speed_FR)),
        max(abs(speed_RL), abs(speed_RR)));
    if (maxSpeed > 1.0f)
    {
        speed_FL /= maxSpeed;
        speed_FR /= maxSpeed;
        speed_RL /= maxSpeed;
        speed_RR /= maxSpeed;
    }
    // ---------------------------------------
    // Apply direction calibration
    // ---------------------------------------
    speed_FL *= FL_DIR;
    speed_FR *= FR_DIR;
    speed_RL *= RL_DIR;
    speed_RR *= RR_DIR;
    // Global speed limit
    float speedLimit = FORWARD_SPEED;
    if (abs(ly) > 0.1f || abs(az) > 0.1f)
    {
        speedLimit = TURN_SPEED;
    }
    speed_FL *= speedLimit;
    speed_FR *= speedLimit;
    speed_RL *= speedLimit;
    speed_RR *= speedLimit;
    // ---------------------------------------
    // Speed calibration
    // ---------------------------------------
    // Left side unchanged
    speed_FL *= 1.00f;
    speed_RL *= 1.00f;
    // Right side slightly reduced
    speed_FR *= 0.945f;
    speed_RR *= 0.945f;
    // ---------------------------------------
    // Drive motors
    // ---------------------------------------
    execute_motor_drive(FL_IN1, FL_IN2, FL_ENA, speed_FL);
    execute_motor_drive(FR_IN3, FR_IN4, FR_ENB, speed_FR);
    execute_motor_drive(RL_IN1, RL_IN2, RL_ENA, speed_RL);
    execute_motor_drive(RR_IN3, RR_IN4, RR_ENB, speed_RR);
    Serial.printf(
        "FL:% .2f  FR:% .2f  RL:% .2f  RR:% .2f\n",
        speed_FL,
        speed_FR,
        speed_RL,
        speed_RR);
}
// =====================================================
// HC-SR04 DISTANCE
// =====================================================
float ultrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) {
    return 999.0;
  }
  return duration * 0.0343 / 2.0;
}
// =====================================================
// MPU6050 (raw I2C — no external library needed)
// =====================================================
bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_PWR_MGMT1);
  Wire.write(0x00);              // wake the sensor up out of sleep mode
  if (Wire.endTransmission() != 0) return false;
  delay(50);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 1, true) != 1) return false;
  uint8_t who = Wire.read();
  // MPU6050 usually reports 0x68; some clones/variants report 0x72 / 0x70.
  return (who == 0x68 || who == 0x72 || who == 0x70);
}

bool mpuReadRaw(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();          // skip TEMP_OUT_H/L
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

// Updates pitch_deg / roll_deg / yaw_deg globals. Returns false (and leaves
// the globals unchanged) if the sensor didn't respond this cycle.
bool updateOrientation(float &out_ax_g, float &out_ay_g, float &out_az_g) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) return false;

  float accel_x_g = ax / MPU_ACCEL_LSB_PER_G;
  float accel_y_g = ay / MPU_ACCEL_LSB_PER_G;
  float accel_z_g = az / MPU_ACCEL_LSB_PER_G;
  float gyro_z_dps = gz / MPU_GYRO_LSB_PER_DPS;

  // Accelerometer-derived pitch/roll (stable, but noisy under vibration —
  // fine for a rolling ground robot's tilt/incline sensing).
  pitch_deg = atan2(accel_y_g, sqrt(accel_x_g * accel_x_g + accel_z_g * accel_z_g)) * 180.0f / PI;
  roll_deg  = atan2(-accel_x_g, accel_z_g) * 180.0f / PI;

  // Yaw: gyro-only integration. There's no magnetometer on the MPU6050, so
  // this drifts over time — it's a relative heading, not a compass bearing.
  unsigned long now_micros = micros();
  if (last_imu_micros != 0) {
    float dt = (now_micros - last_imu_micros) / 1000000.0f;
    yaw_deg += gyro_z_dps * dt;
  }
  last_imu_micros = now_micros;

  out_ax_g = accel_x_g;
  out_ay_g = accel_y_g;
  out_az_g = accel_z_g;
  return true;
}
// =====================================================
// MQTT CALLBACK
// =====================================================
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (length == 0) return;
  char cmd = (char)payload[0];
  // reset turning state when new command arrives
  if (cmd == 'S' || cmd == 'F' || cmd == 'B') {
    is_turning = false;
  }
  Serial.print("Command Received: ");
  Serial.println(cmd);
  switch (cmd) {
    case 'F':
      if (!obstacle_close)
        mecanumDrive(1.0, 0.0, 0.0);
      else
        stopAllMotors();
      break;
    case 'B':
      if (!obstacle_close)
        mecanumDrive(-1.0, 0.0, 0.0);
      else
        stopAllMotors();
      break;
    case 'L':
      if (obstacle_close && !turn_locked) {
        if (!is_turning) {
          turn_start_time = millis();
          is_turning = true;
          mecanumDrive(0.0, -1.0, 0.0);
        }
        // stop after MAX_TURN_TIME
        if (millis() - turn_start_time < MAX_TURN_TIME) {
          mecanumDrive(0.0, -1.0, 0.0);
        } else {
          stopAllMotors();
        }
      } else {
        mecanumDrive(0.0, -0.6, 0.0);
      }
      break;
    case 'R':
      if (obstacle_close && !turn_locked) {
        if (!is_turning) {
          turn_start_time = millis();
          is_turning = true;
          mecanumDrive(0.0, 1.0, 0.0);
        }
        if (millis() - turn_start_time < MAX_TURN_TIME) {
          mecanumDrive(0.0, 1.0, 0.0);
        } else {
          stopAllMotors();
        }
      } else {
        mecanumDrive(0.0, 0.6, 0.0);
      }
      break;
    case 'S':
      stopAllMotors();
      break;
    default:
      stopAllMotors();
      break;
  }
}
// =====================================================
// WIFI
// =====================================================
void connectWiFi() {
  Serial.print("Connecting to WiFi ");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.println("WiFi Connected!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
}
// =====================================================
// MQTT
// =====================================================
void connectMQTT() {
  while (!mqttClient.connected()) {
    Serial.print("Attempting MQTT connection...");
    String clientId = "esp32-" + String(random(0xffff), HEX);
    if (mqttClient.connect(clientId.c_str())) {
      Serial.println("Connected!");
      mqttClient.subscribe(MQTT_TOPIC);
    } else {
      Serial.print("Failed, rc=");
      Serial.println(mqttClient.state());
      delay(2000);
    }
  }
}
// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  pinMode(FL_IN1, OUTPUT);
  pinMode(FL_IN2, OUTPUT);
  pinMode(FL_ENA, OUTPUT);
  pinMode(FR_IN3, OUTPUT);
  pinMode(FR_IN4, OUTPUT);
  pinMode(FR_ENB, OUTPUT);
  pinMode(RL_IN1, OUTPUT);
  pinMode(RL_IN2, OUTPUT);
  pinMode(RL_ENA, OUTPUT);
  pinMode(RR_IN3, OUTPUT);
  pinMode(RR_IN4, OUTPUT);
  pinMode(RR_ENB, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);   // SDA=16, SCL=17 (avoids RR motor pins 21/22)
  mpu_ok = mpuInit();
  if (mpu_ok) {
    Serial.println("MPU6050 detected on SDA=16 SCL=17");
  } else {
    Serial.println("MPU6050 not detected — robot/imu will not be published");
  }
  // PWM configuration (ESP32 Arduino core 3.x API)
  ledcAttach(FL_ENA, 1000, 8);
  ledcAttach(FR_ENB, 1000, 8);
  ledcAttach(RL_ENA, 1000, 8);
  ledcAttach(RR_ENB, 1000, 8);
  stopAllMotors();
  connectWiFi();
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(onMqttMessage);
  connectMQTT();
  Serial.println("Motor test starts");
  mecanumDrive(1.0, 0.0, 0.0);
  delay(3000);
  stopAllMotors();
  Serial.println("Motor test finished");
}
// =====================================================
// LOOP
// =====================================================
void loop() {
  if (!mqttClient.connected()) {
    connectMQTT();
  }
  mqttClient.loop();
  float d = ultrasonicDistance();
  obstacle_close = (d < 30.0);   // real-time update
  if (!obstacle_close) {
    turn_locked = false;
  }
  // reset turning state if time exceeded
  if (is_turning && (millis() - turn_start_time > MAX_TURN_TIME)) {
    stopAllMotors();
    is_turning = false;
    turn_locked = true;   // lock: turn finished
  }
  Serial.print("Ultrasonic: ");
  Serial.println(d);

  // ---------------------------------------------------
  // Publish telemetry for the web dashboard
  // ---------------------------------------------------
  if (mqttClient.connected()) {
    char ultraPayload[16];
    snprintf(ultraPayload, sizeof(ultraPayload), "%.1f", d);
    mqttClient.publish(MQTT_TOPIC_ULTRASONIC, ultraPayload);

    if (mpu_ok) {
      float ax_g, ay_g, az_g;
      if (updateOrientation(ax_g, ay_g, az_g)) {
        char imuPayload[128];
        snprintf(imuPayload, sizeof(imuPayload),
          "{\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f}",
          pitch_deg, roll_deg, yaw_deg, ax_g, ay_g, az_g);
        mqttClient.publish(MQTT_TOPIC_IMU, imuPayload);
      }
    }
  }

  delay(100);
}
