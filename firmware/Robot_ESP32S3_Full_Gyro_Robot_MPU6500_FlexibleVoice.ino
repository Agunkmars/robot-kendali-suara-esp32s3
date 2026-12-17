#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "VL53L0X.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/*
  ROBOT ESP32-S3 CAM OV3660 + 2WD + MX1508 + OLED + MPU6500 + VL53L0X

  Voice flow:
    MIT SpeechRecognizer -> Web1.UriEncode(result)
    GET /action?go=voice&text=<encoded recognized phrase>
    Examples: "kanan", "belok kiri 45 derajat", "balik kanan"
    ESP32 parses direction + angle, then controls turn using MPU6500 yaw.
    Defaults: left/right = 90 degrees; any U-turn phrase = 180 degrees.

  Direct angle flow:
    GET /action?go=turn&dir=kanan&angle=45

  Legacy commands remain supported:
    /action?go=maju|mundur|berhenti|kiri|kanan|balikkiri|balikkanan|ping

  Obstacle flow:
    VL53L0X detects close obstacle -> motorStop()
    If command MUNDUR arrives while status is OBSTACLE, reverse only until CLEAR.
    If command MUNDUR arrives while status is CLEAR, reverse manually until BERHENTI.
    GET /event -> OBSTACLE / CLEAR / SENSOR_ERROR
    GET /test_obstacle?state=1|0 is retained for MIT test button only.

  IMPORTANT:
  - Install libraries: WiFiManager, Pololu VL53L0X, Adafruit GFX,
    Adafruit SSD1306. ESP32 camera library is part of ESP32 board support.
  - MPU6050 is read directly over I2C; no MPU library required.
  - Calibrate gyro while robot is completely still after power-up.
  - Turn accuracy needs tuning on the real robot; MPU6050 has gyro drift
    and there are no wheel encoders in this build.
*/

// ---------------------------
// WIFI MANAGER
// ---------------------------
const char *CONFIG_AP_NAME = "ROBOT-SETUP";
const char *CONFIG_AP_PASSWORD = "GantiPasswordAP"; // ganti dengan password sendiri
WiFiManager wifiManager;

// ---------------------------
// GPIO MOTOR MX1508 (dipertahankan dari program sebelumnya)
// Motor kiri: GPIO 1/2; motor kanan: GPIO 41/42
// ---------------------------
static constexpr uint8_t MOTOR_L_IN1 = 1;
static constexpr uint8_t MOTOR_L_IN2 = 2;
static constexpr uint8_t MOTOR_R_IN1 = 41;
static constexpr uint8_t MOTOR_R_IN2 = 42;
static constexpr uint32_t MOTOR_PWM_FREQ = 15000;
static constexpr uint8_t MOTOR_PWM_BITS = 8;
// LEDC channel 0 dipakai clock kamera (config.ledc_channel=LEDC_CHANNEL_0).
// Motor menggunakan channel 1-4 supaya tidak berbenturan dengan XCLK kamera.
static constexpr uint8_t PWM_CH_L1 = 1;
static constexpr uint8_t PWM_CH_L2 = 2;
static constexpr uint8_t PWM_CH_R1 = 3;
static constexpr uint8_t PWM_CH_R2 = 4;
static bool motorPwmReady = false;
static constexpr uint8_t DRIVE_PWM = 255;

// ---------------------------
// I2C SENSOR + OLED
// Pastikan GPIO14 dan GPIO21 tersedia pada header board Anda.
// Kamera tetap menggunakan SCCB GPIO4/GPIO5.
// ---------------------------
static constexpr uint8_t I2C_SDA_PIN = 14;
static constexpr uint8_t I2C_SCL_PIN = 21;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t OLED_ADDR = 0x3C;
static constexpr uint8_t OLED_WIDTH = 128;
static constexpr uint8_t OLED_HEIGHT = 64;

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
VL53L0X vl53;
static bool oledReady = false;
static bool mpuReady = false;
static bool distanceSensorReady = false;
static bool cameraReady = false;
static volatile bool distanceSensorFault = false;
static volatile int8_t testObstacleOverride = -1; // -1=otomatis, 1=simulasi obstacle

// ---------------------------
// JARAK HALANGAN
// Ambang awal 220mm supaya ada ruang untuk waktu berhenti motor.
// CLEAR memakai hysteresis 260mm agar status tidak berkedip.
// Sesuaikan setelah uji jarak fisik dari bagian depan robot.
// ---------------------------
static constexpr uint16_t OBSTACLE_STOP_MM = 300;
static constexpr uint16_t OBSTACLE_CLEAR_MM = 300;
static constexpr uint8_t OBSTACLE_CONFIRM_COUNT = 3;
static constexpr uint32_t DISTANCE_READ_INTERVAL_MS = 65;
static volatile int32_t lastDistanceMm = -1;
static uint8_t closeReadCount = 0;
static uint8_t clearReadCount = 0;
static uint8_t timeoutReadCount = 0;
static uint8_t goodReadCount = 0;

// ---------------------------
// MPU6050 GYRO
// Gyro FS=+-250 dps -> 131 LSB/(degree/second)
// Jika papan MPU dipasang datar, chip menghadap atas, Z tegak lurus lantai,
// biasanya GYRO_YAW_SIGN=+1. Uji arah putaran sebelum roda menyentuh lantai.
// ---------------------------
static constexpr float MPU_GYRO_SENSITIVITY = 131.0f;
static constexpr float GYRO_YAW_SIGN = 1.0f; // ubah ke -1 jika arah yaw terbaca terbalik
static constexpr uint16_t MPU_CALIBRATION_SAMPLES = 500;
static constexpr float GYRO_DEADBAND_DPS = 0.8f;
static float gyroZBiasRaw = 0.0f;

// ---------------------------
// KONTROL SUDUT GYRO
// ---------------------------
static constexpr float TURN_TOLERANCE_DEG = 2.5f;
static constexpr uint8_t TURN_STABLE_SAMPLES = 5;
static constexpr uint8_t TURN_PWM_FAST = 200;
static constexpr uint8_t TURN_PWM_MEDIUM = 180;
static constexpr uint8_t TURN_PWM_SLOW = 150;
static constexpr uint8_t TURN_PWM_FINE = 150;
static constexpr uint16_t TURN_MIN_DEG = 10;
static constexpr uint16_t TURN_MAX_DEG = 180;

struct TurnState {
  bool active = false;
  float targetDeg = 0.0f;     // kiri positif, kanan negatif
  float currentDeg = 0.0f;
  uint32_t startMs = 0;
  uint32_t lastMicros = 0;
  uint32_t lastLogMs = 0;
  uint32_t timeoutMs = 0;
  uint8_t stableCount = 0;
  uint8_t gyroReadErrors = 0;
  uint8_t lastPwm = 0;
};
static TurnState turnState;
static SemaphoreHandle_t motorMutex = nullptr;
static volatile bool motorIsRunning = false;
// true hanya ketika perintah MUNDUR diterima saat OBSTACLE sudah terkonfirmasi.
// Dalam mode ini motor mundur otomatis berhenti setelah sensor mengonfirmasi CLEAR.
static volatile bool retreatUntilClear = false;

// ---------------------------
// STATUS HALANGAN
// ---------------------------
static portMUX_TYPE obstacleMux = portMUX_INITIALIZER_UNLOCKED;
static bool obstacleDetected = false;

bool getObstacleDetected() {
  bool value;
  portENTER_CRITICAL(&obstacleMux);
  value = obstacleDetected;
  portEXIT_CRITICAL(&obstacleMux);
  return value;
}

// ---------------------------
// CAMERA PINS OV3660 (sesuai sketch proyek)
// ---------------------------
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM     4
#define SIOC_GPIO_NUM     5
#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM       8
#define Y3_GPIO_NUM       9
#define Y2_GPIO_NUM       11
#define VSYNC_GPIO_NUM    6
#define HREF_GPIO_NUM     7
#define PCLK_GPIO_NUM     13

// ---------------------------
// SERVER KAMERA + SHARED FRAME CACHE
// Gunakan app_httpd.cpp dari paket ini; jangan campur dengan app_httpd lama.
// ---------------------------
extern httpd_handle_t camera_httpd;
void startCameraServer();
bool cameraFrameCachePublish(const uint8_t *jpeg, size_t length,
                             uint16_t width, uint16_t height,
                             uint32_t timestampSec, uint32_t timestampUsec);
static TaskHandle_t cameraTaskHandle = nullptr;
static constexpr uint32_t CAMERA_PERIOD_MS = 120;

// ---------------------------
// FUNGSI PROTOTYPE
// ---------------------------
void motorStop();
bool motorForward();
bool motorBackward();
bool startGyroTurn(bool turnLeft, uint16_t angleDeg);
void setObstacleDetected(bool detected);
void registerActionHandlers();

// ===========================================================
// MOTOR LOW LEVEL
// ===========================================================
static void writeMotorPWM(uint8_t l1, uint8_t l2, uint8_t r1, uint8_t r2) {
  if (!motorPwmReady) {
    digitalWrite(MOTOR_L_IN1, LOW);
    digitalWrite(MOTOR_L_IN2, LOW);
    digitalWrite(MOTOR_R_IN1, LOW);
    digitalWrite(MOTOR_R_IN2, LOW);
    return;
  }
  ledcWrite(MOTOR_L_IN1, l1);
  ledcWrite(MOTOR_L_IN2, l2);
  ledcWrite(MOTOR_R_IN1, r1);
  ledcWrite(MOTOR_R_IN2, r2);
}

static void stopMotorLocked() {
  turnState.active = false;
  motorIsRunning = false;
  retreatUntilClear = false;
  writeMotorPWM(0, 0, 0, 0);
}

static void driveTurnLeftPWM(uint8_t pwm) {
  // Sesuai pola motorLeft() pada sketch sebelumnya.
  writeMotorPWM(0, pwm, pwm, 0);
  motorIsRunning = true;
}

static void driveTurnRightPWM(uint8_t pwm) {
  // Sesuai pola motorRight() pada sketch sebelumnya.
  writeMotorPWM(pwm, 0, 0, pwm);
  motorIsRunning = true;
}

void motorStop() {
  if (motorMutex) xSemaphoreTake(motorMutex, portMAX_DELAY);
  stopMotorLocked();
  if (motorMutex) xSemaphoreGive(motorMutex);
  Serial.println("MOTOR STOP");
}

bool motorForward() {
  if (!motorPwmReady) {
    motorStop();
    Serial.println("MAJU DITOLAK: PWM MX1508 BELUM SIAP");
    return false;
  }
  if (getObstacleDetected()) {
    motorStop();
    Serial.println("MAJU DITOLAK: HALANGAN TERDETEKSI");
    return false;
  }
  if (!distanceSensorReady || distanceSensorFault) {
    motorStop();
    Serial.println("MAJU DITOLAK: SENSOR JARAK BELUM SIAP / ERROR");
    return false;
  }

  if (motorMutex) xSemaphoreTake(motorMutex, portMAX_DELAY);
  turnState.active = false;
  retreatUntilClear = false; // perintah MAJU menggantikan mode mundur otomatis
  writeMotorPWM(DRIVE_PWM, 0, DRIVE_PWM, 0);
  motorIsRunning = true;
  if (motorMutex) xSemaphoreGive(motorMutex);
  Serial.println("MOTOR MAJU");
  return true;
}

bool motorBackward() {
  if (!motorPwmReady) {
    motorStop();
    Serial.println("MUNDUR DITOLAK: PWM MX1508 BELUM SIAP");
    return false;
  }

  // Mode ditentukan dari status sensor saat perintah MUNDUR diterima:
  // OBSTACLE = mundur otomatis sampai CLEAR; CLEAR = mundur manual sampai STOP.
  const bool obstacleAtCommand = getObstacleDetected();

  if (obstacleAtCommand && (!distanceSensorReady || distanceSensorFault)) {
    motorStop();
    Serial.println("MUNDUR OTOMATIS DITOLAK: SENSOR JARAK TIDAK SIAP / ERROR");
    return false;
  }

  if (motorMutex) xSemaphoreTake(motorMutex, portMAX_DELAY);
  turnState.active = false;
  retreatUntilClear = obstacleAtCommand;
  writeMotorPWM(0, DRIVE_PWM, 0, DRIVE_PWM);
  motorIsRunning = true;
  if (motorMutex) xSemaphoreGive(motorMutex);

  if (obstacleAtCommand) {
    Serial.println("MUNDUR OTOMATIS: MENJAUH DARI HALANGAN SAMPAI JARAK AMAN");
    // Cegah motor terus mundur bila sensor berubah menjadi CLEAR tepat
    // di antara pemeriksaan status dan motor mulai bergerak.
    if (!getObstacleDetected()) {
      motorStop();
      Serial.println("JARAK SUDAH AMAN -> MOTOR STOP");
    }
  } else {
    Serial.println("MUNDUR MANUAL: BERGERAK SAMPAI ADA PERINTAH BERHENTI");
  }
  return true;
}

bool startGyroTurn(bool turnLeft, uint16_t angleDeg) {
  if (!motorPwmReady) {
    Serial.println("BELOK DITOLAK: PWM MX1508 BELUM SIAP");
    return false;
  }
  if (!mpuReady) {
    Serial.println("BELOK DITOLAK: IMU GYRO TIDAK SIAP");
    return false;
  }
  if (angleDeg < TURN_MIN_DEG || angleDeg > TURN_MAX_DEG) {
    Serial.printf("SUDUT TIDAK VALID: %u (batas %u-%u)\n",
                  angleDeg, TURN_MIN_DEG, TURN_MAX_DEG);
    return false;
  }

  if (motorMutex) xSemaphoreTake(motorMutex, portMAX_DELAY);
  retreatUntilClear = false; // perintah BELOK menggantikan mode mundur otomatis
  turnState.active = true;
  turnState.targetDeg = turnLeft ? (float)angleDeg : -(float)angleDeg;
  turnState.currentDeg = 0.0f;
  turnState.startMs = millis();
  turnState.lastMicros = micros();
  turnState.lastLogMs = 0;
  turnState.timeoutMs = 2500UL + ((uint32_t)angleDeg * 35UL);
  turnState.stableCount = 0;
  turnState.gyroReadErrors = 0;
  turnState.lastPwm = TURN_PWM_FAST;

  if (turnLeft) driveTurnLeftPWM(TURN_PWM_FAST);
  else driveTurnRightPWM(TURN_PWM_FAST);
  if (motorMutex) xSemaphoreGive(motorMutex);

  Serial.printf("GYRO TURN DIMULAI: %s %u derajat\n",
                turnLeft ? "KIRI" : "KANAN", angleDeg);
  return true;
}

// ===========================================================
// MPU6050 LOW LEVEL I2C
// ===========================================================
static bool mpuWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool mpuReadRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1, (uint8_t)true) != 1) return false;
  value = Wire.read();
  return true;
}

static bool mpuReadGyroZ(int16_t &gyroZ) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x47); // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)2, (uint8_t)true) != 2) return false;
  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();
  gyroZ = (int16_t)((highByte << 8) | lowByte);
  return true;
}

static bool initializeAndCalibrateMPU6050() {
  uint8_t whoAmI = 0;

  // MPU6050 umumnya mengembalikan 0x68, sedangkan MPU6500 mengembalikan 0x70.
  // Keduanya memakai alamat I2C 0x68 pada konfigurasi modul yang umum.
  if (!mpuReadRegister(0x75, whoAmI)) {
    Serial.println("GAGAL MEMBACA WHO_AM_I IMU DI ALAMAT I2C 0x68");
    return false;
  }

  if (whoAmI != 0x68 && whoAmI != 0x69 && whoAmI != 0x70) {
    Serial.printf("IDENTITAS IMU TIDAK DIKENALI. WHO_AM_I=0x%02X\n", whoAmI);
    return false;
  }

  if (whoAmI == 0x70) {
    Serial.println("IMU DIKENALI: MPU6500 (WHO_AM_I=0x70)");
  } else {
    Serial.printf("IMU DIKENALI: MPU6050/kompatibel (WHO_AM_I=0x%02X)\n", whoAmI);
  }

  // Register konfigurasi ini digunakan oleh MPU6050 dan MPU6500:
  // gyro +-250 dps, accelerometer +-2g, DLPF aktif, sample rate 200 Hz.
  if (!mpuWriteRegister(0x6B, 0x00)) return false; // PWR_MGMT_1: bangunkan sensor
  delay(100);
  if (!mpuWriteRegister(0x1A, 0x03)) return false; // CONFIG: DLPF
  if (!mpuWriteRegister(0x1B, 0x00)) return false; // GYRO_CONFIG: +-250 dps
  if (!mpuWriteRegister(0x1C, 0x00)) return false; // ACCEL_CONFIG: +-2g
  if (!mpuWriteRegister(0x19, 0x04)) return false; // sample rate 200 Hz ketika DLPF aktif
  delay(100);

  Serial.println("KALIBRASI GYRO: JANGAN GERAKKAN ROBOT...");
  int64_t sum = 0;
  uint16_t count = 0;
  for (uint16_t i = 0; i < MPU_CALIBRATION_SAMPLES; i++) {
    int16_t gz = 0;
    if (mpuReadGyroZ(gz)) {
      sum += gz;
      count++;
    }
    delay(3);
  }
  if (count < MPU_CALIBRATION_SAMPLES * 0.8f) {
    Serial.println("KALIBRASI GYRO GAGAL: DATA I2C TIDAK STABIL");
    return false;
  }

  gyroZBiasRaw = (float)sum / (float)count;
  Serial.printf("IMU GYRO SIAP. BIAS Z=%.2f LSB\n", gyroZBiasRaw);
  Serial.println("CATATAN: robot harus diam ketika kalibrasi selesai.");
  return true;
}

// ===========================================================
// UPDATE TURN CLOSED-LOOP BERBASIS GYRO
// ===========================================================
static void updateGyroTurn() {
  if (!motorMutex) return;
  xSemaphoreTake(motorMutex, portMAX_DELAY);

  if (!turnState.active) {
    xSemaphoreGive(motorMutex);
    return;
  }

  int16_t rawGz = 0;
  if (!mpuReadGyroZ(rawGz)) {
    turnState.gyroReadErrors++;
    if (turnState.gyroReadErrors >= 8) {
      Serial.println("GYRO ERROR SAAT BELOK - MOTOR STOP");
      stopMotorLocked();
    }
    xSemaphoreGive(motorMutex);
    return;
  }
  turnState.gyroReadErrors = 0;

  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - turnState.lastMicros;
  turnState.lastMicros = nowUs;
  const float dt = (float)elapsedUs / 1000000.0f;

  if (dt > 0.0f && dt < 0.12f) {
    float rateDps = ((float)rawGz - gyroZBiasRaw) / MPU_GYRO_SENSITIVITY;
    rateDps *= GYRO_YAW_SIGN;
    if (fabsf(rateDps) < GYRO_DEADBAND_DPS) rateDps = 0.0f;
    turnState.currentDeg += rateDps * dt;
  }

  const float errorDeg = turnState.targetDeg - turnState.currentDeg;
  const float absError = fabsf(errorDeg);

  if (absError <= TURN_TOLERANCE_DEG) {
    if (turnState.stableCount < 255) turnState.stableCount++;

    // Saat sudah masuk toleransi, matikan PWM sementara (coast) agar motor
    // tidak terus mendorong melewati target. Jika yaw keluar dari toleransi,
    // kontrol akan mengoreksi arah pada iterasi berikutnya.
    writeMotorPWM(0, 0, 0, 0);

    if (turnState.stableCount >= TURN_STABLE_SAMPLES) {
      Serial.printf("TARGET SUDUT TERCAPAI: target=%.1f actual=%.1f\n",
                    turnState.targetDeg, turnState.currentDeg);
      stopMotorLocked();
      xSemaphoreGive(motorMutex);
      return;
    }

    xSemaphoreGive(motorMutex);
    return;
  } else {
    turnState.stableCount = 0;
  }

  if (millis() - turnState.startMs > turnState.timeoutMs) {
    Serial.printf("TURN TIMEOUT - MOTOR STOP. target=%.1f actual=%.1f error=%.1f\n",
                  turnState.targetDeg, turnState.currentDeg, errorDeg);
    stopMotorLocked();
    xSemaphoreGive(motorMutex);
    return;
  }

  uint8_t pwm;
  if (absError > 45.0f) pwm = TURN_PWM_FAST;
  else if (absError > 18.0f) pwm = TURN_PWM_MEDIUM;
  else if (absError > 7.0f) pwm = TURN_PWM_SLOW;
  else pwm = TURN_PWM_FINE;

  // Error positif perlu putar kiri, error negatif perlu putar kanan.
  // Jika sudut terlewati, arah koreksi berbalik otomatis.
  if (errorDeg > 0.0f) driveTurnLeftPWM(pwm);
  else driveTurnRightPWM(pwm);
  turnState.lastPwm = pwm;

  if (millis() - turnState.lastLogMs >= 250) {
    turnState.lastLogMs = millis();
    Serial.printf("GYRO TURN target=%.1f measured=%.1f error=%.1f pwm=%u\n",
                  turnState.targetDeg, turnState.currentDeg, errorDeg, pwm);
  }

  xSemaphoreGive(motorMutex);
}

// ===========================================================
// VL53L0X DISTANCE SENSOR + OBSTACLE STATE
// ===========================================================
void setObstacleDetected(bool detected) {
  bool changed;
  portENTER_CRITICAL(&obstacleMux);
  changed = (obstacleDetected != detected);
  obstacleDetected = detected;
  portEXIT_CRITICAL(&obstacleMux);

  if (detected && changed) {
    // Saat halangan baru terkonfirmasi, hentikan gerakan yang sedang berjalan.
    // Pengguna dapat memberi perintah MUNDUR; perintah itu kemudian masuk
    // mode mundur otomatis karena status OBSTACLE sedang aktif.
    motorStop();
    Serial.println("OBSTACLE TERDETEKSI -> MOTOR STOP; PERINTAH MUNDUR BERIKUTNYA AKAN MENJAUH SAMPAI AMAN");
  } else if (!detected && changed) {
    Serial.println("OBSTACLE CLEAR");
    // Hanya mode mundur yang dimulai saat OBSTACLE aktif yang berhenti otomatis.
    // Mundur manual tidak berhenti karena status CLEAR.
    if (retreatUntilClear) {
      motorStop();
      Serial.println("JARAK AMAN TERKONFIRMASI -> MUNDUR OTOMATIS SELESAI");
    }
  }
}

static bool initializeVL53L0X() {
  vl53.setBus(&Wire);
  vl53.setTimeout(120);
  if (!vl53.init()) {
    Serial.println("VL53L0X TIDAK TERDETEKSI. MAJU AKAN DINONAKTIFKAN.");
    return false;
  }
  vl53.setSignalRateLimit(0.25);
  vl53.setMeasurementTimingBudget(33000);
  vl53.startContinuous(50);
  Serial.println("VL53L0X SIAP - PENGUKURAN KONTINU 50ms");
  return true;
}

static void updateDistanceSensor() {
  if (!distanceSensorReady) return;
  if (testObstacleOverride == 1) {
    setObstacleDetected(true);
    return;
  }
  static uint32_t lastReadMs = 0;
  static uint32_t lastLogMs = 0;
  const uint32_t now = millis();
  if (now - lastReadMs < DISTANCE_READ_INTERVAL_MS) return;
  lastReadMs = now;

  const uint16_t mm = vl53.readRangeContinuousMillimeters();
  const bool timedOut = vl53.timeoutOccurred();

  if (timedOut || mm == 65535) {
    if (timeoutReadCount < 255) timeoutReadCount++;
    goodReadCount = 0;
    if (timeoutReadCount >= 5 && !distanceSensorFault) {
      distanceSensorFault = true;
      Serial.println("VL53L0X ERROR BERULANG - MOTOR STOP");
      motorStop();
    }
    return;
  }

  timeoutReadCount = 0;
  if (goodReadCount < 5) goodReadCount++;
  if (distanceSensorFault && goodReadCount >= 3) {
    distanceSensorFault = false;
    Serial.println("VL53L0X KEMBALI NORMAL - MOTOR TETAP STOP SAMPAI ADA PERINTAH BARU");
  }

  lastDistanceMm = (int32_t)mm;

  if (mm <= OBSTACLE_STOP_MM) {
    if (closeReadCount < 255) closeReadCount++;
    clearReadCount = 0;
  } else if (mm >= OBSTACLE_CLEAR_MM || mm > 2000) {
    if (clearReadCount < 255) clearReadCount++;
    closeReadCount = 0;
  } else {
    // Zona hysteresis: pertahankan status sebelumnya.
    closeReadCount = 0;
    clearReadCount = 0;
  }

  if (closeReadCount >= OBSTACLE_CONFIRM_COUNT && !getObstacleDetected()) {
    setObstacleDetected(true);
    closeReadCount = 0;
  }
  if (clearReadCount >= OBSTACLE_CONFIRM_COUNT && getObstacleDetected()) {
    setObstacleDetected(false);
    clearReadCount = 0;
  }

  if (now - lastLogMs >= 1000) {
    lastLogMs = now;
    Serial.printf("VL53L0X: %u mm (%u.%u cm) | status=%s\n",
                  mm, mm / 10, mm % 10,
                  getObstacleDetected() ? "OBSTACLE" : "CLEAR");
  }
}

// ===========================================================
// OLED STATUS
// ===========================================================
static void updateOLED() {
  if (!oledReady) return;
  static uint32_t lastUpdate = 0;
  if (millis() - lastUpdate < 250) return;
  lastUpdate = millis();

  bool isTurning;
  float target;
  float actual;
  if (motorMutex) xSemaphoreTake(motorMutex, portMAX_DELAY);
  isTurning = turnState.active;
  target = turnState.targetDeg;
  actual = turnState.currentDeg;
  if (motorMutex) xSemaphoreGive(motorMutex);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("ROBOT ESP32-S3"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(0, 14);
  display.print(F("Jarak: "));
  if (lastDistanceMm >= 0) {
    display.print((float)lastDistanceMm / 10.0f, 1);
    display.println(F(" cm"));
  } else {
    display.println(F("--"));
  }
  display.setCursor(0, 27);
  if (distanceSensorFault || !distanceSensorReady) {
    display.println(F("SENSOR JARAK ERROR"));
  } else if (getObstacleDetected()) {
    display.println(F("HALANGAN - STOP"));
  } else {
    display.println(F("JALUR AMAN"));
  }
  display.setCursor(0, 40);
  if (isTurning) {
    display.print(F("Turn target: "));
    display.print(target, 0);
    display.println(F(" deg"));
    display.setCursor(0, 53);
    display.print(F("Actual: "));
    display.print(actual, 1);
    display.println(F(" deg"));
  } else if (motorIsRunning) {
    display.println(F("MOTOR BERGERAK"));
  } else {
    display.println(F("MOTOR BERHENTI"));
  }
  display.display();
}

// ===========================================================
// CAMERA SINGLE CAPTURE OWNER + SHARED JPEG CACHE
// ===========================================================
static void cameraCaptureTask(void *parameter) {
  uint32_t frameErrors = 0;
  for (;;) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      if (++frameErrors % 10 == 0) Serial.println("KAMERA: gagal mengambil frame (berulang)");
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    if (fb->format == PIXFORMAT_JPEG) {
      cameraFrameCachePublish(fb->buf, fb->len, fb->width, fb->height,
                              (uint32_t)fb->timestamp.tv_sec,
                              (uint32_t)fb->timestamp.tv_usec);
    }
    esp_camera_fb_return(fb);
    vTaskDelay(pdMS_TO_TICKS(CAMERA_PERIOD_MS));
  }
}

// ===========================================================
// WIFI MANAGER
// ===========================================================
void configModeCallback(WiFiManager *manager) {
  Serial.println("PORTAL KONFIGURASI WIFI AKTIF");
  Serial.print("Hotspot: ");
  Serial.println(manager->getConfigPortalSSID());
  Serial.print("Alamat portal: http://");
  Serial.println(WiFi.softAPIP());
}

static bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  wifiManager.setDebugOutput(true);
  wifiManager.setConnectTimeout(20);
  wifiManager.setConfigPortalTimeout(0);
  wifiManager.setAPCallback(configModeCallback);

  Serial.println("Mencoba WiFi tersimpan; jika gagal portal ROBOT-SETUP dibuka.");
  bool connected = wifiManager.autoConnect(CONFIG_AP_NAME, CONFIG_AP_PASSWORD);
  if (!connected || WiFi.status() != WL_CONNECTED) return false;

  WiFi.setSleep(false);
  Serial.print("IP ESP32: ");
  Serial.println(WiFi.localIP());
  return true;
}

// ===========================================================
// URL / VOICE COMMAND HELPERS
// ===========================================================
static int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void urlDecodeInPlace(char *text) {
  char *src = text;
  char *dst = text;
  while (*src) {
    if (*src == '%' && src[1] && src[2]) {
      int hi = hexValue(src[1]);
      int lo = hexValue(src[2]);
      if (hi >= 0 && lo >= 0) {
        *dst++ = (char)((hi << 4) | lo);
        src += 3;
        continue;
      }
    }
    if (*src == '+') *dst++ = ' ';
    else *dst++ = *src;
    src++;
  }
  *dst = '\0';
}

static void lowercaseInPlace(char *text) {
  for (size_t i = 0; text[i]; i++) text[i] = (char)tolower((unsigned char)text[i]);
}

static int unitWordValue(const char *word) {
  if (!strcmp(word, "satu") || !strcmp(word, "se")) return 1;
  if (!strcmp(word, "dua")) return 2;
  if (!strcmp(word, "tiga")) return 3;
  if (!strcmp(word, "empat")) return 4;
  if (!strcmp(word, "lima")) return 5;
  if (!strcmp(word, "enam")) return 6;
  if (!strcmp(word, "tujuh")) return 7;
  if (!strcmp(word, "delapan")) return 8;
  if (!strcmp(word, "sembilan")) return 9;
  return 0;
}

static int parseAngleNumber(const char *voiceText) {
  // Prioritas pertama: angka digit, misalnya "belok kanan 47 derajat".
  for (const char *p = voiceText; *p; p++) {
    if (isdigit((unsigned char)*p)) {
      char *endPtr = nullptr;
      long value = strtol(p, &endPtr, 10);
      if (endPtr != p) return (int)value;
    }
  }

  // Jika Android menulis bilangan dengan kata, misalnya "empat puluh lima".
  char copy[160];
  strncpy(copy, voiceText, sizeof(copy) - 1);
  copy[sizeof(copy) - 1] = '\0';

  int total = 0;
  int current = 0;
  bool foundNumber = false;
  char *token = strtok(copy, " ,.!?;:_-/");
  while (token) {
    if (!strcmp(token, "derajat") || !strcmp(token, "degree") || !strcmp(token, "degrees")) break;

    int unit = unitWordValue(token);
    if (unit > 0) {
      current = unit;
      foundNumber = true;
    } else if (!strcmp(token, "sepuluh")) {
      current = 10;
      foundNumber = true;
    } else if (!strcmp(token, "sebelas")) {
      current = 11;
      foundNumber = true;
    } else if (!strcmp(token, "seratus")) {
      total += 100;
      current = 0;
      foundNumber = true;
    } else if (!strcmp(token, "puluh")) {
      total += (current > 0 ? current : 1) * 10;
      current = 0;
      foundNumber = true;
    } else if (!strcmp(token, "belas")) {
      current = (current > 0 ? current : 1) + 10;
      foundNumber = true;
    } else if (!strcmp(token, "ratus")) {
      total += (current > 0 ? current : 1) * 100;
      current = 0;
      foundNumber = true;
    }
    token = strtok(nullptr, " ,.!?;:_-/");
  }
  return foundNumber ? total + current : -1;
}

static bool parseVoiceTurn(char *voiceText, bool &turnRight, uint16_t &angleDeg) {
  lowercaseInPlace(voiceText);

  // Kenali arah yang disebutkan pengguna.
  const bool saysLeft = strstr(voiceText, "kiri") != nullptr ||
                        strstr(voiceText, "left") != nullptr;
  const bool saysRight = strstr(voiceText, "kanan") != nullptr ||
                         strstr(voiceText, "right") != nullptr;

  // Semua variasi ucapan putar balik harus diprioritaskan di atas arah biasa.
  // Contoh: "balik kanan", "balik ke kiri", "balikkanan", "balikkiri",
  // "putar balik kanan", "putar balik", dan "u turn".
  const bool saysUTurn = strstr(voiceText, "balik kanan") != nullptr ||
                         strstr(voiceText, "balik kiri") != nullptr ||
                         strstr(voiceText, "balik ke kanan") != nullptr ||
                         strstr(voiceText, "balik ke kiri") != nullptr ||
                         strstr(voiceText, "balikkanan") != nullptr ||
                         strstr(voiceText, "balikkiri") != nullptr ||
                         strstr(voiceText, "putar balik") != nullptr ||
                         strstr(voiceText, "putarbalik") != nullptr ||
                         strstr(voiceText, "u turn") != nullptr ||
                         strstr(voiceText, "uturn") != nullptr;

  // Ucapan yang menyebut dua arah sekaligus dianggap ambigu.
  if (saysLeft && saysRight) return false;
  if (!saysLeft && !saysRight && !saysUTurn) return false;

  // Arah default untuk "putar balik" tanpa arah adalah kanan.
  if (saysRight) turnRight = true;
  else if (saysLeft) turnRight = false;
  else turnRight = true;

  // Aturan utama:
  // - "kanan" atau "kiri" tanpa angka = 90 derajat.
  // - Jika angka disebutkan, gunakan angka tersebut.
  // - Frasa putar balik selalu = 180 derajat, meskipun ASR juga menangkap angka.
  if (saysUTurn) {
    angleDeg = 180;
    return true;
  }

  int parsedAngle = parseAngleNumber(voiceText);
  if (parsedAngle < 0) parsedAngle = 90;
  if (parsedAngle < TURN_MIN_DEG || parsedAngle > TURN_MAX_DEG) return false;

  angleDeg = (uint16_t)parsedAngle;
  return true;
}

static const char *turnFailureResponse(uint16_t angleDeg) {
  if (!motorPwmReady) return "MOTOR_DRIVER_NOT_READY";
  if (!mpuReady) return "GYRO_NOT_READY";
  if (angleDeg < TURN_MIN_DEG || angleDeg > TURN_MAX_DEG) return "ANGLE_OUT_OF_RANGE";
  return "TURN_FAILED";
}

// ===========================================================
// HTTP ACTION HANDLER
// ===========================================================
static void sendText(httpd_req_t *req, const char *text, const char *status = "200 OK") {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_send(req, text, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t action_handler(httpd_req_t *req) {
  char query[320] = {0};
  char go[32] = {0};
  char dir[24] = {0};
  char angleText[16] = {0};
  char voiceText[160] = {0};

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "go", go, sizeof(go)) != ESP_OK) {
    sendText(req, "QUERY_ERROR", "400 Bad Request");
    return ESP_OK;
  }
  lowercaseInPlace(go);

  if (!strcmp(go, "ping")) {
    sendText(req, "PONG");
    return ESP_OK;
  }

  // Bentuk utama untuk MIT: /action?go=voice&text=<Web1.UriEncode(result)>
  if (!strcmp(go, "voice")) {
    if (httpd_query_key_value(query, "text", voiceText, sizeof(voiceText)) != ESP_OK) {
      sendText(req, "VOICE_TEXT_MISSING", "400 Bad Request");
      return ESP_OK;
    }
    urlDecodeInPlace(voiceText);
    lowercaseInPlace(voiceText); // angka dalam kata harus dibaca case-insensitive
    bool turnRight = false;
    uint16_t angleDeg = 0;
    const int parsedAngle = parseAngleNumber(voiceText);
    if (!parseVoiceTurn(voiceText, turnRight, angleDeg)) {
      if (parsedAngle >= 0 && (parsedAngle < TURN_MIN_DEG || parsedAngle > TURN_MAX_DEG))
        sendText(req, "ANGLE_OUT_OF_RANGE");
      else
        sendText(req, "VOICE_COMMAND_INVALID");
      return ESP_OK;
    }
    bool started = startGyroTurn(!turnRight, angleDeg);
    if (!started) {
      sendText(req, turnFailureResponse(angleDeg));
      return ESP_OK;
    }
    char reply[64];
    snprintf(reply, sizeof(reply), "TURN_STARTED|%s|%u", turnRight ? "KANAN" : "KIRI", angleDeg);
    sendText(req, reply);
    Serial.printf("VOICE: %s -> %s %u derajat\n", voiceText, turnRight ? "KANAN" : "KIRI", angleDeg);
    return ESP_OK;
  }

  // Bentuk langsung: /action?go=turn&dir=kiri&angle=45
  if (!strcmp(go, "turn")) {
    if (httpd_query_key_value(query, "dir", dir, sizeof(dir)) != ESP_OK ||
        httpd_query_key_value(query, "angle", angleText, sizeof(angleText)) != ESP_OK) {
      sendText(req, "TURN_PARAMETERS_MISSING", "400 Bad Request");
      return ESP_OK;
    }
    lowercaseInPlace(dir);
    char *endPtr = nullptr;
    long angle = strtol(angleText, &endPtr, 10);
    if (endPtr == angleText || angle < TURN_MIN_DEG || angle > TURN_MAX_DEG) {
      sendText(req, "ANGLE_OUT_OF_RANGE");
      return ESP_OK;
    }
    bool turnLeft;
    if (!strcmp(dir, "kiri") || !strcmp(dir, "left")) turnLeft = true;
    else if (!strcmp(dir, "kanan") || !strcmp(dir, "right")) turnLeft = false;
    else {
      sendText(req, "DIRECTION_INVALID");
      return ESP_OK;
    }
    if (!startGyroTurn(turnLeft, (uint16_t)angle)) {
      sendText(req, turnFailureResponse((uint16_t)angle));
      return ESP_OK;
    }
    char reply[64];
    snprintf(reply, sizeof(reply), "TURN_STARTED|%s|%ld", turnLeft ? "KIRI" : "KANAN", angle);
    sendText(req, reply);
    return ESP_OK;
  }

  // Perintah lama tetap didukung untuk menjaga kompatibilitas aplikasi.
  if (!strcmp(go, "berhenti") || !strcmp(go, "stop") || !strcmp(go, "diam")) {
    motorStop();
    sendText(req, "OK_STOP");
  } else if (!strcmp(go, "maju") || !strcmp(go, "forward")) {
    if (motorForward()) sendText(req, "OK_FORWARD");
    else if (!motorPwmReady) sendText(req, "MOTOR_DRIVER_NOT_READY");
    else if (!distanceSensorReady || distanceSensorFault) sendText(req, "SENSOR_NOT_READY");
    else sendText(req, "BLOCKED_OBSTACLE");
  } else if (!strcmp(go, "mundur") || !strcmp(go, "backward")) {
    // Pertahankan respons OK_BACKWARD agar kompatibel dengan MIT App Inventor lama.
    if (motorBackward()) sendText(req, "OK_BACKWARD");
    else if (!motorPwmReady) sendText(req, "MOTOR_DRIVER_NOT_READY");
    else if (getObstacleDetected() && (!distanceSensorReady || distanceSensorFault))
      sendText(req, "SENSOR_NOT_READY");
    else sendText(req, "BACKWARD_NOT_STARTED");
  } else if (!strcmp(go, "balikkiri") || !strcmp(go, "flipleft")) {
    sendText(req, startGyroTurn(true, 180) ? "TURN_STARTED|KIRI|180" : turnFailureResponse(180));
  } else if (!strcmp(go, "balikkanan") || !strcmp(go, "flipright")) {
    sendText(req, startGyroTurn(false, 180) ? "TURN_STARTED|KANAN|180" : turnFailureResponse(180));
  } else if (!strcmp(go, "kiri") || !strcmp(go, "left")) {
    sendText(req, startGyroTurn(true, 90) ? "TURN_STARTED|KIRI|90" : turnFailureResponse(90));
  } else if (!strcmp(go, "kanan") || !strcmp(go, "right")) {
    sendText(req, startGyroTurn(false, 90) ? "TURN_STARTED|KANAN|90" : turnFailureResponse(90));
  } else {
    sendText(req, "UNKNOWN_COMMAND", "400 Bad Request");
  }
  return ESP_OK;
}

static esp_err_t event_handler(httpd_req_t *req) {
  if (testObstacleOverride == 1) {
    sendText(req, "OBSTACLE");
  } else if (distanceSensorFault || !distanceSensorReady) {
    sendText(req, "SENSOR_ERROR");
  } else {
    sendText(req, getObstacleDetected() ? "OBSTACLE" : "CLEAR");
  }
  return ESP_OK;
}

static esp_err_t test_obstacle_handler(httpd_req_t *req) {
  char query[64] = {0};
  char value[12] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "state", value, sizeof(value)) != ESP_OK) {
    sendText(req, "USE_STATE_1_OR_0", "400 Bad Request");
    return ESP_OK;
  }
  if (!strcmp(value, "1")) {
    testObstacleOverride = 1;
    setObstacleDetected(true);
    sendText(req, "OBSTACLE");
  } else if (!strcmp(value, "0")) {
    testObstacleOverride = -1; // kembali ke pembacaan VL53L0X otomatis
    closeReadCount = 0;
    clearReadCount = 0;
    // Jangan menghapus OBSTACLE secara paksa. Sensor fisik harus mengonfirmasi
    // kondisi CLEAR lewat beberapa sampel sebelum status aman diumumkan.
    sendText(req, "AUTO_MODE");
  } else {
    sendText(req, "USE_STATE_1_OR_0", "400 Bad Request");
  }
  return ESP_OK;
}

void registerActionHandlers() {
  if (!camera_httpd) {
    Serial.println("SERVER KAMERA BELUM AKTIF - HANDLER TIDAK DIDAFTARKAN");
    return;
  }

  httpd_uri_t actionUri = {};
  actionUri.uri = "/action";
  actionUri.method = HTTP_GET;
  actionUri.handler = action_handler;
  actionUri.user_ctx = NULL;
  esp_err_t r1 = httpd_register_uri_handler(camera_httpd, &actionUri);
  Serial.printf("HANDLER ACTION: %s (%d)\n", r1 == ESP_OK ? "OK" : "GAGAL", r1);

  httpd_uri_t eventUri = {};
  eventUri.uri = "/event";
  eventUri.method = HTTP_GET;
  eventUri.handler = event_handler;
  eventUri.user_ctx = NULL;
  esp_err_t r2 = httpd_register_uri_handler(camera_httpd, &eventUri);
  Serial.printf("HANDLER EVENT: %s (%d)\n", r2 == ESP_OK ? "OK" : "GAGAL", r2);

  httpd_uri_t testUri = {};
  testUri.uri = "/test_obstacle";
  testUri.method = HTTP_GET;
  testUri.handler = test_obstacle_handler;
  testUri.user_ctx = NULL;
  esp_err_t r3 = httpd_register_uri_handler(camera_httpd, &testUri);
  Serial.printf("HANDLER TEST: %s (%d)\n", r3 == ESP_OK ? "OK" : "GAGAL", r3);
}

// ===========================================================
// SETUP
// ===========================================================
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();
  Serial.println("MEMULAI ROBOT ESP32-S3 CAM - GYRO ANGLE CONTROL");

  motorMutex = xSemaphoreCreateMutex();
  if (!motorMutex) {
    Serial.println("GAGAL MEMBUAT MOTOR MUTEX - MOTOR DINONAKTIFKAN");
  }

  pinMode(MOTOR_L_IN1, OUTPUT);
  pinMode(MOTOR_L_IN2, OUTPUT);
  pinMode(MOTOR_R_IN1, OUTPUT);
  pinMode(MOTOR_R_IN2, OUTPUT);
  // Explicit LEDC channels 1-4; channel 0 disisihkan untuk clock kamera XCLK.
  bool pwm1 = ledcAttachChannel(MOTOR_L_IN1, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, PWM_CH_L1);
  bool pwm2 = ledcAttachChannel(MOTOR_L_IN2, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, PWM_CH_L2);
  bool pwm3 = ledcAttachChannel(MOTOR_R_IN1, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, PWM_CH_R1);
  bool pwm4 = ledcAttachChannel(MOTOR_R_IN2, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, PWM_CH_R2);
  motorPwmReady = pwm1 && pwm2 && pwm3 && pwm4 && (motorMutex != nullptr);
  Serial.printf("MX1508 PWM LEDC: %s\n", motorPwmReady ? "SIAP" : "GAGAL");
  motorStop();

  // I2C eksternal untuk OLED, MPU6050, dan VL53L0X.
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Wire.setTimeOut(50);

  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false); // Wire sudah memakai GPIO14/21
  if (oledReady) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("ROBOT STARTING"));
    display.println(F("Jangan gerakkan"));
    display.println(F("saat gyro kalibrasi"));
    display.display();
    Serial.println("OLED SSD1306 SIAP");
  } else {
    Serial.println("OLED TIDAK TERDETEKSI (robot tetap dapat bekerja)");
  }

  mpuReady = initializeAndCalibrateMPU6050();
  distanceSensorReady = initializeVL53L0X();
  if (!distanceSensorReady) distanceSensorFault = true;

  // Kamera OV3660.
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_count = 1;

  if (!psramFound()) {
    config.fb_location = CAMERA_FB_IN_DRAM;
    Serial.println("PSRAM TIDAK TERDETEKSI - MODE KAMERA RINGAN");
  } else {
    Serial.println("PSRAM TERDETEKSI");
  }

  esp_err_t cameraError = esp_camera_init(&config);
  if (cameraError != ESP_OK) {
    Serial.printf("KAMERA GAGAL: 0x%x\n", cameraError);
    motorStop();
    cameraReady = false;
  } else {
    cameraReady = true;
    sensor_t *cameraSensor = esp_camera_sensor_get();
    if (cameraSensor && cameraSensor->id.PID == OV3660_PID) {
      cameraSensor->set_vflip(cameraSensor, 1);
      cameraSensor->set_brightness(cameraSensor, 1);
      cameraSensor->set_saturation(cameraSensor, -2);
      Serial.println("OV3660 TERDETEKSI");
    }
    if (cameraSensor) cameraSensor->set_framesize(cameraSensor, FRAMESIZE_QVGA);
  }

  if (connectWiFi() && cameraReady) {
    startCameraServer();
    delay(300);

    BaseType_t taskResult = xTaskCreatePinnedToCore(
      cameraCaptureTask, "camera_capture", 8192, nullptr, 2,
      &cameraTaskHandle, 1
    );
    if (taskResult != pdPASS) {
      Serial.println("GAGAL MEMULAI CAMERA TASK");
      motorStop();
    }
    registerActionHandlers();
    Serial.println("ROBOT SIAP - STREAM + VL53L0X + MPU6050/MPU6500 + OLED + MIT");
  } else {
    Serial.println("WIFI ATAU KAMERA GAGAL - STREAM / KONTROL HTTP TIDAK DIMULAI");
    motorStop();
  }
}

// ===========================================================
// LOOP
// ===========================================================
void loop() {
  updateDistanceSensor();
  updateGyroTurn();
  updateOLED();

  if (WiFi.status() != WL_CONNECTED && motorIsRunning) {
    motorStop();
    Serial.println("WIFI TERPUTUS - MOTOR DIHENTIKAN");
  }
  delay(5);
}
