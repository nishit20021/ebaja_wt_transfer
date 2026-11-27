#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include "CoGMatrixFilter.h"

// ==================== USER CONFIGURATION ====================
const char* WIFI_SSID       = "YOUR_WIFI_SSID";
const char* WIFI_PASS       = "YOUR_WIFI_PASSWORD";
const char* THINGSPEAK_KEY  = "YOUR_THINGSPEAK_WRITE_API_KEY";

const int MPU_ADDR          = 0x68;
const int CAL_BUTTON_PIN    = 4;     // Hold LOW on boot to calibrate & save to NVS
const uint32_t LOOP_US      = 10000; // 10,000 us = 100 Hz fixed loop
const uint32_t WDT_TIMEOUT  = 5;     // Watchdog timeout (seconds)

// Team Motorbreath Vehicle Parameters
const float MASS_KG         = 275.0f;
const float G_ACCEL         = 9.81f;
const float TOTAL_WEIGHT_N  = MASS_KG * G_ACCEL; // 2697.75 N
const float CG_HEIGHT_M     = 0.597f;
const float WHEELBASE_M     = 1.28f;
const float TRACK_WIDTH_M   = 1.30f;

// Update these two from your CAD / suspension geometry
const float FRONT_WEIGHT_RATIO = 0.45f; // 45% front, 55% rear static split
const float FRONT_ROLL_STIFF   = 0.50f; // 50% front roll stiffness distribution

// IMU CAD Mounting Offset from CoG (metres) & static mounting tilt (radians)
const Vec3  IMU_LEVER_ARM   = {0.0f, 0.0f, 0.0f}; // {rx, ry, rz} from CoG to IMU
const float MOUNT_ROLL_RAD  = 0.0f;
const float MOUNT_PITCH_RAD = 0.0f;
const float MOUNT_YAW_RAD   = 0.0f;

// ==================== GLOBALS & SHARED DATA ====================
Preferences prefs;
CoGKinematicsFilter cogFilter;
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

// Calibrated gyro & accel biases (stored in NVS)
float gx_bias = 0, gy_bias = 0, gz_bias = 0;
float ax_bias = 0, ay_bias = 0, az_bias = 0;

struct TelemetryPacket {
  float ax_cog, ay_cog;     // m/s^2
  float dW_long, dW_lat;    // Newtons
  float fz_fl, fz_fr;       // Front Left / Right normal load (N)
  float fz_rl, fz_rr;       // Rear Left / Right normal load (N)
  bool  valid = false;
};

TelemetryPacket latestData;
uint32_t lastLoopMicros = 0;

// ==================== MPU-6050 LOW-LEVEL I2C ====================
bool initMPU() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.setTimeOut(50); // Prevent I2C bus lockup from motor EMI

  // Verify WHO_AM_I register (0x75 should return 0x68)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 1, true) != 1) return false;
  if (Wire.read() != 0x68) return false;

  // Wake up MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission(true);

  // Accel +/- 4g (0x08 -> 8192 LSB/g)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); Wire.write(0x08);
  Wire.endTransmission(true);

  // Gyro +/- 250 deg/s (0x00 -> 131 LSB/deg/s)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); Wire.write(0x00);
  Wire.endTransmission(true);

  // Hardware DLPF ~21 Hz (0x04)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A); Wire.write(0x04);
  Wire.endTransmission(true);

  return true;
}

bool readRawMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

// ==================== NVS CALIBRATION ====================
void calibrateAndSaveNVS(int samples = 1000) {
  Serial.println("[CAL] Keep buggy level & stationary...");
  long ax_s = 0, ay_s = 0, az_s = 0, gx_s = 0, gy_s = 0, gz_s = 0;

  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRawMPU(ax, ay, az, gx, gy, gz)) {
      ax_s += ax; ay_s += ay; az_s += az;
      gx_s += gx; gy_s += gy; gz_s += gz;
    }
    delay(2);
  }

  // Only remove sensor bias; if R_mount is non-zero, keep ax/ay bias minimal
  ax_bias = ((ax_s / (float)samples) / 8192.0f) * G_ACCEL;
  ay_bias = ((ay_s / (float)samples) / 8192.0f) * G_ACCEL;
  az_bias = (((az_s / (float)samples) / 8192.0f) - 1.0f) * G_ACCEL;

  const float DEG2RAD = PI / 180.0f;
  gx_bias = ((gx_s / (float)samples) / 131.0f) * DEG2RAD;
  gy_bias = ((gy_s / (float)samples) / 131.0f) * DEG2RAD;
  gz_bias = ((gz_s / (float)samples) / 131.0f) * DEG2RAD;

  prefs.begin("imu_cal", false);
  prefs.putFloat("ax_b", ax_bias); prefs.putFloat("ay_b", ay_bias); prefs.putFloat("az_b", az_bias);
  prefs.putFloat("gx_b", gx_bias); prefs.putFloat("gy_b", gy_bias); prefs.putFloat("gz_b", gz_bias);
  prefs.putBool("saved", true);
  prefs.end();

  Serial.println("[CAL] Saved to NVS flash.");
}

void loadCalibrationNVS() {
  prefs.begin("imu_cal", true);
  if (prefs.getBool("saved", false)) {
    ax_bias = prefs.getFloat("ax_b", 0.0f);
    ay_bias = prefs.getFloat("ay_b", 0.0f);
    az_bias = prefs.getFloat("az_b", 0.0f);
    gx_bias = prefs.getFloat("gx_b", 0.0f);
    gy_bias = prefs.getFloat("gy_b", 0.0f);
    gz_bias = prefs.getFloat("gz_b", 0.0f);
    Serial.println("[CAL] Loaded offsets from NVS.");
  } else {
    Serial.println("[CAL] No NVS data found. Running first-time calibration...");
    prefs.end();
    calibrateAndSaveNVS(1000);
    return;
  }
  prefs.end();
}

// ==================== CORE 0: THINGSPEAK TASK ====================
void thingSpeakTask(void* param) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.reconnect();
      vTaskDelay(pdMS_TO_TICKS(5000));
      continue;
    }

    TelemetryPacket snap;
    portENTER_CRITICAL(&dataMux);
    snap = latestData;
    portEXIT_CRITICAL(&dataMux);

    if (snap.valid) {
      HTTPClient http;
      http.setTimeout(5000);
      String url = "http://api.thingspeak.com/update?api_key=" + String(THINGSPEAK_KEY)
                 + "&field1=" + String(snap.ax_cog, 3)
                 + "&field2=" + String(snap.ay_cog, 3)
                 + "&field3=" + String(snap.dW_long, 1)
                 + "&field4=" + String(snap.dW_lat, 1)
                 + "&field5=" + String(snap.fz_fl, 1)
                 + "&field6=" + String(snap.fz_fr, 1)
                 + "&field7=" + String(snap.fz_rl, 1)
                 + "&field8=" + String(snap.fz_rr, 1);

      http.begin(url);
      int code = http.GET();
      if (code > 0) {
        Serial.printf("[TS] Upload OK (HTTP %d)\n", code);
      } else {
        Serial.printf("[TS] Upload failed: %s\n", http.errorToString(code).c_str());
      }
      http.end();
    }

    // ThingSpeak free tier requires >= 15s between updates
    vTaskDelay(pdMS_TO_TICKS(16000));
  }
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);

  if (!initMPU()) {
    Serial.println("[ERR] MPU-6050 not detected! Check wiring.");
    while (1) delay(1000);
  }

  // Trigger NVS calibration only if button is held on boot
  if (digitalRead(CAL_BUTTON_PIN) == LOW) {
    delay(500);
    calibrateAndSaveNVS(1000);
  } else {
    loadCalibrationNVS();
  }

  cogFilter.init(MOUNT_ROLL_RAD, MOUNT_PITCH_RAD, MOUNT_YAW_RAD, IMU_LEVER_ARM);

  // Configure Task Watchdog (supports both ESP32 Arduino Core 2.x and 3.x)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    esp_task_wdt_config_t wdt_cfg = {
      .timeout_ms = WDT_TIMEOUT * 1000,
      .idle_core_mask = 0,
      .trigger_panic = true
    };
    esp_task_wdt_reconfigure(&wdt_cfg);
  #else
    esp_task_wdt_init(WDT_TIMEOUT, true);
  #endif
  esp_task_wdt_add(NULL); // Watch Core 1 loop()

  // Launch ThingSpeak uploader on Core 0
  xTaskCreatePinnedToCore(thingSpeakTask, "TS_Task", 8192, NULL, 1, NULL, 0);

  lastLoopMicros = micros();
  Serial.println("[SYS] 100 Hz CoG Weight Transfer Node Ready.");
}

// ==================== CORE 1: 100 HZ MAIN LOOP ====================
void loop() {
  uint32_t now = micros();
  if (now - lastLoopMicros < LOOP_US) return;

  float dt = (now - lastLoopMicros) * 1e-6f;
  lastLoopMicros = now;

  esp_task_wdt_reset(); // Feed watchdog

  int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;
  if (!readRawMPU(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz)) {
    return; // Skip corrupted I2C frame without crashing
  }

  const float DEG2RAD = PI / 180.0f;
  Vec3 a_raw = {
    ((raw_ax / 8192.0f) * G_ACCEL) - ax_bias,
    ((raw_ay / 8192.0f) * G_ACCEL) - ay_bias,
    ((raw_az / 8192.0f) * G_ACCEL) - az_bias
  };
  Vec3 w_raw = {
    ((raw_gx / 131.0f) * DEG2RAD) - gx_bias,
    ((raw_gy / 131.0f) * DEG2RAD) - gy_bias,
    ((raw_gz / 131.0f) * DEG2RAD) - gz_bias
  };

  // Compute linear acceleration at CoG (m/s^2, gravity removed)
  Vec3 a_cog = cogFilter.computeCoGLinearAccel(a_raw, w_raw, dt);

  // Weight transfer (Newtons)
  float dW_long = (MASS_KG * a_cog.x * CG_HEIGHT_M) / WHEELBASE_M;
  float dW_lat  = (MASS_KG * a_cog.y * CG_HEIGHT_M) / TRACK_WIDTH_M;

  // 4-Corner Static + Dynamic Normal Loads (N)
  // Sign convention: +ax = acceleration (loads rear), +ay = left turn (loads right)
  float W_f_static = TOTAL_WEIGHT_N * FRONT_WEIGHT_RATIO;
  float W_r_static = TOTAL_WEIGHT_N * (1.0f - FRONT_WEIGHT_RATIO);

  float dW_lat_front = dW_lat * FRONT_ROLL_STIFF;
  float dW_lat_rear  = dW_lat * (1.0f - FRONT_ROLL_STIFF);

  float fz_fl = (W_f_static - dW_long) * 0.5f - dW_lat_front;
  float fz_fr = (W_f_static - dW_long) * 0.5f + dW_lat_front;
  float fz_rl = (W_r_static + dW_long) * 0.5f - dW_lat_rear;
  float fz_rr = (W_r_static + dW_long) * 0.5f + dW_lat_rear;

  // Thread-safe copy for Core 0 ThingSpeak task
  portENTER_CRITICAL(&dataMux);
  latestData = {a_cog.x, a_cog.y, dW_long, dW_lat, fz_fl, fz_fr, fz_rl, fz_rr, true};
  portEXIT_CRITICAL(&dataMux);
}