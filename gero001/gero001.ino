#include <Wire.h>

// =====================
// Pin settings
// =====================
const int PIN_R = 9;
const int PIN_G = 10;
const int PIN_B = 11;

// RGB LED type
// false: common cathode
// true : common anode
const bool COMMON_ANODE = false;

// MPU-6050 I2C address
const byte MPU_ADDR = 0x68;

// =====================
// Sensor scale settings
// =====================
// MPU-6050 default settings:
// accel ±2g: 16384 LSB/g
// gyro ±250 deg/s: 131 LSB/(deg/s)
const float ACC_SCALE = 16384.0;
const float GYRO_SCALE = 131.0;

// =====================
// Model parameters
// =====================
float sickness = 0.0;          // 0.0 - 100.0
float accMagPrev = 1.0;

float gyroOffsetX = 0;
float gyroOffsetY = 0;
float gyroOffsetZ = 0;

unsigned long lastMillis = 0;

// Tuning parameters
const float STIM_GAIN = 5.0;       // 揺れ刺激が酔いに変わる強さ
const float RECOVERY_RATE = 1.5;   // 静止時に回復する速さ
const float MAX_SICKNESS = 100.0;

// ノイズ除去用しきい値
const float ACC_DEV_DEADZONE = 0.03;   // |加速度|-1g の無視範囲
const float GYRO_DEADZONE = 3.0;       // deg/s の無視範囲
const float JERK_DEADZONE = 0.02;      // 加速度変化量の無視範囲

// =====================
// Utility
// =====================
float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

void setRGB(int r, int g, int b) {
  r = constrain(r, 0, 255);
  g = constrain(g, 0, 255);
  b = constrain(b, 0, 255);

  if (COMMON_ANODE) {
    r = 255 - r;
    g = 255 - g;
    b = 255 - b;
  }

  analogWrite(PIN_R, r);
  analogWrite(PIN_G, g);
  analogWrite(PIN_B, b);
}

void setLedBySickness(float s) {
  // 段階表示
  // 0-20   : 正常 緑
  // 20-40  : 軽い違和感 黄緑
  // 40-60  : 酔い始め 黄
  // 60-80  : 強い酔い オレンジ
  // 80-100 : 吐きそう 赤点滅

  if (s < 20) {
    setRGB(0, 180, 40);       // green
  } else if (s < 40) {
    setRGB(120, 180, 0);      // yellow green
  } else if (s < 60) {
    setRGB(220, 160, 0);      // yellow
  } else if (s < 80) {
    setRGB(255, 70, 0);       // orange
  } else {
    // red blinking
    if ((millis() / 250) % 2 == 0) {
      setRGB(255, 0, 0);
    } else {
      setRGB(40, 0, 0);
    }
  }
}

// =====================
// MPU-6050 functions
// =====================
void writeMPU(byte reg, byte data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

void readMPU(
  float &ax, float &ay, float &az,
  float &gx, float &gy, float &gz,
  float &tempC
) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true);

  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();

  int16_t rawTemp = Wire.read() << 8 | Wire.read();

  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();

  ax = rawAx / ACC_SCALE;
  ay = rawAy / ACC_SCALE;
  az = rawAz / ACC_SCALE;

  tempC = rawTemp / 340.0 + 36.53;

  gx = rawGx / GYRO_SCALE - gyroOffsetX;
  gy = rawGy / GYRO_SCALE - gyroOffsetY;
  gz = rawGz / GYRO_SCALE - gyroOffsetZ;
}

void calibrateGyro() {
  const int N = 300;
  float sumX = 0, sumY = 0, sumZ = 0;

  Serial.println("Calibrating gyro. Keep the sensor still...");

  for (int i = 0; i < N; i++) {
    float ax, ay, az, gx, gy, gz, tempC;
    readMPU(ax, ay, az, gx, gy, gz, tempC);

    // この時点では offset が 0 なので rawに近い値
    sumX += gx;
    sumY += gy;
    sumZ += gz;

    delay(5);
  }

  gyroOffsetX = sumX / N;
  gyroOffsetY = sumY / N;
  gyroOffsetZ = sumZ / N;

  Serial.print("Gyro offsets: ");
  Serial.print(gyroOffsetX); Serial.print(", ");
  Serial.print(gyroOffsetY); Serial.print(", ");
  Serial.println(gyroOffsetZ);
}

// =====================
// Setup / Loop
// =====================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(PIN_R, OUTPUT);
  pinMode(PIN_G, OUTPUT);
  pinMode(PIN_B, OUTPUT);

  setRGB(0, 0, 40);

  // Wake up MPU-6050
  writeMPU(0x6B, 0x00);

  // Optional: set accel ±2g
  writeMPU(0x1C, 0x00);

  // Optional: set gyro ±250 deg/s
  writeMPU(0x1B, 0x00);

  delay(500);

  calibrateGyro();

  lastMillis = millis();
  setRGB(0, 180, 40);
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastMillis) / 1000.0;
  lastMillis = now;

  // 異常なdtを避ける
  if (dt <= 0 || dt > 1.0) dt = 0.02;

  float ax, ay, az, gx, gy, gz, tempC;
  readMPU(ax, ay, az, gx, gy, gz, tempC);

  float accMag = sqrt(ax * ax + ay * ay + az * az);
  float accDev = abs(accMag - 1.0);
  float gyroMag = sqrt(gx * gx + gy * gy + gz * gz);
  float jerkLike = abs(accMag - accMagPrev);
  accMagPrev = accMag;

  // ノイズ成分を無視
  accDev = max(0.0, accDev - ACC_DEV_DEADZONE);
  gyroMag = max(0.0, gyroMag - GYRO_DEADZONE);
  jerkLike = max(0.0, jerkLike - JERK_DEADZONE);

  // =====================
  // Simplest carsickness model
  // =====================
  // accDev   : 重力方向・加速度の違和感
  // gyroMag  : 回転刺激
  // jerkLike : ガクッとした変化
  //
  // 値は経験的な仮スケーリング．あとで実機で調整する．
  float stimulus =
      accDev * 3.0
    + gyroMag / 120.0
    + jerkLike * 8.0;

  stimulus = clampFloat(stimulus, 0.0, 5.0);

  // 刺激があると蓄積，ないと回復
  sickness += stimulus * STIM_GAIN * dt;
  sickness -= RECOVERY_RATE * dt;

  sickness = clampFloat(sickness, 0.0, MAX_SICKNESS);

  setLedBySickness(sickness);

  // Debug output
  Serial.print("ACC[g] ");
  Serial.print("X:"); Serial.print(ax, 3);
  Serial.print(" Y:"); Serial.print(ay, 3);
  Serial.print(" Z:"); Serial.print(az, 3);

  Serial.print(" | GYRO[deg/s] ");
  Serial.print("X:"); Serial.print(gx, 1);
  Serial.print(" Y:"); Serial.print(gy, 1);
  Serial.print(" Z:"); Serial.print(gz, 1);

  Serial.print(" | stim:");
  Serial.print(stimulus, 3);

  Serial.print(" | sickness:");
  Serial.print(sickness, 1);

  Serial.print(" | temp:");
  Serial.println(tempC, 1);

  delay(50);
}