// ImuCal - MPU6050 offset calibration. Not committed, not G0-reviewed.
//
// NOTE: the IMU is not fitted yet. Measures the gyro bias and accelerometer offsets so the IMU reads
//   gyro ~0 and accel (0, 0, +1 g) when lying flat and still.
// PROCEDURE:
//   1. Mount the IMU in its final place on the glove (orientation matters for pitch / roll).
//   2. Put the hand / glove flat on the table, IMU chip facing up, and keep it completely still.
//   3. Send any letter. N_SAMPLES are averaged (~5 s). Noise (sd) is printed: gyro sd > 0.5 deg/s or
//      accel sd > 0.02 g means it moved - repeat.
//   4. Repeat 2-3 times (send another letter); results should agree within ~0.5 deg/s and ~0.02 g.
//   5. Copy the PASTE line into IMU/ImuTest and Control/V4 (and any V* with IMU_ENABLED).
//   Assumes the Z axis points up when flat. If |az| is far from 1 g when flat, the chip is mounted on
//   its side - tell the team before using the offsets. Servo pins D32/D33 held LOW. Serial 115200.
#include <Wire.h>

// ---------------- PINS ----------------
const int IMU_SDA = 21, IMU_SCL = 22;       // MPU6050: VCC 3V3, GND, AD0 -> GND
const uint8_t IMU_ADDR = 0x68;              // 0x69 if AD0 is high
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // held LOW

// ---------------- PARAMETERS ----------------
const int N_SAMPLES = 1000;                 // averaged per calibration (5 ms apart)
const float GYRO_SD_MAX = 0.5, ACC_SD_MAX = 0.02;   // stillness check

float ax, ay, az, gx, gy, gz, tempC;        // raw-scaled (no offsets)

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

int whoAmI() {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint16_t)IMU_ADDR, (size_t)1, true) != 1) return -1;
  return Wire.read();
}

bool imuInit() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  if (!imuWrite(0x6B, 0x00)) return false;  // wake up
  delay(100);
  imuWrite(0x1C, 0x00);                     // accel +/-2 g  (16384 LSB/g)
  imuWrite(0x1B, 0x00);                     // gyro +/-250 deg/s (131 LSB/deg/s)
  imuWrite(0x1A, 0x03);                     // 44 Hz low-pass
  return true;
}

bool imuRead() {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)IMU_ADDR, (size_t)14, true) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) { uint8_t hi = Wire.read(); uint8_t lo = Wire.read(); r[i] = (int16_t)((hi << 8) | lo); }
  ax = r[0] / 16384.0; ay = r[1] / 16384.0; az = r[2] / 16384.0;
  tempC = r[3] / 340.0 + 36.53;
  gx = r[4] / 131.0; gy = r[5] / 131.0; gz = r[6] / 131.0;
  return true;
}

void startImu() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  Serial.begin(115200);
  delay(500);
  bool ok = imuInit();
  int id = whoAmI();
  Serial.printf("# IMU at 0x%02X: %s, WHO_AM_I = 0x%02X %s\n", IMU_ADDR, ok ? "responding" : "NO REPLY", id & 0xFF,
                id == 0x68 ? "(MPU6050)" : id < 0 ? "- check SDA 21 / SCL 22 / 3V3 / GND / AD0" : "(clone or other chip - may still work)");
}

void calibrate() {
  double s[6] = {0}, s2[6] = {0}; int n = 0;
  Serial.println("# measuring - keep it still ...");
  for (int i = 0; i < N_SAMPLES; i++) {
    if (imuRead()) {
      float v[6] = {ax, ay, az, gx, gy, gz};
      for (int j = 0; j < 6; j++) { s[j] += v[j]; s2[j] += (double)v[j] * v[j]; }
      n++;
    }
    delay(5);
  }
  if (n < N_SAMPLES / 2) { Serial.println("# ERROR too few readings - check wiring"); return; }
  float m[6], sd[6]; bool still = true;
  for (int j = 0; j < 6; j++) {
    m[j] = s[j] / n; sd[j] = sqrt(fmax(0.0, s2[j] / n - m[j] * m[j]));
    if (sd[j] > (j < 3 ? ACC_SD_MAX : GYRO_SD_MAX)) still = false;
  }
  Serial.printf("# n=%d  accel mean %+.4f %+.4f %+.4f g (sd %.4f %.4f %.4f)\n", n, m[0], m[1], m[2], sd[0], sd[1], sd[2]);
  Serial.printf("#        gyro  mean %+.3f %+.3f %+.3f dps (sd %.3f %.3f %.3f)\n", m[3], m[4], m[5], sd[3], sd[4], sd[5]);
  if (!still) Serial.println("# WARNING it moved (sd too high) - repeat");
  if (fabs(fabs(m[2]) - 1.0) > 0.15) Serial.println("# WARNING |az| is not ~1 g - chip not flat / Z not vertical");
  Serial.printf("PASTE: const float IMU_AX_OFF = %.4f, IMU_AY_OFF = %.4f, IMU_AZ_OFF = %.4f;\n", m[0], m[1], m[2] - 1.0);
  Serial.printf("PASTE: const float IMU_GX_OFF = %.3f, IMU_GY_OFF = %.3f, IMU_GZ_OFF = %.3f;\n", m[3], m[4], m[5]);
  Serial.println("# send a letter to repeat");
}

void setup() {
  startImu();
  Serial.println("# Put it flat (chip up) and still, then send any letter");
}

void loop() {
  if (!Serial.available()) return;
  delay(50);
  while (Serial.available()) Serial.read();
  calibrate();
}
