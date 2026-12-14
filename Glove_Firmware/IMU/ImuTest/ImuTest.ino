// ImuTest - live MPU6050 readings with offsets applied. Not committed, not G0-reviewed.
//
// NOTE: the IMU is not fitted yet. Checks wiring and shows accel (g), gyro (deg/s), pitch / roll (deg)
//   and temperature every PRINT_MS. Flat and still it should read about ax 0, ay 0, az +1 g, gyro ~0,
//   pitch 0, roll 0 (after ImuCal). Tilt it: pitch / roll follow. Used by Control/V4 as a safety monitor.
//   No library needed (Wire only). Servo pins D32/D33 held LOW. Serial 115200.
#include <Wire.h>

// ---------------- PINS ----------------
const int IMU_SDA = 21, IMU_SCL = 22;       // MPU6050: VCC 3V3, GND, AD0 -> GND
const uint8_t IMU_ADDR = 0x68;              // 0x69 if AD0 is high
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // held LOW

// ---------------- CALIBRATED VALUES (from IMU/ImuCal) ----------------
const float IMU_AX_OFF = 0, IMU_AY_OFF = 0, IMU_AZ_OFF = 0;   // g      PLACEHOLDER
const float IMU_GX_OFF = 0, IMU_GY_OFF = 0, IMU_GZ_OFF = 0;   // deg/s  PLACEHOLDER

// ---------------- PARAMETERS ----------------
const unsigned long PRINT_MS = 200;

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

void setup() {
  startImu();
  Serial.println("# ax_g ay_g az_g | gx gy gz deg/s | pitch roll deg | temp C");
}

void loop() {
  if (!imuRead()) { Serial.println("NO REPLY from IMU - check wiring"); delay(500); return; }
  float x = ax - IMU_AX_OFF, y = ay - IMU_AY_OFF, z = az - IMU_AZ_OFF;
  float pitch = atan2(-x, sqrt(y * y + z * z)) * 57.2958, roll = atan2(y, z) * 57.2958;
  Serial.printf("a=%+.3f %+.3f %+.3f g  |a|=%.3f | g=%+7.2f %+7.2f %+7.2f dps | pitch=%+6.1f roll=%+6.1f | %.1f C\n",
                x, y, z, sqrt(x * x + y * y + z * z), gx - IMU_GX_OFF, gy - IMU_GY_OFF, gz - IMU_GZ_OFF, pitch, roll, tempC);
  delay(PRINT_MS);
}
