// V1_TimeStop - Rehab glove control loop, V1 - TIME STOP (load cell feedback only)
// VERSION NOTE
//   Simplest version, the one to present. Feedback from the load cells only.
//   You switch flexion / extension from the laptop (f / e). The driving servo holds a CONSTANT target
//   tension (the level, changed with + / -). The mode ends after MODE_TIME_S seconds; then both servos
//   hold anti-slack. The flex sensor and IMU are only printed - they do not affect control.
//   V1 cannot see where the finger is: at the end of the range the force on the finger is limited by
//   the target tension (and CAP_N), not by position. Set MODE_TIME_S to the time a full movement takes.
//
//   ADDED 1 Dec (V1 only):
//   - Continuous motion. In ASSISTANCE the driving servo now runs continuously at its wind pulse until
//     its string reaches the target tension (movement done; confirmed over REACH_CONFIRM samples) or
//     MODE_TIME_S, whichever is first, then -> HOLD. The other servo follows continuously (winds / unwinds
//     whenever it leaves ANTI_SLACK_N +/- DEADBAND_N) so it keeps up with the finger.
//     RESISTANCE (driving servo) and HOLD still use the burst loop below.
//   - Manual control (IDLE or HOLD):  1 / 2 = upper wind / unwind,  3 / 4 = lower wind / unwind (JOG_MS each)
//   - Adjusting the load cells:  s = slack both strings (unwind SLACK_MS)  -> adjust -> t (tare, slack)
//                                k = taut: wind each string until it reaches TAUT_N (max TAUT_MAX_MS)
//     All of these keep the CAP_N / invalid / silent-cell stops.
//
// ---------------------------------------------------------------------------------------------
// THE CONTROL LOOP (same in all four versions)
// ---------------------------------------------------------------------------------------------
// Four modes. The DRIVING servo holds the mode's target tension; the OTHER servo holds ANTI_SLACK_N
// so its string never goes slack.
//                          driving servo        other servo
//   assistance flexion     LOWER  (target)      UPPER (anti-slack)
//   assistance extension   UPPER  (target)      LOWER (anti-slack)
//   resistance flexion     UPPER  (target)      LOWER (anti-slack)
//   resistance extension   LOWER  (target)      UPPER (anti-slack)
// Each servo is paired with the load cell on its own string (lower servo <-> lower cell, upper <-> upper).
// Assistance: the driving servo winds to keep its string at the target, which pulls the finger.
// Resistance: the driving servo keeps the same constant tension; when the person pulls against it
//             it lets string out, when they ease off it winds back in. Resistance felt = target.
//
// Each servo runs its own "move then measure" loop (TensionControlTest v3, tested 30 Nov, g1.0 good):
//   error = target - F (its own cell), checked only after the string has settled
//   |error| <= DEADBAND_N  -> servo stopped (no pulses)
//   error > 0 (too slack)  -> short WIND burst at <servo>_WIND_US
//   error < 0 (too tight)  -> short UNWIND burst at <servo>_UNWIND_US
//   burst = BURST_MIN_MS + BURST_PER_N_MS * |error|, max BURST_MAX_MS, then stop and wait SETTLE_MS.
//
// Phases:  IDLE (no pulses)  ->  MODE (driving = target, other = anti-slack)  ->  HOLD (both anti-slack)
//   HOLD lasts at most HOLD_MAX_S, then both servos stop (no pulses).
// Hard stops (no pulses, back to IDLE): |F| > CAP_N on either cell, invalid or silent load cell,
//   a servo winding for HOLD_NO_PROGRESS_MS in HOLD without reaching anti-slack (string released/snagged), x.
// During a MODE there is no "no progress" stop: a moving finger keeps the error up on purpose.
//   The mode end condition below (and CAP_N) is what bounds a mode.
//
// Laptop commands (Serial 115200; type the key, Enter):
//   a = assistance   r = resistance   (choose before starting a mode)
//   f = start flexion     e = start extension   (switches direction even while a mode runs)
//   + / - = raise / lower the level: driving target +/- LEVEL_STEP_N (TARGET_MIN_N..TARGET_MAX_N), live
//   h = hold anti-slack on both    x = STOP, no pulses    t = tare (stopped, strings slack)    ? = status
//
// Output every PRINT_MS (calibrated values), one CSV line starting with C:
//   C,t_ms,phase,type,move,level_N,F_upper_N,F_lower_N,T_upper_N,T_lower_N,us_upper,us_lower,flex_raw,flex_pos
//   (+ ,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg when the IMU is enabled)
//   us = pulse being sent right now (0 = no pulse). flex_pos: 0 = open, 0.5 = half, 1 = closed.
//
// SAFETY: see Safety in README.md. Hand on the servo DC plug. Strings slack at boot (tare).
//   Bench test with the strings held in your fingers before any use on a hand.
//   Not committed, not G0-reviewed.
// ---------------------------------------------------------------------------------------------

#include <Wire.h>

// =============================================================================================
// PINS (final layout, 1 Dec - see Glove_Firmware/README.md)
// =============================================================================================
const int UPPER_DT = 13, UPPER_SCK = 14;    // upper load cell = physical cell A (FINAL pins)
const int LOWER_DT = 15, LOWER_SCK = 2;     // lower load cell = physical cell B (D2 is a boot pin)
const int UPPER_SERVO_PIN = 33;             // upper servo: 330R in line, 10k signal-to-GND
const int LOWER_SERVO_PIN = 32;             // lower servo: 330R in line, 10k signal-to-GND
const int FLEX_PIN = 34;                    // 3V3 -> flex -> D34, 22k + 100nF D34-GND
const int IMU_SDA = 21, IMU_SCL = 22;       // MPU6050, AD0 -> GND (address 0x68)

// =============================================================================================
// CALIBRATED VALUES (paste from the calibration sketches)
// =============================================================================================
// Load cells (Calibration_Results.md). F = (raw - tare) / K, positive = pull.
const float UPPER_K_COUNTS_PER_N = 23189.0; // cell A, 30 Nov (about +/-1.1 N)
const float LOWER_K_COUNTS_PER_N = 23897.0; // cell B, 1 Dec (about +/-0.7 N)
const long TARE_MIN = 100000, TARE_MAX = 700000;   // sanity window for the raw zero of either cell

// Servos (Servos/ServoCalUpper, Servos/ServoCalLower): slowest pulse that winds / unwinds, speed-matched.
const bool SERVOS_CALIBRATED = true;        // both servos measured 1 Dec (speed match approximate)
const int UPPER_WIND_US = 1435, UPPER_UNWIND_US = 1550;   // MEASURED 1 Dec (ServoCalUpper): stop ~1490, dead band ~1440..1540
const int LOWER_WIND_US = 1435, LOWER_UNWIND_US = 1540;   // MEASURED 1 Dec (ServoCalLower): stop ~1485, dead band ~1435..1535

// Flex sensor (Flex/FlexCal): raw counts at open / half / closed.
const bool FLEX_CALIBRATED = true;          // FlexCal 1 Dec, mean of 3 rounds
const float FLEX_OPEN_RAW = 1556, FLEX_HALF_RAW = 1240, FLEX_CLOSED_RAW = 904;   // MEASURED 1 Dec (raw falls on bending)
const int FLEX_RAIL_LOW = 5, FLEX_RAIL_HIGH = 4090;   // raw at a rail = wiring fault

// IMU (IMU/ImuCal). Not fitted yet.
const bool IMU_ENABLED = false;   // true once the MPU6050 is wired
const uint8_t IMU_ADDR = 0x68;
const float IMU_AX_OFF = 0, IMU_AY_OFF = 0, IMU_AZ_OFF = 0;   // g      PLACEHOLDER
const float IMU_GX_OFF = 0, IMU_GY_OFF = 0, IMU_GZ_OFF = 0;   // deg/s  PLACEHOLDER

// =============================================================================================
// ADJUSTABLE PARAMETERS AND THRESHOLDS
// =============================================================================================
// ---- tension targets ----
const float TARGET_START_N = 0.8;           // driving target at boot (level)
const float LEVEL_STEP_N = 0.2;             // + / - change the driving target by this
const float TARGET_MIN_N = 0.3, TARGET_MAX_N = 2.5;   // level limits
const float ANTI_SLACK_N = 0.3;             // non-driving servo, and both in HOLD
const float CAP_N = 3.0;                    // hard stop on either cell (tested to 3.0 N, 30 Nov)
// ---- tension loop (TensionControlTest v3 values) ----
const float DEADBAND_N = 0.25;              // no pulses while |target - F| <= this
const unsigned long BURST_MIN_MS = 30, BURST_MAX_MS = 80;
const float BURST_PER_N_MS = 120.0;         // extra burst ms per N of error
const unsigned long SETTLE_MS = 250;        // wait after each burst before deciding again
// ---- phases and safety ----
const unsigned long HOLD_MAX_S = 120;       // HOLD longer than this -> both servos stop (no pulses)
const unsigned long HOLD_NO_PROGRESS_MS = 4000;   // in HOLD, winding this long below anti-slack -> stop
const unsigned long SILENT_MS = 300;        // load cell silent this long -> stop
const int US_MIN = 1300, US_MAX = 1600;     // any pulse outside this is refused
// ---- sensors and output ----
const unsigned long PRINT_MS = 100;         // output line period
const unsigned long FLEX_SAMPLE_MS = 5;     // flex sampled every 5 ms ...
const int FLEX_AVG_N = 16;                  // ... and averaged over the last 16 samples
const unsigned long IMU_MS = 20;            // IMU read period
// ---- V1: when a mode ends ----
const unsigned long MODE_TIME_S = 5;        // mode runs this long, then both servos hold anti-slack
// ---- V1: continuous drive (added 1 Dec) ----
const bool CONTINUOUS_DRIVE = true;         // assistance: driving servo runs continuously (not bursts) until its
                                            // string reaches the target (= movement done) or MODE_TIME_S
const int REACH_CONFIRM = 2;                // samples at/above target needed to count as "reached"
// ---- manual controls (added 1 Dec, V1 + V2) ----
const unsigned long JOG_MS = 1000;          // 1-4: run one servo this long
const unsigned long SLACK_MS = 1500;        // s: unwind both strings this long
const float TAUT_N = 0.3;                   // k: wind each string until it reaches this
const unsigned long TAUT_MAX_MS = 5000;     // k: give up after this long

// =============================================================================================
// CODE
// =============================================================================================
struct Cell { const char *name; int dt, sck; float k; double R0; float F; unsigned long last; bool fresh; };
Cell upperCell = {"upper", UPPER_DT, UPPER_SCK, UPPER_K_COUNTS_PER_N, 0, 0, 0, false};
Cell lowerCell = {"lower", LOWER_DT, LOWER_SCK, LOWER_K_COUNTS_PER_N, 0, 0, 0, false};

struct Drive {
  const char *name; int pin, windUs, unwindUs; Cell *cell;
  float target; bool attached, bursting; int us;
  unsigned long burstEnd, nextDecision, windSince; bool windTiming;
};
Drive upperSv = {"upper", UPPER_SERVO_PIN, UPPER_WIND_US, UPPER_UNWIND_US, &upperCell};
Drive lowerSv = {"lower", LOWER_SERVO_PIN, LOWER_WIND_US, LOWER_UNWIND_US, &lowerCell};

enum Phase { IDLE, MODE, HOLD, JOG, SLACK, TAUT };
Phase phase = IDLE;
bool resistance = false;                    // false = assistance
bool flexion = true;                        // current / last movement
float levelN = TARGET_START_N;              // driving target set by + / -
unsigned long phaseStart = 0, lastPrint = 0, lastFlex = 0, lastImu = 0;
bool tared = false;

int flexBuf[FLEX_AVG_N]; int flexIdx = 0; long flexSum = 0; bool flexFull = false;
float flexRaw = NAN, flexPos = NAN;
bool imuOk = false;
float ax = NAN, ay = NAN, az = NAN, gx = NAN, gy = NAN, gz = NAN, pitch = NAN, roll = NAN;

void fault(const char *why);
void endMode(const char *why);

// ---------------- load cells ----------------
bool hxValid(long v) { return v != -1 && v != 0 && v != 0x7FFFFF && v != -0x800000; }

bool hxRead(Cell &c, long &v) {             // false if no new sample is ready
  if (digitalRead(c.dt) == HIGH) return false;
  v = 0;
  noInterrupts();
  for (int i = 0; i < 25; i++) {            // 25th pulse: channel A, gain 128
    digitalWrite(c.sck, HIGH); delayMicroseconds(1);
    if (i < 24) v = (v << 1) | digitalRead(c.dt);
    digitalWrite(c.sck, LOW); delayMicroseconds(1);
  }
  interrupts();
  if (v & 0x800000) v -= 0x1000000;
  return true;
}

bool tareCell(Cell &c) {
  double sum = 0; int n = 0; long v;
  unsigned long start = millis();
  while (n < 20 && millis() - start < 4000) {
    if (hxRead(c, v)) {
      if (!hxValid(v)) { Serial.printf("# ERROR tare %s cell: invalid reading %ld - check wiring\n", c.name, v); return false; }
      sum += v; n++;
    }
  }
  if (n < 20) { Serial.printf("# ERROR tare %s cell: silent - check wiring\n", c.name); return false; }
  c.R0 = sum / n; c.F = 0; c.last = millis();
  if (c.R0 < TARE_MIN || c.R0 > TARE_MAX) {
    Serial.printf("# ERROR tare %s cell R0=%.0f outside %ld..%ld\n", c.name, c.R0, TARE_MIN, TARE_MAX);
    return false;
  }
  Serial.printf("# TARE %s cell R0=%.0f counts\n", c.name, c.R0);
  return true;
}

void pollCell(Cell &c) {
  long v;
  if (!hxRead(c, v)) return;
  if (!hxValid(v)) {
    if (tared) Serial.printf("# ERROR %s cell invalid reading %ld - locked out until a valid t\n", c.name, v);
    tared = false;
    fault("invalid load cell reading");
    return;
  }
  c.F = (v - c.R0) / c.k;
  c.last = millis();
  c.fresh = true;
  if (phase != IDLE && fabs(c.F) > CAP_N) {
    char m[48]; snprintf(m, sizeof m, "tension cap on %s cell", c.name); fault(m);
  }
}

// ---------------- servos ----------------
void svOff(Drive &s) {                      // stop order: pulse 0 -> 20 ms -> detach -> pin LOW
  if (s.attached) { ledcWrite(s.pin, 0); delay(20); ledcDetach(s.pin); s.attached = false; }
  pinMode(s.pin, OUTPUT); digitalWrite(s.pin, LOW);
  s.us = 0; s.bursting = false;
}

bool svPulse(Drive &s, int us) {
  if (us < US_MIN || us > US_MAX) { fault("pulse outside US_MIN..US_MAX"); return false; }
  if (!s.attached) {
    if (!ledcAttach(s.pin, 50, 16)) { fault("ledcAttach failed"); return false; }
    s.attached = true;
  }
  ledcWrite(s.pin, (uint32_t)((uint64_t)us * 65536ULL / 20000ULL));
  s.us = us;
  return true;
}

void allOff() { svOff(upperSv); svOff(lowerSv); }

void resetDrive(Drive &s) { s.windTiming = false; s.nextDecision = 0; }

void fault(const char *why) {
  allOff();
  if (phase != IDLE) Serial.printf("# STOP (%s) - NO PULSES\n", why);
  phase = IDLE;
}

// ---------------- flex sensor ----------------
float flexNormalise(float raw) {            // 0 open, 0.5 half, 1 closed (piecewise, either direction)
  if ((raw - FLEX_HALF_RAW) * (FLEX_OPEN_RAW - FLEX_HALF_RAW) > 0)
    return 0.5f * (raw - FLEX_OPEN_RAW) / (FLEX_HALF_RAW - FLEX_OPEN_RAW);
  return 0.5f + 0.5f * (raw - FLEX_HALF_RAW) / (FLEX_CLOSED_RAW - FLEX_HALF_RAW);
}

void pollFlex() {
  if (millis() - lastFlex < FLEX_SAMPLE_MS) return;
  lastFlex = millis();
  int v = analogRead(FLEX_PIN);
  flexSum += v - flexBuf[flexIdx];
  flexBuf[flexIdx] = v;
  flexIdx = (flexIdx + 1) % FLEX_AVG_N;
  if (flexIdx == 0) flexFull = true;
  flexRaw = (float)flexSum / (flexFull ? FLEX_AVG_N : flexIdx);
  flexPos = FLEX_CALIBRATED ? flexNormalise(flexRaw) : NAN;
}

bool flexAtRail() { return flexRaw <= FLEX_RAIL_LOW || flexRaw >= FLEX_RAIL_HIGH; }

// ---------------- IMU (MPU6050, no library) ----------------
bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuInit() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  if (!imuWrite(0x6B, 0x00)) return false;  // wake up
  imuWrite(0x1C, 0x00);                     // accel +/-2 g
  imuWrite(0x1B, 0x00);                     // gyro +/-250 deg/s
  imuWrite(0x1A, 0x03);                     // 44 Hz low-pass
  return true;
}

bool imuRead() {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)IMU_ADDR, (size_t)14, true) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) { uint8_t hi = Wire.read(); uint8_t lo = Wire.read(); r[i] = (int16_t)((hi << 8) | lo); }
  ax = r[0] / 16384.0 - IMU_AX_OFF; ay = r[1] / 16384.0 - IMU_AY_OFF; az = r[2] / 16384.0 - IMU_AZ_OFF;
  gx = r[4] / 131.0 - IMU_GX_OFF;   gy = r[5] / 131.0 - IMU_GY_OFF;   gz = r[6] / 131.0 - IMU_GZ_OFF;
  pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958;
  roll = atan2(ay, az) * 57.2958;
  return true;
}

void pollImu() {
  if (!IMU_ENABLED || millis() - lastImu < IMU_MS) return;
  lastImu = millis();
  imuOk = imuRead();
}

// ---------------- control ----------------
Drive &driver() { return (flexion != resistance) ? lowerSv : upperSv; }   // see table above
Drive &other() { return (&driver() == &lowerSv) ? upperSv : lowerSv; }

float modeTarget() { return levelN; }    // V1/V2: constant target = level

void setTargets() {
  if (phase == MODE) { driver().target = modeTarget(); other().target = ANTI_SLACK_N; }
  else { upperSv.target = ANTI_SLACK_N; lowerSv.target = ANTI_SLACK_N; }
}

void control(Drive &s) {                    // on each new sample of this servo's own cell
  float err = s.target - s.cell->F;
  unsigned long now = millis();
  if (phase == HOLD && err > DEADBAND_N) {
    if (!s.windTiming) { s.windTiming = true; s.windSince = now; }
    if (now - s.windSince > HOLD_NO_PROGRESS_MS) {
      char m[64]; snprintf(m, sizeof m, "%s string not reaching anti-slack - released or snagged?", s.name);
      fault(m); return;
    }
  } else {
    s.windTiming = false;
  }
  if (s.bursting || now < s.nextDecision) return;
  if (fabs(err) <= DEADBAND_N) return;
  unsigned long ms = BURST_MIN_MS + (unsigned long)(BURST_PER_N_MS * fabs(err));
  if (ms > BURST_MAX_MS) ms = BURST_MAX_MS;
  if (!svPulse(s, err > 0 ? s.windUs : s.unwindUs)) return;
  s.bursting = true;
  s.burstEnd = now + ms;
}

void endBurst(Drive &s) {
  if (s.bursting && millis() >= s.burstEnd) { svOff(s); s.nextDecision = millis() + SETTLE_MS; }
}

// ---------------- continuous drive and manual controls (V1 + V2) ----------------
int reachCount = 0;
unsigned long manualEnd = 0;

void controlDrive(Drive &s) {               // assistance driving servo: wind continuously until target reached
  if (s.cell->F >= s.target) {
    if (++reachCount >= REACH_CONFIRM) { svOff(s); endMode("target tension reached - movement done"); }
    return;
  }
  reachCount = 0;
  if (s.us != s.windUs) svPulse(s, s.windUs);
}

void controlCont(Drive &s) {                // other servo: follow anti-slack continuously, rest inside the band
  float err = s.target - s.cell->F;
  if (fabs(err) <= DEADBAND_N) { if (s.us) svOff(s); return; }
  int want = err > 0 ? s.windUs : s.unwindUs;
  if (s.us != want) svPulse(s, want);
}

bool manualOk() {
  if (phase == MODE) { Serial.println("# REJECTED while a mode runs - h or x first"); return false; }
  if (!tared) { Serial.println("# REJECTED: no valid tare - strings slack, then t"); return false; }
  allOff();
  upperCell.last = lowerCell.last = millis();
  return true;
}

void startJog(Drive &s, bool wind) {
  if (!manualOk()) return;
  if (!svPulse(s, wind ? s.windUs : s.unwindUs)) return;
  phase = JOG; manualEnd = millis() + JOG_MS;
  Serial.printf("# JOG %s %s at %d us for %lu ms (cap %.1f N)\n", s.name, wind ? "WIND" : "UNWIND", s.us, JOG_MS, CAP_N);
}

void startSlack() {
  if (!manualOk()) return;
  if (!svPulse(upperSv, upperSv.unwindUs) || !svPulse(lowerSv, lowerSv.unwindUs)) return;
  phase = SLACK; manualEnd = millis() + SLACK_MS;
  Serial.printf("# SLACK: unwinding both strings for %lu ms\n", SLACK_MS);
}

void startTaut() {
  if (!manualOk()) return;
  for (Drive *s : {&upperSv, &lowerSv})
    if (s->cell->F < TAUT_N && !svPulse(*s, s->windUs)) return;
  if (!upperSv.us && !lowerSv.us) { Serial.println("# TAUT: both strings already taut"); return; }
  phase = TAUT; manualEnd = millis() + TAUT_MAX_MS;
  Serial.printf("# TAUT: winding until each string reaches %.2f N (max %lu ms)\n", TAUT_N, TAUT_MAX_MS);
}

void manualTick() {
  unsigned long now = millis();
  if (phase == JOG && now >= manualEnd) {
    allOff(); phase = IDLE;
    Serial.printf("# JOG done: upper %+.2f N, lower %+.2f N - NO PULSES\n", upperCell.F, lowerCell.F);
  } else if (phase == SLACK && now >= manualEnd) {
    allOff(); phase = IDLE;
    Serial.println("# SLACK done - NO PULSES. Adjust the load cells, then t (tare, strings slack), then k (taut)");
  } else if (phase == TAUT) {
    for (Drive *s : {&upperSv, &lowerSv})
      if (s->us && s->cell->F >= TAUT_N) { svOff(*s); Serial.printf("# TAUT %s string at %.2f N\n", s->name, s->cell->F); }
    if (!upperSv.us && !lowerSv.us) { phase = IDLE; Serial.println("# TAUT done - NO PULSES"); }
    else if (now >= manualEnd) {
      allOff(); phase = IDLE;
      Serial.println("# TAUT timeout - a string did not reach TAUT_N (slipping / not attached?) - NO PULSES");
    }
  }
}

const char *phaseName() {
  switch (phase) {
    case IDLE: return "IDLE"; case MODE: return "MODE"; case HOLD: return "HOLD";
    case JOG: return "JOG"; case SLACK: return "SLACK"; default: return "TAUT";
  }
}

void printStatus() {
  Serial.printf("# STATUS %s %s %s | level %.2f N (step %.2f, %.1f..%.1f) | anti-slack %.2f N | cap %.1f N | tared %s\n",
                phaseName(), resistance ? "RESISTANCE" : "ASSISTANCE", flexion ? "FLEXION" : "EXTENSION",
                levelN, LEVEL_STEP_N, TARGET_MIN_N, TARGET_MAX_N, ANTI_SLACK_N, CAP_N, tared ? "yes" : "NO");
  Serial.printf("# servos %s: upper wind %d / unwind %d us, lower wind %d / unwind %d us | flex %s | IMU %s\n",
                SERVOS_CALIBRATED ? "calibrated" : "NOT CALIBRATED", UPPER_WIND_US, UPPER_UNWIND_US,
                LOWER_WIND_US, LOWER_UNWIND_US, FLEX_CALIBRATED ? "calibrated" : "NOT calibrated",
                !IMU_ENABLED ? "disabled" : imuOk ? "ok" : "NOT RESPONDING");
  Serial.printf("# mode ends after MODE_TIME_S = %lu s\n", MODE_TIME_S);
}

bool canRun() {
  if (!tared) { Serial.println("# REJECTED: no valid tare - strings slack, then t"); return false; }
  if (!SERVOS_CALIBRATED) { Serial.println("# REJECTED: SERVOS_CALIBRATED = false - run ServoCalUpper/Lower and paste values"); return false; }
  return true;
}

void startMode(bool flex) {
  if (!canRun()) return;
  allOff(); reachCount = 0;
  flexion = flex;
  phase = MODE;
  phaseStart = millis();
  resetDrive(upperSv); resetDrive(lowerSv);
  upperCell.last = lowerCell.last = millis();
  setTargets();
  Serial.printf("# MODE START %s %s: driving %s servo at %.2f N, %s servo anti-slack %.2f N\n",
                resistance ? "RESISTANCE" : "ASSISTANCE", flexion ? "FLEXION" : "EXTENSION",
                driver().name, levelN, other().name, ANTI_SLACK_N);
  Serial.printf("#   ends after %lu s\n", MODE_TIME_S);
}

void endMode(const char *why) {
  allOff();
  phase = HOLD;
  phaseStart = millis();
  resetDrive(upperSv); resetDrive(lowerSv);
  Serial.printf("# MODE END (%s) -> HOLD: both servos anti-slack %.2f N (max %lu s)\n", why, ANTI_SLACK_N, HOLD_MAX_S);
}

void checkPhase() {
  if (phase == MODE) {
    if (millis() - phaseStart >= MODE_TIME_S * 1000UL) endMode("time up");
  }
  if (phase == HOLD && millis() - phaseStart > HOLD_MAX_S * 1000UL) {
    allOff(); phase = IDLE;
    Serial.println("# HOLD timeout -> IDLE, NO PULSES");
  }
}

void handle(char c) {
  if (c == 'x' || c == 'X') { if (phase == IDLE) allOff(); fault("command x"); Serial.println("# IDLE - no pulses"); return; }
  if (c == '+' || c == '-') {
    levelN += (c == '+' ? LEVEL_STEP_N : -LEVEL_STEP_N);
    if (levelN > TARGET_MAX_N) levelN = TARGET_MAX_N;
    if (levelN < TARGET_MIN_N) levelN = TARGET_MIN_N;
    Serial.printf("# LEVEL %.2f N\n", levelN);
    return;
  }
  switch (c | 0x20) {
    case 'a': case 'r':
      if (phase == MODE) { Serial.println("# REJECTED while a mode runs - h or x first"); return; }
      resistance = ((c | 0x20) == 'r');
      Serial.printf("# TYPE %s\n", resistance ? "RESISTANCE" : "ASSISTANCE");
      return;
    case 'f': startMode(true); return;
    case 'e': startMode(false); return;
    case 'h':
      if (!canRun()) return;
      allOff();
      phase = HOLD; phaseStart = millis(); resetDrive(upperSv); resetDrive(lowerSv);
      upperCell.last = lowerCell.last = millis();
      Serial.printf("# HOLD: both servos anti-slack %.2f N (max %lu s)\n", ANTI_SLACK_N, HOLD_MAX_S);
      return;
    case 't':
      if (phase != IDLE) { Serial.println("# REJECTED: x first, then t with strings slack"); return; }
      tared = tareCell(upperCell) & tareCell(lowerCell);
      return;
    case '?': printStatus(); return;
    case '1': startJog(upperSv, true); return;
    case '2': startJog(upperSv, false); return;
    case '3': startJog(lowerSv, true); return;
    case '4': startJog(lowerSv, false); return;
    case 's': startSlack(); return;
    case 'k': startTaut(); return;
    default: Serial.printf("# unknown '%c' - ? for status\n", c);
  }
}

void printLine() {
  if (millis() - lastPrint < PRINT_MS) return;
  lastPrint = millis();
  Serial.printf("C,%lu,%s,%s,%s,%.2f,%.3f,%.3f,%.2f,%.2f,%d,%d,%.0f,%.3f",
                millis(), phaseName(), resistance ? "RESIST" : "ASSIST", flexion ? "FLEX" : "EXT", levelN,
                upperCell.F, lowerCell.F, phase == IDLE ? 0.0f : upperSv.target, phase == IDLE ? 0.0f : lowerSv.target,
                upperSv.us, lowerSv.us, flexRaw, flexPos);
  if (IMU_ENABLED) Serial.printf(",%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f", ax, ay, az, gx, gy, gz, pitch, roll);
  Serial.println();
}

void setup() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  for (Cell *c : {&upperCell, &lowerCell}) { pinMode(c->dt, INPUT_PULLUP); pinMode(c->sck, OUTPUT); digitalWrite(c->sck, LOW); }
  analogSetPinAttenuation(FLEX_PIN, ADC_11db);
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# V1_TimeStop (not committed, not G0-reviewed) - SAFE STATE: NO PULSES");
  Serial.println("# a assist | r resist | f flexion | e extension | + / - level | h hold | x STOP | t tare | ? status");
  Serial.println("# manual: 1/2 upper wind/unwind | 3/4 lower wind/unwind | s slack both | k taut both");
  Serial.print("# C,t_ms,phase,type,move,level_N,F_upper_N,F_lower_N,T_upper_N,T_lower_N,us_upper,us_lower,flex_raw,flex_pos");
  Serial.println(IMU_ENABLED ? ",ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg" : "");
  if (IMU_ENABLED) { imuOk = imuInit() && imuRead(); Serial.printf("# IMU %s\n", imuOk ? "ok" : "NOT RESPONDING - check SDA 21 / SCL 22 / 3V3"); }
  tared = tareCell(upperCell) & tareCell(lowerCell);
  printStatus();
}

void loop() {
  pollCell(upperCell);
  pollCell(lowerCell);
  pollFlex();
  pollImu();
  if (phase != IDLE) {
    if (millis() - upperCell.last > SILENT_MS || millis() - lowerCell.last > SILENT_MS) fault("load cell silent");
  }
  checkPhase();
  if (phase == MODE || phase == HOLD) {
    setTargets();
    if (phase == MODE && CONTINUOUS_DRIVE) {
      Drive &d = driver(), &o = other();
      if (d.cell->fresh) { if (resistance) control(d); else controlDrive(d); }
      if (phase == MODE && o.cell->fresh) controlCont(o);
    } else {
      if (upperCell.fresh) control(upperSv);
      if (lowerCell.fresh) control(lowerSv);
    }
    endBurst(upperSv);
    endBurst(lowerSv);
  } else if (phase != IDLE) {
    manualTick();
  }
  upperCell.fresh = lowerCell.fresh = false;
  printLine();
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ') handle(c);
  }
}
