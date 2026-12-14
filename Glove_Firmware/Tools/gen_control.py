#!/usr/bin/env python3
"""Generates the four control-loop sketches from one core so they stay identical except where they differ."""
import pathlib, sys

OUT = pathlib.Path(__file__).resolve().parent.parent / "Control"   # regenerates all four control versions

LOOP_NOTE = r"""//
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
"""


MANUAL_PARAMS = r"""// ---- manual controls (added 1 Dec, V1 + V2) ----
const unsigned long JOG_MS = 1000;          // 1-4: run one servo this long
const unsigned long SLACK_MS = 1500;        // s: unwind both strings this long
const float TAUT_N = 0.3;                   // k: wind each string until it reaches this
const unsigned long TAUT_MAX_MS = 5000;     // k: give up after this long
"""

V1_PARAMS = r"""// ---- V1: continuous drive (added 1 Dec) ----
const bool CONTINUOUS_DRIVE = true;         // assistance: driving servo runs continuously (not bursts) until its
                                            // string reaches the target (= movement done) or MODE_TIME_S
const int REACH_CONFIRM = 2;                // samples at/above target needed to count as "reached"
""" + MANUAL_PARAMS

V2_PARAMS = r"""// ---- V2: continuous drive (added 1 Dec) ----
const bool CONTINUOUS_DRIVE = true;         // assistance: driving servo winds continuously (not bursts) up to the
                                            // target tension, rests there, resumes when it drops; the FLEX
                                            // sensor ends the movement (or MODE_MAX_S)
const int REACH_CONFIRM = 2;                // flex samples past the stop threshold needed to end the mode
// ---- V2: auto increase (assist as needed, assistance only) ----
const bool AUTO_INCREASE = true;            // finger stalled while the string is at target -> raise the target
const unsigned long AUTO_STALL_MS = 1000;   // no progress for this long = stalled
const float AUTO_PROGRESS = 0.02;           // flex_pos change that counts as progress
const float AUTO_STEP_N = 0.2;              // target added per stall
const float AUTO_MAX_N = 2.5;               // auto never raises the target above this (CAP_N 3.0 still applies)
""" + MANUAL_PARAMS

V1_NOTE_EXTRA = r"""//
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
"""

V2_NOTE_EXTRA = r"""//
//   ADDED 1 Dec (same as V1):
//   - Continuous motion. In ASSISTANCE the driving servo winds continuously at its wind pulse up to the
//     target tension, stops while it is at/above the target, and winds again when the tension drops below
//     target - DEADBAND_N (unwinds continuously if it is more than DEADBAND_N above the target).
//     The MOVEMENT ENDS ON THE FLEX SENSOR: flexion at FLEX_STOP_FLEXION (fully closed), extension at
//     FLEX_STOP_EXTENSION (fully open), each confirmed over REACH_CONFIRM samples; MODE_MAX_S is the
//     safety limit (60 s). The other servo follows continuously (anti-slack). RESISTANCE and HOLD use bursts.
//   - FLEX STATE. flex_pos is shown as OPEN (<= FLEX_STOP_EXTENSION), CLOSED (>= FLEX_STOP_FLEXION) or HALF,
//     as the last column of the C line and as a "# FLEX ..." line whenever it changes. Flexion runs until
//     the state shows CLOSED, extension until it shows OPEN.
//   - AUTO INCREASE (assist as needed). If the finger stops moving (flex_pos changes < AUTO_PROGRESS for
//     AUTO_STALL_MS) while the driving string is at its target, the target rises by AUTO_STEP_N, again
//     each stall, up to AUTO_MAX_N, until the finger reaches fully closed / open. Starts again from the
//     level at every f / e. Prints "# AUTO: ..."; T_upper / T_lower in the C line show the live target.
//   - Manual control (IDLE or HOLD):  1 / 2 = upper wind / unwind,  3 / 4 = lower wind / unwind (JOG_MS each)
//   - Adjusting the load cells:  s = slack both strings (unwind SLACK_MS)  -> adjust -> t (tare, slack)
//                                k = taut: wind each string until it reaches TAUT_N (max TAUT_MAX_MS)
//     All of these keep the CAP_N / invalid / silent-cell stops.
"""

V1_XFUNCS = r"""// ---------------- continuous drive and manual controls (V1 + V2) ----------------
int reachCount = 0;
unsigned long manualEnd = 0;

__CONTROLDRIVE__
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

"""

CD_V1 = r"""void controlDrive(Drive &s) {               // assistance driving servo: wind continuously until target reached
  if (s.cell->F >= s.target) {
    if (++reachCount >= REACH_CONFIRM) { svOff(s); endMode("target tension reached - movement done"); }
    return;
  }
  reachCount = 0;
  if (s.us != s.windUs) svPulse(s, s.windUs);
}
"""

CD_V2 = r"""void controlDrive(Drive &s) {               // assistance driving servo: continuous; the flex sensor ends the mode
  float F = s.cell->F;
  if (F > s.target + DEADBAND_N) { if (s.us != s.unwindUs) svPulse(s, s.unwindUs); return; }  // too tight: let out
  if (F >= s.target) { if (s.us) svOff(s); return; }                                         // at target: rest
  if (s.us == 0 && F > s.target - DEADBAND_N) return;                                         // resting: wait for a real drop
  if (s.us != s.windUs) svPulse(s, s.windUs);                                                 // below target: wind
}
"""

V1_PHASENAME = r"""const char *phaseName() {
  switch (phase) {
    case IDLE: return "IDLE"; case MODE: return "MODE"; case HOLD: return "HOLD";
    case JOG: return "JOG"; case SLACK: return "SLACK"; default: return "TAUT";
  }
}"""

V1_CASES = r"""    case '1': startJog(upperSv, true); return;
    case '2': startJog(upperSv, false); return;
    case '3': startJog(lowerSv, true); return;
    case '4': startJog(lowerSv, false); return;
    case 's': startSlack(); return;
    case 'k': startTaut(); return;
"""

V1_LOOP = r"""  if (phase == MODE || phase == HOLD) {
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
"""

LOOP_ORIG = '  if (phase != IDLE) {\n    setTargets();\n    if (upperCell.fresh) control(upperSv);\n    if (lowerCell.fresh) control(lowerSv);\n    endBurst(upperSv);\n    endBurst(lowerSv);\n  }\n'

VERSIONS = {
 "V1_TimeStop": dict(
  title="V1 - TIME STOP (load cell feedback only)",
  note=r"""// VERSION NOTE
//   Simplest version, the one to present. Feedback from the load cells only.
//   You switch flexion / extension from the laptop (f / e). The driving servo holds a CONSTANT target
//   tension (the level, changed with + / -). The mode ends after MODE_TIME_S seconds; then both servos
//   hold anti-slack. The flex sensor and IMU are only printed - they do not affect control.
//   V1 cannot see where the finger is: at the end of the range the force on the finger is limited by
//   the target tension (and CAP_N), not by position. Set MODE_TIME_S to the time a full movement takes.
""" + V1_NOTE_EXTRA,
  params=r"""// ---- V1: when a mode ends ----
const unsigned long MODE_TIME_S = 5;        // mode runs this long, then both servos hold anti-slack
""" + V1_PARAMS,
  flex_ctrl=False, taper=False, imu_safety=False),
 "V2_FlexStop": dict(
  title="V2 - FLEX STOP (load cell feedback, flex sensor ends the mode)",
  note=r"""// VERSION NOTE
//   Same loop as V1 (load cell feedback, constant target set by + / -, flexion / extension chosen on the
//   laptop), but the mode ends when the FLEX SENSOR reaches the end of the movement:
//     flexion   ends when flex_pos >= FLEX_STOP_FLEXION   (finger closed enough)
//     extension ends when flex_pos <= FLEX_STOP_EXTENSION (finger open enough)
//   then both servos hold anti-slack. MODE_MAX_S is a safety time limit if the threshold is never reached.
//   A mode will not start if the finger is already past its end threshold.
//   Needs the flex calibration (Flex/FlexCal) pasted below and FLEX_CALIBRATED = true.
""" + V2_NOTE_EXTRA,
  params=r"""// ---- V2: when a mode ends ----
const float FLEX_STOP_FLEXION = 0.85;       // flexion ends when flex shows CLOSED (flex_pos >= this; 0 open .. 1 closed)
const float FLEX_STOP_EXTENSION = 0.15;     // extension ends when flex shows OPEN (flex_pos <= this)
const unsigned long MODE_MAX_S = 60;        // safety only: end the mode anyway after this long
// ---- V2: flex state shown as OPEN / HALF / CLOSED (same thresholds as the mode end) ----
const float FLEX_STATE_HYST = 0.03;         // leave CLOSED below STOP_FLEXION - this, OPEN above STOP_EXTENSION + this
const char *FLEX_NAMES[] = {"OPEN", "HALF", "CLOSED"};
int flexState = -1;                         // -1 unknown, 0 OPEN, 1 HALF, 2 CLOSED
""" + V2_PARAMS,
  flex_ctrl=True, taper=False, imu_safety=False),
 "V3_FlexTarget": dict(
  title="V3 - FLEX-SHAPED TARGET (intended control loop)",
  note=r"""// VERSION NOTE
//   The originally intended loop. As V2 (flex sensor ends the mode), and the flex sensor also shapes the
//   driving servo's target: full level target for most of the movement, then it tapers down to
//   ANTI_SLACK_N over the last part (progress TAPER_START .. 1) for a soft end instead of a hard stop.
//     progress = flex_pos (flexion)  or  1 - flex_pos (extension);  0 = start of movement, 1 = end
//   The taper applies in assistance and resistance. Change shapeTarget() to try other profiles.
//   For completeness - V1 and V2 are the versions to present.
""",
  params=r"""// ---- V3: when a mode ends ----
const float FLEX_STOP_FLEXION = 0.85;       // flexion ends at flex_pos >= this (0 open .. 1 closed)
const float FLEX_STOP_EXTENSION = 0.15;     // extension ends at flex_pos <= this
const unsigned long MODE_MAX_S = 15;        // safety: end the mode anyway after this long
// ---- V3: target shaping ----
const float TAPER_START = 0.70;             // progress at which the target starts tapering to anti-slack
""",
  flex_ctrl=True, taper=True, imu_safety=False),
 "V4_FlexImu": dict(
  title="V4 - FLEX-SHAPED TARGET + IMU SAFETY",
  note=r"""// VERSION NOTE
//   V3 plus the IMU (MPU6050) as a safety monitor. During a mode, if the hand moves suddenly or is at an
//   unsafe angle, the mode PAUSES (ends -> both servos hold anti-slack):
//     |gyro| on any axis > GYRO_LIMIT_DPS          (sudden rotation / shake)
//     | |accel| - 1 g | > ACCEL_DEV_LIMIT_G        (jerk / impact)
//     |pitch| or |roll| > TILT_LIMIT_DEG           (unsafe angle; 90 = effectively off until decided)
//   No IMU reply -> modes refused / stopped. Needs Flex/FlexCal and IMU/ImuCal values pasted below.
//   For completeness - V1 and V2 are the versions to present. The IMU is not fitted yet.
""",
  params=r"""// ---- V4: when a mode ends ----
const float FLEX_STOP_FLEXION = 0.85;       // flexion ends at flex_pos >= this (0 open .. 1 closed)
const float FLEX_STOP_EXTENSION = 0.15;     // extension ends at flex_pos <= this
const unsigned long MODE_MAX_S = 15;        // safety: end the mode anyway after this long
// ---- V4: target shaping ----
const float TAPER_START = 0.70;             // progress at which the target starts tapering to anti-slack
// ---- V4: IMU safety pause ----
const float GYRO_LIMIT_DPS = 200.0;         // any axis above this -> pause
const float ACCEL_DEV_LIMIT_G = 0.7;        // | |a| - 1 g | above this -> pause
const float TILT_LIMIT_DEG = 90.0;          // |pitch| or |roll| above this -> pause (90 = off)
""",
  flex_ctrl=True, taper=True, imu_safety=True),
}

CORE_TOP = r"""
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
const bool IMU_ENABLED = __IMU_DEFAULT__;   // true once the MPU6050 is wired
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
"""

CORE_BODY = r"""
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

enum Phase { IDLE, MODE, HOLD__XPHASES__ };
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
__IMU_SAFETY__}

// ---------------- control ----------------
Drive &driver() { return (flexion != resistance) ? lowerSv : upperSv; }   // see table above
Drive &other() { return (&driver() == &lowerSv) ? upperSv : lowerSv; }

__TARGET_FN__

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

__XFUNCS____PHASENAME__

void printStatus() {
  Serial.printf("# STATUS %s %s %s | level %.2f N (step %.2f, %.1f..%.1f) | anti-slack %.2f N | cap %.1f N | tared %s\n",
                phaseName(), resistance ? "RESISTANCE" : "ASSISTANCE", flexion ? "FLEXION" : "EXTENSION",
                levelN, LEVEL_STEP_N, TARGET_MIN_N, TARGET_MAX_N, ANTI_SLACK_N, CAP_N, tared ? "yes" : "NO");
  Serial.printf("# servos %s: upper wind %d / unwind %d us, lower wind %d / unwind %d us | flex %s | IMU %s\n",
                SERVOS_CALIBRATED ? "calibrated" : "NOT CALIBRATED", UPPER_WIND_US, UPPER_UNWIND_US,
                LOWER_WIND_US, LOWER_UNWIND_US, FLEX_CALIBRATED ? "calibrated" : "NOT calibrated",
                !IMU_ENABLED ? "disabled" : imuOk ? "ok" : "NOT RESPONDING");
__STATUS_EXTRA__}

bool canRun() {
  if (!tared) { Serial.println("# REJECTED: no valid tare - strings slack, then t"); return false; }
  if (!SERVOS_CALIBRATED) { Serial.println("# REJECTED: SERVOS_CALIBRATED = false - run ServoCalUpper/Lower and paste values"); return false; }
__CANRUN_EXTRA__  return true;
}

void startMode(bool flex) {
  if (!canRun()) return;
__START_CHECK____XSTART__  flexion = flex;
  phase = MODE;
  phaseStart = millis();
  resetDrive(upperSv); resetDrive(lowerSv);
  upperCell.last = lowerCell.last = millis();
  setTargets();
  Serial.printf("# MODE START %s %s: driving %s servo at %.2f N, %s servo anti-slack %.2f N\n",
                resistance ? "RESISTANCE" : "ASSISTANCE", flexion ? "FLEXION" : "EXTENSION",
                driver().name, levelN, other().name, ANTI_SLACK_N);
__END_DESC__
}

void endMode(const char *why) {
__XEND__  phase = HOLD;
  phaseStart = millis();
  resetDrive(upperSv); resetDrive(lowerSv);
  Serial.printf("# MODE END (%s) -> HOLD: both servos anti-slack %.2f N (max %lu s)\n", why, ANTI_SLACK_N, HOLD_MAX_S);
}

void checkPhase() {
  if (phase == MODE) {
__END_CHECK__  }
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
__XHOLD__      phase = HOLD; phaseStart = millis(); resetDrive(upperSv); resetDrive(lowerSv);
      upperCell.last = lowerCell.last = millis();
      Serial.printf("# HOLD: both servos anti-slack %.2f N (max %lu s)\n", ANTI_SLACK_N, HOLD_MAX_S);
      return;
    case 't':
      if (phase != IDLE) { Serial.println("# REJECTED: x first, then t with strings slack"); return; }
      tared = tareCell(upperCell) & tareCell(lowerCell);
      return;
    case '?': printStatus(); return;
__XCASES__    default: Serial.printf("# unknown '%c' - ? for status\n", c);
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
  Serial.println("\n# __NAME__ (not committed, not G0-reviewed) - SAFE STATE: NO PULSES");
  Serial.println("# a assist | r resist | f flexion | e extension | + / - level | h hold | x STOP | t tare | ? status");
__XHELP__  Serial.print("# C,t_ms,phase,type,move,level_N,F_upper_N,F_lower_N,T_upper_N,T_lower_N,us_upper,us_lower,flex_raw,flex_pos");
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
__XLOOP__  upperCell.fresh = lowerCell.fresh = false;
  printLine();
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ') handle(c);
  }
}
"""

TARGET_AUTO = r"""float autoBoost = 0;                        // V2: added to the level while the finger is stalled (assistance)
float autoBest = 0;                         // best progress so far this mode (0 start .. 1 end)
unsigned long autoSince = 0;                // last time the finger made progress
float modeTarget() {                        // V2: level + auto boost, never above max(level, AUTO_MAX_N)
  float top = fmaxf(levelN, AUTO_MAX_N), t = levelN + autoBoost;
  return t > top ? top : t;
}
void autoReset(bool flex) { autoBoost = 0; autoBest = flex ? flexPos : 1.0f - flexPos; autoSince = millis(); }
void autoTick() {                           // on each new flex sample in MODE
  if (!AUTO_INCREASE || resistance) return;
  float prog = flexion ? flexPos : 1.0f - flexPos;
  if (prog >= autoBest + AUTO_PROGRESS) { autoBest = prog; autoSince = millis(); return; }   // still moving
  Drive &d = driver();
  if (d.cell->F < d.target - DEADBAND_N) { autoSince = millis(); return; }   // still winding up to the target
  if (millis() - autoSince < AUTO_STALL_MS) return;
  autoSince = millis();
  if (modeTarget() >= fmaxf(levelN, AUTO_MAX_N)) return;                     // at the ceiling already
  autoBoost += AUTO_STEP_N;
  Serial.printf("# AUTO: finger stalled at pos %.2f -> target %.2f N\n", flexPos, modeTarget());
}"""

TARGET_CONST = r"""float modeTarget() { return levelN; }    // V1/V2: constant target = level"""
TARGET_TAPER = r"""float progress() { return flexion ? flexPos : 1.0f - flexPos; }   // 0 start of movement .. 1 end

// V3/V4 target shaping: full level, tapering to anti-slack over progress TAPER_START .. 1.
float shapeTarget(float level, float p) {
  if (isnan(p) || p <= TAPER_START) return level;
  float s = 1.0f - (p - TAPER_START) / (1.0f - TAPER_START);
  if (s < 0) s = 0;
  float t = ANTI_SLACK_N + (level - ANTI_SLACK_N) * s;
  return t < ANTI_SLACK_N ? ANTI_SLACK_N : t;
}

float modeTarget() { return shapeTarget(levelN, progress()); }"""

END_V1 = r"""    if (millis() - phaseStart >= MODE_TIME_S * 1000UL) endMode("time up");
"""
END_FLEX = r"""    if (flexAtRail()) { fault("flex sensor reading at a rail - wiring?"); return; }
    if (flexion && flexPos >= FLEX_STOP_FLEXION) endMode("flex reached FLEX_STOP_FLEXION");
    else if (!flexion && flexPos <= FLEX_STOP_EXTENSION) endMode("flex reached FLEX_STOP_EXTENSION");
    else if (millis() - phaseStart >= MODE_MAX_S * 1000UL) endMode("safety time limit MODE_MAX_S - threshold not reached");
"""
END_FLEX_V2 = r"""    if (flexAtRail()) { fault("flex sensor reading at a rail - wiring?"); return; }
    static unsigned long flexSeen = 0;          // count each new flex sample once
    if (lastFlex != flexSeen) {
      flexSeen = lastFlex;
      autoTick();
      if ((flexion && flexPos >= FLEX_STOP_FLEXION) || (!flexion && flexPos <= FLEX_STOP_EXTENSION)) {
        if (++reachCount >= REACH_CONFIRM) endMode(flexion ? "flex shows CLOSED - flexion done" : "flex shows OPEN - extension done");
      } else reachCount = 0;
    }
    if (phase == MODE && millis() - phaseStart >= MODE_MAX_S * 1000UL) endMode("safety time limit MODE_MAX_S - threshold not reached");
"""

FLEX_STATE_V2 = r"""  if (FLEX_CALIBRATED && flexFull) {        // V2: OPEN / HALF / CLOSED from the mode-end thresholds
    int st = flexState;
    if (flexPos >= FLEX_STOP_FLEXION) st = 2;
    else if (flexPos <= FLEX_STOP_EXTENSION) st = 0;
    else if (st < 0 || (st == 2 && flexPos < FLEX_STOP_FLEXION - FLEX_STATE_HYST)
             || (st == 0 && flexPos > FLEX_STOP_EXTENSION + FLEX_STATE_HYST)) st = 1;
    if (st != flexState) { flexState = st; Serial.printf("# FLEX %s (pos %.2f, raw %.0f)\n", FLEX_NAMES[st], flexPos, flexRaw); }
  }
"""

START_FLEX = r"""  if (flexAtRail()) { Serial.println("# REJECTED: flex sensor reading at a rail - check wiring"); return; }
  if (flex && flexPos >= FLEX_STOP_FLEXION) { Serial.println("# REJECTED: finger already past FLEX_STOP_FLEXION"); return; }
  if (!flex && flexPos <= FLEX_STOP_EXTENSION) { Serial.println("# REJECTED: finger already past FLEX_STOP_EXTENSION"); return; }
"""
CANRUN_FLEX = r"""  if (!FLEX_CALIBRATED) { Serial.println("# REJECTED: FLEX_CALIBRATED = false - run Flex/FlexCal and paste values"); return false; }
"""
CANRUN_IMU = r"""  if (!IMU_ENABLED || !imuOk) { Serial.println("# REJECTED: V4 needs the IMU - IMU_ENABLED true and responding"); return false; }
"""
IMU_SAFETY = r"""  if (phase != MODE) return;
  if (!imuOk) { fault("IMU not responding"); return; }
  char m[64];
  if (fabs(gx) > GYRO_LIMIT_DPS || fabs(gy) > GYRO_LIMIT_DPS || fabs(gz) > GYRO_LIMIT_DPS) {
    snprintf(m, sizeof m, "SAFETY PAUSE: rotation %.0f/%.0f/%.0f deg/s", gx, gy, gz); endMode(m);
  } else if (fabs(sqrt(ax * ax + ay * ay + az * az) - 1.0) > ACCEL_DEV_LIMIT_G) {
    snprintf(m, sizeof m, "SAFETY PAUSE: jerk |a| = %.2f g", sqrt(ax * ax + ay * ay + az * az)); endMode(m);
  } else if (fabs(pitch) > TILT_LIMIT_DEG || fabs(roll) > TILT_LIMIT_DEG) {
    snprintf(m, sizeof m, "SAFETY PAUSE: tilt pitch %.0f roll %.0f deg", pitch, roll); endMode(m);
  }
"""

for name, v in VERSIONS.items():
    src = f"// {name} - Rehab glove control loop, {v['title']}\n" + v["note"] + LOOP_NOTE
    src += CORE_TOP.replace("__IMU_DEFAULT__", "true" if v["imu_safety"] else "false")
    src += v["params"]
    body = CORE_BODY
    body = body.replace("__TARGET_FN__", TARGET_AUTO if name == "V2_FlexStop" else TARGET_TAPER if v["taper"] else TARGET_CONST)
    body = body.replace("__END_CHECK__", END_FLEX_V2 if name == "V2_FlexStop" else END_FLEX if v["flex_ctrl"] else END_V1)
    body = body.replace("__START_CHECK__", START_FLEX if v["flex_ctrl"] else "")
    body = body.replace("__CANRUN_EXTRA__", (CANRUN_FLEX if v["flex_ctrl"] else "") + (CANRUN_IMU if v["imu_safety"] else ""))
    body = body.replace("__IMU_SAFETY__", IMU_SAFETY if v["imu_safety"] else "")
    if v["flex_ctrl"]:
        end_desc = '  Serial.printf("#   ends at the flex threshold (safety max %lu s)\\n", MODE_MAX_S);'
        status = r"""  Serial.printf("# mode ends: flexion at flex_pos >= %.2f, extension at <= %.2f, safety max %lu s\n",
                FLEX_STOP_FLEXION, FLEX_STOP_EXTENSION, MODE_MAX_S);
"""
    else:
        end_desc = '  Serial.printf("#   ends after %lu s\\n", MODE_TIME_S);'
        status = r"""  Serial.printf("# mode ends after MODE_TIME_S = %lu s\n", MODE_TIME_S);
"""
    body = body.replace("__END_DESC__", end_desc)
    body = body.replace("__STATUS_EXTRA__", status)
    body = body.replace("__NAME__", name)
    v1 = name in ("V1_TimeStop", "V2_FlexStop")    # V1 extras (manual keys, continuous drive) also in V2
    PHASENAME_ORIG = 'const char *phaseName() { return phase == IDLE ? "IDLE" : phase == MODE ? "MODE" : "HOLD"; }'
    body = body.replace("__XPHASES__", ", JOG, SLACK, TAUT" if v1 else "")
    body = body.replace("__XFUNCS__", V1_XFUNCS.replace("__CONTROLDRIVE__", CD_V1 if name == "V1_TimeStop" else CD_V2) if v1 else "")
    body = body.replace("__PHASENAME__", V1_PHASENAME if v1 else PHASENAME_ORIG)
    body = body.replace("__XSTART__", ("  allOff(); reachCount = 0; autoReset(flex);\n" if name == "V2_FlexStop" else "  allOff(); reachCount = 0;\n") if v1 else "")
    body = body.replace("__XEND__", "  allOff();\n" if v1 else "")
    body = body.replace("__XHOLD__", "      allOff();\n" if v1 else "")
    body = body.replace("__XCASES__", V1_CASES if v1 else "")
    body = body.replace("__XHELP__", '  Serial.println("# manual: 1/2 upper wind/unwind | 3/4 lower wind/unwind | s slack both | k taut both");\n' if v1 else "")
    body = body.replace("__XLOOP__", V1_LOOP if v1 else LOOP_ORIG)
    if name == "V2_FlexStop":
        for a, b in [
            ("  flexPos = FLEX_CALIBRATED ? flexNormalise(flexRaw) : NAN;\n",
             "  flexPos = FLEX_CALIBRATED ? flexNormalise(flexRaw) : NAN;\n" + FLEX_STATE_V2),
            ("                upperSv.us, lowerSv.us, flexRaw, flexPos);\n",
             "                upperSv.us, lowerSv.us, flexRaw, flexPos);\n  Serial.printf(\",%s\", flexState < 0 ? \"-\" : FLEX_NAMES[flexState]);\n"),
            ('us_upper,us_lower,flex_raw,flex_pos");', 'us_upper,us_lower,flex_raw,flex_pos,flex_state");'),
        ]:
            assert body.count(a) == 1, a
            body = body.replace(a, b)
    src += body
    p = OUT / name / f"{name}.ino"
    p.write_text(src)
    print("wrote", p, len(src.splitlines()), "lines")
