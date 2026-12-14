// ServoCalLower - calibrate the LOWER servo (D32). Not committed, not G0-reviewed.
//
// NOTE: finds what the control loop needs for this servo:
//   STOP_US        middle of the dead band (no motion)
//   which side WINDS (raises tension on the lower cell) and which UNWINDS
//   LOWER_WIND_US / LOWER_UNWIND_US: slowest moving pulse on each side, adjusted so wind and unwind
//                  run at about the same speed (tension loop needs both directions alike).
//   The other servo (D33) is held LOW. Both cells watched: stop at |F| > CAP_N, invalid or silent cell.
//
// PROCEDURE (string through the lower cell, LIGHT PRELOAD 0.2-0.5 N - just taut - so both
//            directions show on the cell; a slack string hides unwinding):
//   1. Boot / t : tares both cells with the preload on.
//   2. s : automatic sweep. High side STOP_GUESS -> US_MAX, then low side STOP_GUESS -> US_MIN, in STEP_US steps
//          of STEP_MS; each side stops at the first step that changes the lower cell by > MOVE_N.
//          Prints both edges and STOP_US = midpoint. Watch the servo: if it turns before the sweep
//          notices, type x - the last SWEEP,<us> line is the edge.
//   3. If a side says "none", find it by hand: p<us> runs one pulse for RUN_MS, e.g. p1545, p1540 ...
//      The last pulse that moves is the edge.
//   4. Direction: each run prints "lower cell change ... WINDS / UNWINDS". The side that WINDS gives
//      LOWER_WIND_US, the other side LOWER_UNWIND_US.
//   5. Speed match: start at the two edges. Each run prints the force RATE (N/s) on the lower cell;
//      move the faster side 1-2 us toward STOP_US (or the slower side away) until wind and unwind
//      look and measure about the same. (30 Nov upper-servo-A result: wind 1435, unwind 1550.)
//   6. Paste LOWER_WIND_US / LOWER_UNWIND_US into Servos/ServoTest and every Control/V* file;
//      set SERVOS_CALIBRATED = true once BOTH servos are done.
// Commands (+ Enter): p<us>  s  x (stop)  t (re-tare). Serial 115200. Hand on the servo DC plug.

// ---------------- PINS ----------------
const int SERVO_PIN = 32;              // LOWER servo, 330R in line, 10k signal-to-GND
const int OTHER_SERVO_PIN = 33;      // held LOW
const int UPPER_DT = 13, UPPER_SCK = 14;    // upper load cell = physical cell A (FINAL pins)
const int LOWER_DT = 15, LOWER_SCK = 2;     // lower load cell = physical cell B
const int OWN_CELL = 1;               // 0 = upper, 1 = lower: the cell on this servo's string

// ---------------- CALIBRATED VALUES (load cells) ----------------
const float UPPER_K_COUNTS_PER_N = 23189.0;
const float LOWER_K_COUNTS_PER_N = 23897.0;
const long TARE_MIN = 100000, TARE_MAX = 700000;

// ---------------- PARAMETERS ----------------
const int US_MIN = 1300, US_MAX = 1600;     // allowed pulse range
const unsigned long RUN_MS = 1000;          // p<us> run length
const float CAP_N = 2.0;                    // stop above this on either cell
const unsigned long SILENT_MS = 300;
const int STOP_GUESS = 1500;                // sweep start (nominal stop)
const int STEP_US = 5;                      // sweep step
const unsigned long STEP_MS = 400;          // time per sweep step
const float MOVE_N = 0.05;                  // own-cell change counted as motion

struct Cell { const char *name; int dt, sck; float k; double R0; float F; unsigned long last; };
Cell cells[2] = {{"upper", UPPER_DT, UPPER_SCK, UPPER_K_COUNTS_PER_N}, {"lower", LOWER_DT, LOWER_SCK, LOWER_K_COUNTS_PER_N}};

bool running = false, attached = false, tared = false;
unsigned long runStart = 0, stepStart = 0, gapStart = 0;
float startF = 0;
int runUs = 0;
int sweepPhase = 0, sweepUs = 0, hiEdge = -1, loEdge = -1;   // sweepPhase 0 off, 1 high, 2 low
bool gapWaiting = false;

bool hxRead(Cell &c, long &v) {
  if (digitalRead(c.dt) == HIGH) return false;
  v = 0;
  noInterrupts();
  for (int i = 0; i < 25; i++) {
    digitalWrite(c.sck, HIGH); delayMicroseconds(1);
    if (i < 24) v = (v << 1) | digitalRead(c.dt);
    digitalWrite(c.sck, LOW); delayMicroseconds(1);
  }
  interrupts();
  if (v & 0x800000) v -= 0x1000000;
  return true;
}
bool hxValid(long v) { return v != -1 && v != 0 && v != 0x7FFFFF && v != -0x800000; }

void writeUs(int us) { ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)us * 65536ULL / 20000ULL)); runUs = us; }

void stopRun(const char *why, bool keepSweep = false) {
  if (attached) { ledcWrite(SERVO_PIN, 0); delay(20); ledcDetach(SERVO_PIN); attached = false; }
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  if (!keepSweep) { sweepPhase = 0; gapWaiting = false; }
  if (!running) return;
  running = false;
  float dF = cells[OWN_CELL].F - startF;
  float secs = (millis() - runStart) / 1000.0;
  Serial.printf("# STOP (%s) at %d us - NO PULSES\n", why, runUs);
  Serial.printf("# %s cell change %+.3f N, rate %+.2f N/s -> %s\n", cells[OWN_CELL].name, dF, secs > 0 ? dF / secs : 0,
                dF > MOVE_N ? "WINDS (tension rose)" : dF < -MOVE_N ? "UNWINDS (tension fell)" : "no change");
}

bool startRun(int us) {
  if (!tared) { Serial.println("# REJECTED: no valid tare (t)"); return false; }
  if (running) { Serial.println("# REJECTED: running, wait for STOP"); return false; }
  if (us < US_MIN || us > US_MAX) { Serial.printf("# REJECTED %d us (allowed %d..%d)\n", us, US_MIN, US_MAX); return false; }
  if (!ledcAttach(SERVO_PIN, 50, 16)) { Serial.println("# ERROR ledcAttach failed"); return false; }
  attached = true; writeUs(us);
  running = true; runStart = millis(); startF = cells[OWN_CELL].F;
  for (Cell &c : cells) c.last = millis();
  return true;
}

bool tareAll() {
  bool ok = true;
  for (Cell &c : cells) {
    double s = 0; int n = 0; long v; unsigned long t = millis();
    while (n < 20 && millis() - t < 4000) {
      if (!hxRead(c, v)) continue;
      if (!hxValid(v)) { ok = false; break; }
      s += v; n++;
    }
    if (n < 20) { Serial.printf("# ERROR tare %s failed - servo locked out\n", c.name); ok = false; continue; }
    c.R0 = s / n; c.F = 0; c.last = millis();
    if (c.R0 < TARE_MIN || c.R0 > TARE_MAX) { Serial.printf("# ERROR tare %s R0=%.0f outside window\n", c.name, c.R0); ok = false; }
    else Serial.printf("# TARE %s R0=%.0f\n", c.name, c.R0);
  }
  return ok;
}

void startSweepSide(int side) {
  sweepPhase = side; sweepUs = STOP_GUESS;
  if (!startRun(sweepUs)) { sweepPhase = 0; return; }
  stepStart = millis();
  Serial.printf("# SWEEP %s side from %d us\nSWEEP,%d\n", side == 1 ? "high" : "low", sweepUs, sweepUs);
}

void finishSweep() {
  sweepPhase = 0;
  Serial.printf("# SWEEP RESULT LOWER: high edge %d us, low edge %d us\n", hiEdge, loEdge);
  if (hiEdge > 0 && loEdge > 0)
    Serial.printf("# STOP_US = %d us, dead band %d..%d us. Now check direction and speed with p%d and p%d\n",
                  (hiEdge + loEdge) / 2, loEdge + STEP_US, hiEdge - STEP_US, hiEdge, loEdge);
  else Serial.println("# an edge was not found - preload too low / string slack? Find it by hand with p<us>.");
}

void sweepTick() {
  if (gapWaiting && millis() - gapStart >= 1000) { gapWaiting = false; startSweepSide(2); return; }
  if (sweepPhase == 0 || !running || millis() - stepStart < STEP_MS) return;
  float dF = cells[OWN_CELL].F - startF;
  int next = sweepUs + (sweepPhase == 1 ? STEP_US : -STEP_US);
  bool moved = fabs(dF) > MOVE_N;
  bool out = sweepPhase == 1 ? next > US_MAX : next < US_MIN;
  if (moved || out) {
    int side = sweepPhase;
    if (moved) { if (side == 1) hiEdge = sweepUs; else loEdge = sweepUs; }
    stopRun(moved ? "sweep: motion seen" : "sweep: no motion to the limit", true);
    Serial.printf("# EDGE %s side: %s\n", side == 1 ? "high" : "low", moved ? String(sweepUs).c_str() : "none");
    if (side == 1) { sweepPhase = 0; gapWaiting = true; gapStart = millis(); } else finishSweep();
    return;
  }
  sweepUs = next; writeUs(sweepUs); stepStart = millis(); runStart = millis();
  Serial.printf("SWEEP,%d\n", sweepUs);
}

void setup() {
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  pinMode(OTHER_SERVO_PIN, OUTPUT); digitalWrite(OTHER_SERVO_PIN, LOW);
  for (Cell &c : cells) { pinMode(c.dt, INPUT_PULLUP); pinMode(c.sck, OUTPUT); digitalWrite(c.sck, LOW); }
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# ServoCalLower - LOWER servo D32 - SAFE STATE: NO PULSES (D33 held LOW)");
  Serial.printf("# p<us> (%d..%d, %lu ms) | s sweep | x stop | t tare. Cap %.1f N. String taut (0.2-0.5 N) through the %s cell.\n",
                US_MIN, US_MAX, RUN_MS, CAP_N, cells[OWN_CELL].name);
  tared = tareAll();
}

char buf[16]; int len = 0;

void loop() {
  for (Cell &c : cells) {
    long v;
    if (!hxRead(c, v)) continue;
    if (!hxValid(v)) { stopRun("invalid load cell reading"); if (tared) Serial.printf("# ERROR %s invalid - locked out until t\n", c.name); tared = false; continue; }
    c.F = (v - c.R0) / c.k; c.last = millis();
    if (running && fabs(c.F) > CAP_N) stopRun("tension cap");
  }
  if (running && (millis() - cells[0].last > SILENT_MS || millis() - cells[1].last > SILENT_MS)) stopRun("load cell silent");
  sweepTick();
  if (running && sweepPhase == 0 && millis() - runStart >= RUN_MS) stopRun("time");
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len == 0) continue;
      buf[len] = 0; len = 0;
      char k = buf[0] | 0x20;
      if (k == 'x') { stopRun("command"); Serial.println("# stopped"); }
      else if (k == 'p') { int us = atoi(buf + 1); if (startRun(us)) Serial.printf("# RUN %d us for %lu ms\n", us, RUN_MS); }
      else if (k == 's' && !running) { hiEdge = loEdge = -1; startSweepSide(1); }
      else if (k == 't' && !running) tared = tareAll();
      else Serial.printf("# unknown or busy '%s'\n", buf);
    } else if (len < 15) buf[len++] = c;
  }
}
