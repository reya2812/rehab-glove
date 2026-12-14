// ServoTest - wind / unwind each servo with one key. Not committed, not G0-reviewed.
//
// NOTE: checks both servos with their CALIBRATED pulses (paste from ServoCalUpper / ServoCalLower).
//   Keys (+ Enter):  1 = UPPER wind    2 = UPPER unwind    3 = LOWER wind    4 = LOWER unwind    x = stop
//                    t = re-tare (strings slack)
//   Each run lasts RUN_MS, then stops by itself. Both load cells are watched the whole time:
//   stop at |F| > CAP_N on either cell, invalid or silent cell. After each run the force change on the
//   servo's own cell is printed: WIND should raise it, UNWIND should lower it (needs a light preload).
//   Boots with NO PULSES and tares both cells (strings slack at boot). Serial 115200.
//   SAFETY: hand on the servo DC plug.

// ---------------- PINS ----------------
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // 330R in line, 10k signal-to-GND each
const int UPPER_DT = 13, UPPER_SCK = 14;    // upper load cell = physical cell A (FINAL pins)
const int LOWER_DT = 15, LOWER_SCK = 2;     // lower load cell = physical cell B

// ---------------- CALIBRATED VALUES ----------------
const int UPPER_WIND_US = 1435, UPPER_UNWIND_US = 1550;   // MEASURED 1 Dec (ServoCalUpper)
const int LOWER_WIND_US = 1435, LOWER_UNWIND_US = 1540;   // MEASURED 1 Dec (ServoCalLower)
const float UPPER_K_COUNTS_PER_N = 23189.0; // cell A
const float LOWER_K_COUNTS_PER_N = 23897.0; // cell B
const long TARE_MIN = 100000, TARE_MAX = 700000;

// ---------------- PARAMETERS ----------------
const unsigned long RUN_MS = 1000;          // each key runs this long
const float CAP_N = 2.0;                    // stop above this on either cell
const unsigned long SILENT_MS = 300;
const float CHANGE_N = 0.05;                // force change counted as "moved the string"
const int US_MIN = 1300, US_MAX = 1600;

struct Cell { const char *name; int dt, sck; float k; double R0; float F; unsigned long last; };
Cell cells[2] = {{"upper", UPPER_DT, UPPER_SCK, UPPER_K_COUNTS_PER_N}, {"lower", LOWER_DT, LOWER_SCK, LOWER_K_COUNTS_PER_N}};

bool running = false, attached = false, tared = false;
int runPin = -1, runCell = 0; bool runWind = false;
unsigned long runStart = 0;
float startF = 0;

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

void stopRun(const char *why) {
  if (attached) { ledcWrite(runPin, 0); delay(20); ledcDetach(runPin); attached = false; }
  digitalWrite(UPPER_SERVO_PIN, LOW); digitalWrite(LOWER_SERVO_PIN, LOW);
  if (running) {
    float dF = cells[runCell].F - startF;
    Serial.printf("# STOP (%s) F upper %+.2f N, lower %+.2f N - NO PULSES\n", why, cells[0].F, cells[1].F);
    Serial.printf("# %s %s: %s cell change %+.3f N -> %s\n", cells[runCell].name, runWind ? "WIND" : "UNWIND",
                  cells[runCell].name, dF,
                  fabs(dF) < CHANGE_N ? "no change (string slack, or servo did not move)"
                  : (dF > 0) == runWind ? "OK, as expected" : "OPPOSITE of expected - swap WIND/UNWIND values!");
  }
  running = false;
}

bool tareAll() {
  bool ok = true;
  for (Cell &c : cells) {
    double s = 0; int n = 0; long v; unsigned long t = millis();
    while (n < 20 && millis() - t < 4000) {
      if (!hxRead(c, v)) continue;
      if (!hxValid(v)) { Serial.printf("# ERROR tare %s: invalid reading\n", c.name); ok = false; break; }
      s += v; n++;
    }
    if (n < 20) { Serial.printf("# ERROR tare %s failed - servo locked out\n", c.name); ok = false; continue; }
    c.R0 = s / n; c.F = 0; c.last = millis();
    if (c.R0 < TARE_MIN || c.R0 > TARE_MAX) { Serial.printf("# ERROR tare %s R0=%.0f outside window\n", c.name, c.R0); ok = false; }
    else Serial.printf("# TARE %s R0=%.0f\n", c.name, c.R0);
  }
  return ok;
}

void startRun(int pin, int cell, bool wind, int us) {
  if (!tared) { Serial.println("# REJECTED: no valid tare (t)"); return; }
  if (running) { Serial.println("# REJECTED: running, wait for STOP"); return; }
  if (us < US_MIN || us > US_MAX) { Serial.println("# REJECTED: pulse outside 1300..1600"); return; }
  if (!ledcAttach(pin, 50, 16)) { Serial.println("# ERROR ledcAttach failed"); return; }
  attached = true; runPin = pin; runCell = cell; runWind = wind;
  ledcWrite(pin, (uint32_t)((uint64_t)us * 65536ULL / 20000ULL));
  running = true; runStart = millis(); startF = cells[cell].F;
  for (Cell &c : cells) c.last = millis();
  Serial.printf("# RUN %s servo (D%d) %s at %d us for %lu ms, cap %.1f N\n", cells[cell].name, pin,
                wind ? "WIND" : "UNWIND", us, RUN_MS, CAP_N);
}

void setup() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  for (Cell &c : cells) { pinMode(c.dt, INPUT_PULLUP); pinMode(c.sck, OUTPUT); digitalWrite(c.sck, LOW); }
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# ServoTest - SAFE STATE: NO PULSES. 1 upper wind | 2 upper unwind | 3 lower wind | 4 lower unwind | x stop | t tare");
  Serial.printf("# upper D33 wind %d / unwind %d us; lower D32 wind %d / unwind %d us; %lu ms per run; cap %.1f N\n",
                UPPER_WIND_US, UPPER_UNWIND_US, LOWER_WIND_US, LOWER_UNWIND_US, RUN_MS, CAP_N);
  tared = tareAll();
}

void loop() {
  for (Cell &c : cells) {
    long v;
    if (!hxRead(c, v)) continue;
    if (!hxValid(v)) { stopRun("invalid load cell reading"); if (tared) Serial.printf("# ERROR %s invalid - locked out until t\n", c.name); tared = false; continue; }
    c.F = (v - c.R0) / c.k; c.last = millis();
    if (running) {
      Serial.printf("F,%lu,%s,%.3f\n", millis() - runStart, c.name, c.F);
      if (fabs(c.F) > CAP_N) stopRun("tension cap");
    }
  }
  if (running && (millis() - cells[0].last > SILENT_MS || millis() - cells[1].last > SILENT_MS)) stopRun("load cell silent");
  if (running && millis() - runStart >= RUN_MS) stopRun("time");
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1') startRun(UPPER_SERVO_PIN, 0, true, UPPER_WIND_US);
    else if (c == '2') startRun(UPPER_SERVO_PIN, 0, false, UPPER_UNWIND_US);
    else if (c == '3') startRun(LOWER_SERVO_PIN, 1, true, LOWER_WIND_US);
    else if (c == '4') startRun(LOWER_SERVO_PIN, 1, false, LOWER_UNWIND_US);
    else if (c == 'x' || c == 'X') { stopRun("command"); Serial.println("# stopped"); }
    else if ((c == 't' || c == 'T') && !running) tared = tareAll();
  }
}
