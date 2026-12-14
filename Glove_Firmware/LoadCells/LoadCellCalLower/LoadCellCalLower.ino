// LoadCellCalLower - calibration logger for the LOWER load cell. Not committed, not G0-reviewed.
//
// NOTE: logs raw HX711 counts for known hanging masses so k (counts/N) can be fitted.
//   No tare, no filtering, no servo pulses (D32/D33 held LOW). Same output as the logger used for
//   cell A (30 Nov) and cell B (1 Dec), so Tools/fit_loadcell.py works unchanged.
//
// PROCEDURE (lab manual Experiment 1, handover update):
//   1. Close other serial programs. Capture:  python3 Tools/serial_capture.py /dev/cu.usbserial-0001 cal_lower
//   2. Type junk (throw-away first step), then N1 (60 s hands-off noise run), hanger only.
//   3. Bed-in: load to the top mass and back twice (not logged).
//   4. Each step: hang the mass, wait until it is DEAD STILL (~30 s), then type the label + Enter.
//      Labels: <cycle><u|d><kg>, e.g. 1u0, 1u0.1, ... 1u1.0, 1d0.8 ... 1d0, then 2u0 ... (zero = digit 0).
//      Use the actual weighed cumulative mass in kg (e.g. 1u0.109). Same masses up and down.
//      Mass list: 0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0 kg (and 1.5, 2.0 if the setup allows).
//      Restarted a step? add r: 1u0.5r.
//   5. Type rest (hands off), then pull (pull the string gently): pull must read HIGHER than rest.
//   6. Fit:  python3 Tools/fit_loadcell.py "Test Data/raw/<file>.csv" --noise rest
//      Report k (sign!), offset, nonlinearity, hysteresis, repeatability, noise. Paste k into
//      LOWER_K_COUNTS_PER_N in every control / test file and Calibration_Results.md.
//   Hang weights directly from the cell where possible: routing through guides adds friction to k.
//
// Type a label + Enter: 5 s settle, then 10 s log (labels starting with N log 60 s).
// Output: D,t_ms,label,raw per sample and RESULT,label,n,mean,sd,min,max per step. Serial 115200.

// ---------------- PINS ----------------
const int DT = 15, SCK_PIN = 2;       // LOWER load cell = physical cell B (D2 is a boot pin)
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // held LOW

// ---------------- PARAMETERS ----------------
const unsigned long SETTLE_MS = 5000;
const unsigned long LOG_S = 10, LOG_LONG_S = 60;     // N... labels log LOG_LONG_S

char label[32];
int len = 0;
long n; double mean, m2; long lo, hi; bool err;

bool hxRead(long &v) {
  if (digitalRead(DT) == HIGH) return false;
  v = 0;
  noInterrupts();
  for (int i = 0; i < 25; i++) {
    digitalWrite(SCK_PIN, HIGH); delayMicroseconds(1);
    if (i < 24) v = (v << 1) | digitalRead(DT);
    digitalWrite(SCK_PIN, LOW); delayMicroseconds(1);
  }
  interrupts();
  if (v & 0x800000) v -= 0x1000000;
  return true;
}
bool hxValid(long v) { return v != -1 && v != 0 && v != 0x7FFFFF && v != -0x800000; }

void record(unsigned long seconds) {
  n = 0; mean = 0; m2 = 0; err = false;
  long v;
  Serial.printf("# %s: settling %lu s\n", label, SETTLE_MS / 1000);
  unsigned long t = millis();
  while (millis() - t < SETTLE_MS) hxRead(v);
  Serial.printf("# %s: logging %lu s\n", label, seconds);
  t = millis();
  while (millis() - t < seconds * 1000) {
    if (!hxRead(v)) continue;
    if (!hxValid(v)) { err = true; continue; }
    Serial.printf("D,%lu,%s,%ld\n", millis(), label, v);
    n++; double d = v - mean; mean += d / n; m2 += d * (v - mean);
    if (n == 1 || v < lo) lo = v;
    if (n == 1 || v > hi) hi = v;
  }
  if (n < 2) Serial.println("# ERROR too few samples - check wiring - redo this step");
  else Serial.printf("RESULT,%s,n=%ld,mean=%.1f,sd=%.1f,min=%ld,max=%ld%s\n", label, n, mean, sqrt(m2 / (n - 1)), lo, hi,
                     err ? ",INVALID_WORDS_SEEN" : "");
  if (err) Serial.println("# WARNING invalid readings - check wiring - redo this step");
  Serial.println("# done - next label");
}

void setup() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  pinMode(DT, INPUT_PULLUP); pinMode(SCK_PIN, OUTPUT); digitalWrite(SCK_PIN, LOW);
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# LoadCellCalLower - LOWER cell (DT 15 / SCK 2) - servos LOW. Type a label and press Enter.");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r') {
    if (len == 0) return;
    label[len] = '\0';
    record((label[0] == 'N' || label[0] == 'n') ? LOG_LONG_S : LOG_S);
    len = 0;
    while (Serial.available()) Serial.read();   // ignore typing during a run
  } else if (len < 31 && c != ',') {
    label[len++] = c;
  }
}
