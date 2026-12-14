// LoadCellTest - shows BOTH load cells, calibrated, side by side. Not committed, not G0-reviewed.
//
// NOTE: wiring / sign / noise check for the two HX711 load cells. No servo pulses (D32/D33 held LOW).
//   Boots and tares both cells (strings slack). Prints every PRINT_MS:
//     UPPER  F=+0.012 N  sd=0.002 N  raw=153512  n=6 | LOWER  F=-0.004 N  sd=0.003 N  raw=558530  n=6
//   F = (raw - tare) / K. Pull a string gently: that cell's F must go POSITIVE.
//   Type z + Enter to re-zero both. "NO DATA" or "INVALID" = wiring (VCC 3V3, GND, DT, SCK).
// Serial 115200.

// ---------------- PINS ----------------
const int UPPER_DT = 13, UPPER_SCK = 14;    // upper load cell = physical cell A (FINAL pins)
const int LOWER_DT = 15, LOWER_SCK = 2;     // lower load cell = physical cell B (D2 is a boot pin)
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // held LOW

// ---------------- CALIBRATED VALUES (from LoadCellCalUpper / LoadCellCalLower) ----------------
const float UPPER_K_COUNTS_PER_N = 23189.0; // cell A, 30 Nov
const float LOWER_K_COUNTS_PER_N = 23897.0; // cell B, 1 Dec

// ---------------- PARAMETERS ----------------
const unsigned long PRINT_MS = 500;
const int TARE_SAMPLES = 20;

struct Cell { const char *name; int dt, sck; float k; double zero; long n; double sum, sumsq; bool bad; long last; };
Cell cells[2] = {{"UPPER", UPPER_DT, UPPER_SCK, UPPER_K_COUNTS_PER_N}, {"LOWER", LOWER_DT, LOWER_SCK, LOWER_K_COUNTS_PER_N}};
bool needZero = true;
unsigned long lastPrint = 0;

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

void zeroAll() {
  for (Cell &c : cells) {
    double s = 0; int n = 0; long v; unsigned long t = millis();
    while (n < TARE_SAMPLES && millis() - t < 4000) if (hxRead(c, v) && hxValid(v)) { s += v; n++; }
    if (n == TARE_SAMPLES) { c.zero = s / n; Serial.printf("# ZERO %s = %.0f counts\n", c.name, c.zero); }
    else Serial.printf("# ZERO %s FAILED - no valid data, check wiring\n", c.name);
  }
}

void setup() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  for (Cell &c : cells) { pinMode(c.dt, INPUT_PULLUP); pinMode(c.sck, OUTPUT); digitalWrite(c.sck, LOW); }
  Serial.begin(115200);
  delay(500);
  Serial.println("\n# LoadCellTest - UPPER (DT 13/SCK 14) + LOWER (DT 15/SCK 2). Strings slack. z = re-zero. Pull: F must go positive.");
  zeroAll();
}

void loop() {
  for (Cell &c : cells) {
    long v;
    if (!hxRead(c, v)) continue;
    if (!hxValid(v)) { c.bad = true; continue; }
    c.n++; c.sum += v; c.sumsq += (double)v * v; c.last = v;
  }
  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    for (int i = 0; i < 2; i++) {
      Cell &c = cells[i];
      if (c.n == 0) Serial.printf("%s  NO DATA%s          ", c.name, c.bad ? " (INVALID words)" : "");
      else {
        double m = c.sum / c.n;
        double sd = c.n > 1 ? sqrt(fmax(0.0, (c.sumsq - c.sum * c.sum / c.n) / (c.n - 1))) : 0;
        Serial.printf("%s  F=%+.3f N  sd=%.3f N  raw=%.0f  n=%ld%s", c.name, (m - c.zero) / c.k, sd / c.k, m, c.n,
                      c.bad ? "  INVALID word seen" : "");
      }
      Serial.print(i == 0 ? " | " : "\n");
      c.n = 0; c.sum = c.sumsq = 0; c.bad = false;
    }
  }
  while (Serial.available()) { char ch = Serial.read(); if (ch == 'z' || ch == 'Z') zeroAll(); }
}
