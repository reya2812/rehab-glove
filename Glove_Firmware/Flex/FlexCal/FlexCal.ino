// FlexCal - flex sensor 3-point calibration: OPEN, HALF, CLOSED. Not committed, not G0-reviewed.
//
// NOTE: measures the raw reading at open / half / closed so the control loop can turn the flex reading
//   into a position (0 = open, 0.5 = half, 1 = closed). Prints a PASTE line at the end.
// PROCEDURE:
//   - Sensor in its FINAL place on the glove (taped / sewn). If it moves, recalibrate.
//   - Forearm and wrist flat on the table; only the finger moves.
//   - OPEN = finger straight and relaxed. HALF = about 45 deg at the knuckle; rest the fingertip on the
//     same object every time. CLOSED = relaxed full fist, not squeezing.
//   - Hold each still, send any letter; 2 s are averaged. sd > 20 -> it moved: recalibrate (c).
//   - Do it 3 times (c between); values should repeat within about +/-30 counts. Use the average.
//   - Paste FLEX_OPEN_RAW / FLEX_HALF_RAW / FLEX_CLOSED_RAW into Flex/FlexTest and Control/V*,
//     and set FLEX_CALIBRATED = true.
// Wiring: 3V3 -> flex sensor -> D34; 22k (or 10k) and 100nF both from D34 to GND.
// Serial 115200, Newline. Flex sensor only: no servo pulses, no load cells, no IMU.
// Servo signal pins (D32, D33) are held LOW as a safe state only.
//
// ---------------- PINS / PARAMETERS ----------------
//
// Calibration: hold each position, send any letter. 2 s of readings are averaged (sd printed).
// Normalised position: 0 = open, 0.5 = half, 1 = closed (piecewise linear, works either direction).
// States with hysteresis:  OPEN <-> HALF at 0.25 (+/-0.05),  HALF <-> CLOSED at 0.75 (+/-0.05).
// Type 'c' + Enter at any time to recalibrate.

const int FLEX = 34;
const int MIN_SPAN = 50;           // counts required between neighbouring points
const float H = 0.05;              // hysteresis half-width

float rawOpen, rawHalf, rawClosed;
int state = 0;                     // 0 OPEN, 1 HALF, 2 CLOSED
const char *NAMES[] = {"OPEN", "HALF", "CLOSED"};

int readFlex() {                   // average of 20 samples
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += analogRead(FLEX); delay(2); }
  return sum / 20;
}

float capture(const char *pos) {
  while (Serial.available()) Serial.read();
  Serial.printf("Hold the finger %s and keep it still, then send any letter\n", pos);
  while (!Serial.available()) delay(10);
  delay(50);
  while (Serial.available()) Serial.read();
  double s = 0, s2 = 0; int n = 0;
  unsigned long t = millis();
  while (millis() - t < 2000) { int v = readFlex(); s += v; s2 += (double)v * v; n++; }
  float mean = s / n, sd = sqrt(max(0.0, s2 / n - (s / n) * (s / n)));
  Serial.printf("  %s = %.0f counts (sd %.1f, n=%d)%s\n", pos, mean, sd, n,
                sd > 20 ? "  <- moving? hold still and recalibrate" : "");
  return mean;
}

void calibrate() {
  while (true) {
    rawOpen = capture("OPEN (straight)");
    rawHalf = capture("HALF (about 45 deg at the knuckle)");
    rawClosed = capture("CLOSED (fully bent)");
    Serial.printf("CAL,open=%.0f,half=%.0f,closed=%.0f\n", rawOpen, rawHalf, rawClosed);
    Serial.printf("PASTE: const float FLEX_OPEN_RAW = %.0f, FLEX_HALF_RAW = %.0f, FLEX_CLOSED_RAW = %.0f;\n",
                  rawOpen, rawHalf, rawClosed);
    bool up = rawClosed > rawOpen;
    bool ordered = up ? (rawOpen < rawHalf && rawHalf < rawClosed) : (rawOpen > rawHalf && rawHalf > rawClosed);
    bool spans = fabs(rawHalf - rawOpen) >= MIN_SPAN && fabs(rawClosed - rawHalf) >= MIN_SPAN;
    if (ordered && spans) break;
    Serial.printf("REPEAT: %s\n", !ordered ? "HALF is not between OPEN and CLOSED"
                                           : "points closer than 50 counts - bend further / check wiring");
  }
  state = 0;
  Serial.println("Calibrated. Printing raw, position (0..1) and state every 200 ms. c = recalibrate");
}

float normalise(float raw) {       // 0 open, 0.5 half, 1 closed
  if ((raw - rawHalf) * (rawOpen - rawHalf) > 0)      // on the open side of HALF
    return 0.5f * (raw - rawOpen) / (rawHalf - rawOpen);
  return 0.5f + 0.5f * (raw - rawHalf) / (rawClosed - rawHalf);
}

void setup() {
  pinMode(32, OUTPUT); digitalWrite(32, LOW);
  pinMode(33, OUTPUT); digitalWrite(33, LOW);
  Serial.begin(115200);
  delay(500);
  analogReadResolution(12);
  analogSetPinAttenuation(FLEX, ADC_11db);
  Serial.println("\n# FlexCal - 3-point (open / half / closed), flex on D34. c = recalibrate");
  calibrate();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' || c == 'C') calibrate();
  }
  int raw = readFlex();
  float x = normalise(raw);
  if (state == 0 && x > 0.25 + H) state = 1;
  else if (state == 1 && x < 0.25 - H) state = 0;
  else if (state == 1 && x > 0.75 + H) state = 2;
  else if (state == 2 && x < 0.75 - H) state = 1;
  if (state == 0 && x > 0.75 + H) state = 2;          // fast close jumps straight through
  if (state == 2 && x < 0.25 - H) state = 0;          // fast open
  Serial.printf("raw=%d  pos=%.2f  %s\n", raw, x, NAMES[state]);
  delay(200);
}
