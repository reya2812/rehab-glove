// FlexTest - live flex sensor reading with the calibration applied. Not committed, not G0-reviewed.
//
// NOTE: prints raw counts, volts, position (0 = open, 0.5 = half, 1 = closed) and OPEN / HALF / CLOSED
//   every PRINT_MS. Before calibration (FLEX_CALIBRATED = false) it prints raw and volts only - use that
//   to check the wiring: straight vs bent should differ by 100+ counts.
//   raw stuck at 0    -> D34 not connected / no 3V3 to the sensor
//   raw stuck at 4095 -> 22k to GND missing, or D34 wired straight to 3V3
//   Flex sensor only; servo pins D32/D33 held LOW. Serial 115200.

// ---------------- PINS ----------------
const int FLEX_PIN = 34;                    // 3V3 -> flex -> D34, 22k + 100nF D34-GND
const int UPPER_SERVO_PIN = 33, LOWER_SERVO_PIN = 32;   // held LOW

// ---------------- CALIBRATED VALUES (from Flex/FlexCal) ----------------
const bool FLEX_CALIBRATED = true;          // FlexCal 1 Dec, mean of 3 rounds
const float FLEX_OPEN_RAW = 1556, FLEX_HALF_RAW = 1240, FLEX_CLOSED_RAW = 904;   // MEASURED 1 Dec (raw falls on bending)

// ---------------- PARAMETERS ----------------
const unsigned long PRINT_MS = 200;
const int AVG_N = 20;                       // samples averaged per reading
const float HALF_LOW = 0.25, HALF_HIGH = 0.75, HYST = 0.05;   // state boundaries +/- hysteresis
const int RAIL_LOW = 5, RAIL_HIGH = 4090;

int state = 0;                              // 0 OPEN, 1 HALF, 2 CLOSED
const char *NAMES[] = {"OPEN", "HALF", "CLOSED"};

float normalise(float raw) {                // piecewise linear, works whichever way raw changes
  if ((raw - FLEX_HALF_RAW) * (FLEX_OPEN_RAW - FLEX_HALF_RAW) > 0)
    return 0.5f * (raw - FLEX_OPEN_RAW) / (FLEX_HALF_RAW - FLEX_OPEN_RAW);
  return 0.5f + 0.5f * (raw - FLEX_HALF_RAW) / (FLEX_CLOSED_RAW - FLEX_HALF_RAW);
}

void setup() {
  pinMode(UPPER_SERVO_PIN, OUTPUT); digitalWrite(UPPER_SERVO_PIN, LOW);
  pinMode(LOWER_SERVO_PIN, OUTPUT); digitalWrite(LOWER_SERVO_PIN, LOW);
  analogSetPinAttenuation(FLEX_PIN, ADC_11db);
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n# FlexTest - D34, %s\n", FLEX_CALIBRATED ? "calibrated" : "NOT calibrated (raw only)");
}

void loop() {
  long s = 0, mv = 0;
  for (int i = 0; i < AVG_N; i++) { s += analogRead(FLEX_PIN); mv += analogReadMilliVolts(FLEX_PIN); }
  float raw = (float)s / AVG_N;
  Serial.printf("raw=%4.0f  V=%.2f", raw, mv / (1000.0 * AVG_N));
  if (raw <= RAIL_LOW || raw >= RAIL_HIGH) Serial.print("  <- at a rail: wiring?");
  if (FLEX_CALIBRATED) {
    float x = normalise(raw);
    if (state == 0 && x > HALF_LOW + HYST) state = 1;
    else if (state == 1 && x < HALF_LOW - HYST) state = 0;
    else if (state == 1 && x > HALF_HIGH + HYST) state = 2;
    else if (state == 2 && x < HALF_HIGH - HYST) state = 1;
    if (state == 0 && x > HALF_HIGH + HYST) state = 2;
    if (state == 2 && x < HALF_LOW - HYST) state = 0;
    Serial.printf("  pos=%.2f  %s", x, NAMES[state]);
  }
  Serial.println();
  delay(PRINT_MS);
}
