# Glove_Firmware (1 Dec 2026)

Firmware for the rehab glove: one folder per component, each with a **test** sketch and a **calibration** sketch, plus four versions of the control loop.

All sketches compile for ESP32 DevKit V1 (`esp32:esp32:esp32`, core 3.3.12) with no warnings (checked 14 Dec 2026). They need the **ESP32Servo** library; the Python tools need **pyserial**. None has had a formal safety review. Every adjustable parameter, threshold and calibrated value sits at the top of each file.

## Pins (FINAL, 1 Dec - these will not change)

| Part | Pin(s) | Notes |
|---|---|---|
| Upper load cell (HX711) | DT **D13**, SCK **D14** | physical **cell A**: k = +23,189 counts/N. D14 pulses briefly at boot; harmless for the HX711 (tare runs after boot). |
| Lower load cell (HX711) | DT **D15**, SCK **D2** | physical **cell B**: k = +23,897 counts/N. D2 is a boot pin, so unplug it if an upload fails. |
| Upper servo | **D33** | 330 Ω in line, 10 kΩ from signal to GND |
| Lower servo | **D32** | 330 Ω in line, 10 kΩ from signal to GND |
| Flex sensor | **D34** | 3V3 → flex → D34; 22 kΩ and 100 nF from D34 to GND |
| MPU6050 (not fitted yet) | SDA **D21**, SCL **D22** | VCC 3V3, AD0 → GND (address 0x68) |

Servo power: external supply (6 V max) → 5 A fuse → servo red wires, 1000 µF across the rail. **Supply −, the servo GND wires and ESP32 GND must all be connected.** The cut-off is pulling the DC plug.

Each servo's string runs through its own load cell: lower servo ↔ lower cell, upper servo ↔ upper cell.

## Folders

| Folder | Test | Calibration |
|---|---|---|
| `LoadCells/` | `LoadCellTest`: both cells side by side, in N | `LoadCellCalUpper`, `LoadCellCalLower`: logger for known masses. Fit with `Tools/fit_loadcell.py` |
| `Servos/` | `ServoTest`: `1`/`2` wind/unwind the upper servo, `3`/`4` the lower servo | `ServoCalUpper`, `ServoCalLower`: stop point, direction, speed matching |
| `Flex/` | `FlexTest`: raw, position, OPEN/HALF/CLOSED | `FlexCal`: 3-point calibration (open, half, closed) |
| `IMU/` | `ImuTest`: accel, gyro, pitch/roll | `ImuCal`: gyro bias and accel offsets |
| `Control/` | `V1_TimeStop`, `V2_FlexStop`, `V3_FlexTarget`, `V4_FlexImu` | |
| `Tools/` | `serial_capture.py` saves everything the board prints to `Test Data/raw/` | `fit_loadcell.py`; `gen_control.py` regenerates all four control versions from one core (edit it, not the four .ino files, for changes that apply to every version) |

Capture any sketch's output with:

```
python3 Tools/serial_capture.py /dev/cu.usbserial-0001 <name>
```

Close the capture (Ctrl+C) before uploading. After each upload, type a throw-away `junk` step first, because the first read after an upload is sometimes garbled.

## Order of work

1. **Load cells.** Run `LoadCellTest`. Both cells should give data, and a pull must read positive. Both cells are calibrated already (values below). Recalibrate only if a cell or its string route changes.
2. **Servos.** For each servo, run `ServoCalUpper` and then `ServoCalLower` with the string taut through its cell. Do the `s` sweep, then the direction check, then speed matching with `p<us>`. Paste the results into `ServoTest` and every `Control/V*`, and set `SERVOS_CALIBRATED = true`. Check with `ServoTest`: each key's result should read "OK, as expected".
3. **Flex.** Run `FlexCal` three times and use the average. Paste the values into `FlexTest` and `Control/V*`, and set `FLEX_CALIBRATED = true`. Check with `FlexTest`.
4. **IMU** (when fitted). Run `ImuTest` to check wiring, then `ImuCal`. Paste the offsets into `ImuTest` and `V4`.
5. **Control.** Start with V1, with the strings held in your fingers on the bench, before using it on a hand.

The control versions refuse to start a mode until the values they need are calibrated: servos for all versions, flex for V2–V4, IMU for V4.

## Calibrated values and where they go

Full results, dates and source files: [Calibration_Results.md](Calibration_Results.md).


| Value | Status | Paste into |
|---|---|---|
| `UPPER_K_COUNTS_PER_N = 23189.0` | done 30 Nov (±1.1 N) | already in every file |
| `LOWER_K_COUNTS_PER_N = 23897.0` | done 1 Dec (±0.7 N) | already in every file |
| `UPPER_WIND_US = 1435`, `UPPER_UNWIND_US = 1550` | done 1 Dec (low side winds; stop ~1490 µs) | already in ServoTest, Control/V1–V4 |
| `LOWER_WIND_US = 1435`, `LOWER_UNWIND_US = 1540` | done 1 Dec (low side winds; stop ~1485 µs). `SERVOS_CALIBRATED = true` | already in ServoTest, Control/V1–V4 |
| `FLEX_OPEN_RAW = 1556`, `FLEX_HALF_RAW = 1240`, `FLEX_CLOSED_RAW = 904` | done 1 Dec (3 rounds, ±20 counts; raw falls on bending). `FLEX_CALIBRATED = true` | already in FlexTest, Control/V1–V4 |
| `IMU_*_OFF` | **to do** (IMU not fitted) | ImuTest, Control/V4 (and any V* with `IMU_ENABLED`) |

## Control loop

There are four modes. The **driving** servo holds the target tension, and the **other** servo holds `ANTI_SLACK_N` (0.3 N) so its string never goes slack.

| Mode | Driving servo | Other servo |
|---|---|---|
| Assistance flexion | lower | upper (anti-slack) |
| Assistance extension | upper | lower (anti-slack) |
| Resistance flexion | upper | lower (anti-slack) |
| Resistance extension | lower | upper (anti-slack) |

**Assistance:** the driving servo winds to keep its string at the target, which pulls the finger.

**Resistance:** the driving servo keeps the same constant tension. If the person pulls against it, it lets string out; if they ease off, it winds back in. The resistance felt equals the target.

**Each servo** runs the "move then measure" loop from TensionControlTest v3 (tested 30 Nov):
- After a settle period it measures the error: target minus the force on its own load cell.
- If the error is inside `DEADBAND_N`, it doesn't move.
- Otherwise it fires a short burst (30–80 ms), winding or unwinding at its calibrated slow pulse.
- Then it stops for `SETTLE_MS` and measures again.

**Phases:**
- **IDLE:** no pulses.
- **MODE:** the driving servo holds the target and the other holds anti-slack.
- **HOLD:** both servos hold anti-slack. HOLD lasts at most `HOLD_MAX_S`, then both stop.

**Hard stops** (no pulses, back to IDLE):
- either cell above `CAP_N` (3.0 N);
- an invalid or silent load cell;
- in HOLD, a servo that can't reach anti-slack within 4 s;
- `x`.

### Versions

| Version | What ends a mode | Target | Status |
|---|---|---|---|
| **V1_TimeStop** | `MODE_TIME_S` seconds (5 s) | constant (level) | **to present** |
| **V2_FlexStop** | flexion: flex shows **CLOSED** (`FLEX_STOP_FLEXION` 0.85); extension: flex shows **OPEN** (`FLEX_STOP_EXTENSION` 0.15); `MODE_MAX_S` (60 s) only as a safety limit | constant (level) | **to present** |
| V3_FlexTarget | as V2 | level, tapering to anti-slack over the last 30 % of the movement | for completeness |
| V4_FlexImu | as V2, plus a pause on sudden rotation, jerk or tilt from the IMU | as V3 | for completeness (IMU not fitted) |

When a mode ends, both servos hold anti-slack.

### Laptop commands (V1–V4)

Type the key, then press Enter.

| Key | Action |
|---|---|
| `a` / `r` | assistance / resistance (choose before starting a mode) |
| `f` / `e` | start flexion / extension (also switches direction while a mode is running) |
| `+` / `-` | raise / lower the level: driving target ± `LEVEL_STEP_N` (0.2 N), limited to 0.3–2.5 N, applied live |
| `h` | hold anti-slack on both servos |
| `x` | **STOP**: no pulses |
| `t` | tare (only when stopped, with the strings slack) |
| `?` | status |

**V1 and V2 (added 1 Dec):**

| Key | Action |
|---|---|
| `1` / `2` | upper servo wind / unwind for `JOG_MS` (1 s) |
| `3` / `4` | lower servo wind / unwind for `JOG_MS` (1 s) |
| `s` | **slack**: unwind both strings for `SLACK_MS` (1.5 s), so you can adjust the load cells |
| `k` | **taut**: wind each string until it reaches `TAUT_N` (0.3 N), giving up after 5 s |

To adjust the load cells' starting position: `s` → adjust → `t` (tare, strings slack) → `k`.

**V1 continuous motion:** in assistance, the driving servo winds continuously (not in bursts) until its string reaches the target tension (the movement is done) or until `MODE_TIME_S`, whichever comes first. The other servo follows continuously. Resistance and HOLD still use the burst loop. Set `CONTINUOUS_DRIVE = false` to go back to bursts.

**V2 continuous motion:** the same, except that reaching the target tension doesn't end the movement. The driving servo rests at the target and winds again if the tension drops (or lets string out if it's more than `DEADBAND_N` too tight). The **flex sensor** ends the mode: flexion when the finger is fully closed, extension when it's fully open (2 samples to confirm), or `MODE_MAX_S`.

**V2 auto increase (assist as needed):** in assistance, if the finger stops moving (`flex_pos` changes by less than 0.02 for 1 s) while the driving string is already at its target, the target rises by 0.2 N. This repeats at each stall, up to `AUTO_MAX_N` (2.5 N; `CAP_N` 3.0 N still applies), until the finger is fully closed or fully open. Every `f`/`e` starts again from the level. The board prints `# AUTO: ...`, and `T_upper`/`T_lower` show the live target. Set `AUTO_INCREASE = false` to turn it off.

**V2 flex state:** the C line ends with `flex_state`: OPEN (pos ≤ 0.15), HALF or CLOSED (pos ≥ 0.85). A `# FLEX CLOSED (pos …, raw …)` line is printed whenever the state changes.

**Output.** Every 100 ms the board prints one line:

```
C,t_ms,phase,type,move,level_N,F_upper_N,F_lower_N,T_upper_N,T_lower_N,us_upper,us_lower,flex_raw,flex_pos
```

When the IMU is enabled, the line also ends with `ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg`.

### Known limits

- **V1 can't see the finger.** At the end of the range, only the target tension and `CAP_N` limit the force, so set `MODE_TIME_S` to how long a full movement takes.
- **Movement is slow.** Bursts of at most 80 ms followed by 250 ms settles were tuned for holding tension, not speed. `BURST_MAX_MS` and `SETTLE_MS` trade speed against hunting.
- **Cell B's accuracy is about ±0.7 N**, and the anti-slack target is 0.3 N, so the lower string's anti-slack tension is approximate.
- **There's no hardware E-stop.** Pull the DC plug.

## Safety

- Keep a hand on the servo DC plug.
- Servo power never comes from the ESP32 pins.
- Fit the 330 Ω resistor and 10 kΩ pull-down on each servo signal before plugging in servo power.
- Strings must be slack at boot (tare).
- Force must read positive on a pull. An inverted sign disables the tension cap.
- Every motion path must stop on tension above the cap, a silent load cell, and a timeout.
- Bench-test with the strings held in your fingers before any use on a hand.

## Decoupling parts

| Where | Parts |
|---|---|
| Each HX711, across VCC and GND | 100 nF and 10 µF |
| ESP32, across 3V3 and GND | 100 nF and 10 µF |
| Each servo connector, across + and GND | 1000 µF and 100 nF |
| MPU6050, across VCC and GND (if the board has none) | 100 nF |
