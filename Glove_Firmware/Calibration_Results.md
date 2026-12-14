# Calibration results

Rehab glove, ESP32 DevKit V1. These are the values every Glove_Firmware sketch uses, with the final pins from 1 Dec 2026. The raw captures are in `Test Data/raw/`.

## Load cells

Model: `F = (raw − tare) / k`, in newtons. A pull reads positive. The tare is taken at every boot or with `t`, with the strings slack. Each k is valid only for the string route it was measured on.

| | Upper cell (physical cell A) | Lower cell (physical cell B) |
|---|---|---|
| Pins | DT D13, SCK D14 | DT D15, SCK D2 |
| Date | 30 Nov 2026 | 1 Dec 2026 |
| **k** (`*_K_COUNTS_PER_N`) | **+23,189 counts/N** | **+23,897 counts/N** |
| CAL_FACTOR | 227.5 counts/g | 234.4 counts/g |
| Zero (raw, slack) | about 150,000–164,000 | about 557,000–560,000 |
| Accuracy | about ±1.1 N | about ±0.7 N (step scatter, 7.3 % FS) |
| Hysteresis | – | 2.7 % FS (0.26 N) |
| Noise at rest | about 0.002–0.005 N | about 0.001–0.011 N |
| Sign check | positive on pull ✓ | positive on pull ✓ |
| Range tested | 0–1 kg | 0–0.997 kg |
| Source | `Test Data/raw/20261130_012252_cal_mounted_1kg.csv` | `Test Data/raw/20261130_235927_cal_cellB2.csv`; value from cycle 2 only |

To reproduce the two k values (run from this folder):

```
python3 Tools/fit_loadcell.py "Test Data/raw/20261130_012252_cal_mounted_1kg.csv" --exclude "1u0.1#1" "1d0.8#1" --noise junk

f="Test Data/processed/20261130_235927_cal_cellB2_labels_fixed.csv"
python3 Tools/fit_loadcell.py "$f" --cell B --noise rest --exclude $(grep -o '1[ud][0-9.]*[rb]*' "$f" | sort -u)
```

The `processed/` file is a copy of the raw cell B capture with one change: zero was typed as the letter "o" in some labels. Using both cycles for cell B (with `--mass "1u0.1000#1=1.0" "1d0.1000#1=1.0"`) gives k = +22,084 counts/N with 11.7 % FS nonlinearity.

## Servos (continuous rotation)

On both servos the **low side winds** (tension rises) and the **high side unwinds**.

| | Upper servo | Lower servo |
|---|---|---|
| Signal pin | D33 | D32 |
| Date | 1 Dec 2026 | 1 Dec 2026 |
| Stop point (middle of dead band) | about **1490 µs** | about **1485 µs** |
| Dead band (no motion) | about 1440–1540 µs | about 1435–1535 µs |
| Wind starts (low edge) | 1430–1435 µs | 1430–1435 µs |
| Unwind starts (high edge) | 1545 µs | 1540 µs |
| **`*_WIND_US`** | **1435** | **1435** |
| **`*_UNWIND_US`** | **1550** | **1540** |
| Source | `20261201_090025_servo_cal_upper.csv` (2 sweeps and `p` runs), `20261201_085112_servo_cal_upper.csv` | `20261201_091142_servo_cal_lower2.csv` (sweep), `20261201_090824_servo_test.csv` (wind check) |

`SERVOS_CALIBRATED = true` in Control/V1–V4.

**Notes:**
- **Speed matching is approximate.**
  - The upper values match the 30 Nov hand-tuned pair (1435 / 1550).
  - Near the edges the lower servo wound faster than it unwound. If the control loop feels lopsided, move the faster side 1–2 µs toward the stop point.
- **Upper unwind:** 1545–1549 µs only just moved the servo (about 0.07 N/s), and 1550 unwound reliably.
- **Lower unwind** wasn't confirmed with repeat runs, because the string was slack during ServoTest. Check it when you first run V1.
- **Rates (N/s) depend on string tension**, so use them only for direction and rough speed.
- **The sweep only sees motion while the string is taut.** A sweep that started slack found no edges.

## Flex sensor

Pin D34 (3V3 → flex → D34, 22 kΩ and 100 nF to GND). Calibrated 1 Dec 2026 with `Flex/FlexCal`, 3 rounds, sensor in its final place on the glove. Source: `Test Data/raw/20261201_113529_flex_cal.csv`.

| Position | Round 1 | Round 2 | Round 3 | **Used (mean)** | Spread |
|---|---|---|---|---|---|
| OPEN (straight) | 1553 | 1577 | 1538 | **1556** | ±20 |
| HALF (about 45° at the knuckle) | 1261 | 1225 | 1234 | **1240** | ±18 |
| CLOSED (relaxed fist) | 901 | 905 | 907 | **904** | ±3 |

- Noise within one hold: sd 2.4–11.4 counts (all below the 20-count limit).
- **The raw reading falls as the finger bends.** The piecewise normalisation handles either direction.
- Position: 0 = open, 0.5 = half, 1 = closed. With these values, V2's stops (0.85 flexion / 0.15 extension) fall at about raw 1005 and 1461.
- Pasted into `Flex/FlexTest` and Control/V1–V4 (through `Tools/gen_control.py`) with `FLEX_CALIBRATED = true`.
- Recalibrate if the sensor moves on the glove.

## IMU (MPU6050)

Not fitted. Run `IMU/ImuCal` once it's mounted. V4 needs this.
