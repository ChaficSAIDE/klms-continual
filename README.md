# KLMS-Continual on ESP32-S3

Embedded implementation of **KLMS-Continual**, a dual-buffer kernel least-mean-square
filter with drift-triggered atom promotion, used as a one-class vibration anomaly
detector. It runs in plain C on an ESP32-S3, reads a GY-91 (MPU-9250 / MPU-6500)
accelerometer at 1 kHz, and can also be fed recorded CWRU bearing data over UART.

This repository holds the code for the hardware part of the paper
*KLMS-Continual* (submitted to IEEE Transactions on Instrumentation and Measurement).

## Contents

| Path | What it is |
|---|---|
| `firmware/` | ESP-IDF project (algorithm, feature extraction, detector, sensor driver) |
| `firmware/main/klms_continual.c/.h` | The KLMS-Continual filter (core + buffer dictionaries, relevance scoring, promotion, pruning) |
| `firmware/main/adwin.c/.h` | ADWIN drift detector |
| `firmware/main/features.c/.h` | 6 time-domain features per 512-sample window (mean, std, RMS, kurtosis, crest factor, peak-to-peak) |
| `firmware/main/main.c` | Detector (warm-up, z-score normalisation, threshold, gated updates, re-learn rule), serial and sensor modes |
| `firmware/main/mpu9250.c/.h` | MPU-9250 / MPU-6500 accelerometer driver: SPI with automatic I2C fallback, 1 kHz FIFO |
| `firmware/main/diag.c` | Optional wiring diagnostic (pin levels, I2C scan, SPI tests) |
| `firmware/wiring/` | GY-91 to ESP32-S3 wiring diagram (PDF and LaTeX source) |
| `tools/` | Python scripts to replay CWRU data, record and score live runs |
| `data/` | Where to put the CWRU files (not included, see below) |
| `sims/` | Software simulations of the paper (to be added) |

## Hardware

- ESP32-S3 board with 16 MB flash and 8 MB quad PSRAM (PSRAM is not used by the algorithm).
  For an octal-PSRAM board, change `CONFIG_SPIRAM_MODE_QUAD` to `CONFIG_SPIRAM_MODE_OCT`
  in `firmware/sdkconfig.defaults`.
- GY-91 module (MPU-9250 or MPU-6500 + BMP280). Only the accelerometer is used.

Wiring (see `firmware/wiring/gy91_esp32s3_wiring.pdf`):

| GY-91 | ESP32-S3 |
|---|---|
| VIN | 3V3 |
| 3V3 | not connected |
| GND | GND |
| SCL | GPIO 12 |
| SDA | GPIO 11 |
| SDO / SAO | GPIO 13 |
| NCS | GPIO 10 |
| CSB | GPIO 14 |

The driver tries SPI first (mode 3, 1 MHz). If WHO_AM_I cannot be read over SPI it falls
back to I2C (address 0x68, 400 kHz) on the SCL/SDA wires. Pins are set in `firmware/main/mpu9250.h`.

## Build and flash (ESP-IDF 5.3)

Install [ESP-IDF v5.3](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/get-started/),
open an ESP-IDF terminal, then from `firmware/`:

```
# Serial mode: features or raw windows arrive over UART (used for CWRU replay)
idf.py -B build build
idf.py -B build -p COM6 flash monitor

# Sensor mode: live GY-91 accelerometer
idf.py -B build_sensor -DKLMS_SENSOR=1 build
idf.py -B build_sensor -p COM6 flash monitor

# Wiring diagnostic
idf.py -B build_diag -DKLMS_SENSOR=1 -DKLMS_DIAG=1 build flash monitor
```

Replace `COM6` with your serial port (`/dev/ttyUSB0` on Linux).

In sensor mode the board prints a 5 s self-test (measured sample rate, mean axes, |a|),
learns the normal state for 100 windows (51 s), then prints one line per 512-sample window:

```
w=  120 | dict= 60 (c=0 b=60) | drift=0 | res=0.4870 | normal | alarms=0 | us feat=80 model=150 | lost=0
```

Keep the machine in its normal state during warm-up.

### Detector settings (`firmware/main/main.c`)

| Macro | Default | Meaning |
|---|---|---|
| `DEFAULT_WARMUP` | 100 (sensor), 500 (serial) | warm-up windows: first half for normalisation, second half for the threshold |
| `THRESH_MULT` | 3.5 | threshold = 3.5 x mean warm-up residual |
| `GATE_UPDATES` | 1 | do not update the model on windows above the threshold |
| `RELEARN_SEC` | 60 | after 60 s of signal flagged without a break, accept the new state as normal |

Serial commands: `RESET`, `WARMUP n`, `RELEARN n` (windows, 0 = off), `STATS`.

## Data

Download from the [CWRU Bearing Data Center](https://engineering.case.edu/bearingdatacenter)
(12 kHz drive-end, 0 HP) into `data/cwru/`:

| File | Condition | Direct link |
|---|---|---|
| `97.mat` | normal | https://engineering.case.edu/sites/default/files/97.mat |
| `105.mat` | inner race 0.007 in | https://engineering.case.edu/sites/default/files/105.mat |
| `118.mat` | ball 0.007 in | https://engineering.case.edu/sites/default/files/118.mat |
| `130.mat` | outer race 0.007 in | https://engineering.case.edu/sites/default/files/130.mat |
| `169.mat` | inner race 0.014 in | https://engineering.case.edu/sites/default/files/169.mat |
| `209.mat` | inner race 0.021 in | https://engineering.case.edu/sites/default/files/209.mat |

## Reproducing the hardware results

Python 3.9+ with `pip install pyserial numpy scipy`. Flash the **serial** build first.

**CWRU, fault-type protocol** (normal, inner race, normal again, ball, outer race; 700 scored windows):

```
python tools/send_cwru_raw.py --port COM6 > cwru_types.log
python tools/summarize_cwru.py cwru_types.log
```

**CWRU, severity protocol** (normal, IR007, IR014, IR021; 700 windows each, overlapping by about two thirds,
so 60 s of signal is 4160 windows):

```
python tools/send_cwru_raw.py --port COM6 --protocol severity --relearn 4160 > cwru_severity.log
python tools/summarize_cwru.py cwru_severity.log --phases normal:700,IR007:700,IR014:700,IR021:700
```

**Live sensor runs.** Flash the **sensor** build, mount the module on the machine, let it run for
2 minutes, then:

```
python tools/capture_serial.py --port COM6 --seconds 600 --out live.log
python tools/summarize_live.py live.log --faults 150-210,330-390 --offset 0
python tools/feature_trend.py live.log --bin 15
```

`--faults` lists the fault intervals in seconds on the operator's clock; `--offset` shifts them if
the operator started timing after the recording began.

**Replaying a live log** through the serial build (for example with a different re-learn length):

```
python tools/replay_features.py live.log --relearn 117 --faults 150-270,390-510 --offset 70
```

`tools/send_cwru.py` sends simulated feature vectors and is kept for quick smoke tests.

## Memory and timing (measured on the ESP32-S3)

- Model: 7,184 B; detector: 6,228 B; all static, no heap allocation in the application code.
- Per 512-sample window: features about 80 us, prediction and update 0.15 to 0.8 ms on average
  (up to about 8 ms during a drift-triggered promotion).

## License

MIT, see `LICENSE`.
