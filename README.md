# Railway Track Geometry Trolley (ESP-IDF / FreeRTOS)

[![ESP-IDF & Host C Firmware CI](https://github.com/Karthikeyaburra/railway-track-geometry-trolley/actions/workflows/ci.yml/badge.svg)](https://github.com/Karthikeyaburra/railway-track-geometry-trolley/actions/workflows/ci.yml)

Pure C11 / ESP-IDF + FreeRTOS firmware rewrite of the ESP32 track geometry trolley I built and field-tested on Indian Railways Broad Gauge track during my internship. The trolley measures **track gauge** (KTR 0–25 mm linear displacement sensor through an `ADS1115`), **roll** (`MPU6050` with a 1D Kalman filter), and **cant** at 500 m intervals tracked by a rotary encoder, then uploads each checkpoint to Firebase RTDB. The photos below are from field testing the original Arduino prototype on live tracks; this C / ESP-IDF version is currently verified via strict C11 host unit tests, ESP-IDF CI builds, and built-in simulation mode.

## Prototype Hardware

| KTR Gauge Probe on Rail Head | Rail-to-Rail Trolley Assembly |
| :---: | :---: |
| ![KTR linear displacement probe contacting rail gauge face](docs/images/ktr_rail_gauge_probe.jpg) | ![Full track geometry trolley spanning Indian Railways broad gauge rails](docs/images/full_trolley_on_track.jpg) |

| Electronics Enclosure (ESP32, ADS1115, MPU6050) | On-Track Field Testing |
| :---: | :---: |
| ![ESP32, ADS1115 16-bit I2C ADC, and MPU6050 IMU inside enclosure](docs/images/electronics_enclosure.jpg) | ![Field inspection and testing of track geometry trolley on Indian Railways track](docs/images/field_testing_live_track.jpg) |

## Architecture

```mermaid
flowchart LR
    subgraph HW["ESP32 Peripherals"]
        ENC["Rotary Encoder\n(Hardware PCNT 4x Quad\n+ 1 us Glitch Filter)"]
        MPU["MPU6050 IMU\n(I2C 400 kHz + INT GPIO23)"]
        ADS["ADS1115 ADC\n(Single-Shot Power-Down\nKTR 0-25 mm Sensor)"]
    end

    subgraph C1["Core 1 — Sensing"]
        IMU_T["ImuTask (Prio 6, 100 Hz)\n1D Kalman Roll Filter"]
        GEOM_T["GeometrySampleTask (Prio 5)\n500 m Gauge + Cant + CRC16"]
    end

    subgraph C0["Core 0 — Network & Health"]
        UP_T["CloudUploadTask (Prio 3)\nSingle JSON PUT + Retry\nWi-Fi Modem-Sleep"]
        HLTH_T["HealthMonitorTask (Prio 2)\nTWDT + Stack HWM + WCET"]
    end

    MPU -- "IRAM_ATTR ISR" --> IMU_T
    ENC -- "+/-1 m PCNT Watchpoint\nNotify Every 500 m" --> GEOM_T
    IMU_T -. "Spinlock Roll" .-> GEOM_T
    ADS -- "Shared I2C Mutex" --> GEOM_T
    GEOM_T -- "Static Queue (32 entries)" --> UP_T
```

The rewrite separates real-time sensing on Core 1 from networking on Core 0 so Wi-Fi stalls never drop encoder pulses or sensor samples. Application RTOS objects (tasks, queue, mutex, event group) are statically allocated, while ESP-IDF's peripheral and Wi-Fi drivers manage their own allocations. Both `MPU6050` and `ADS1115` use custom register-level drivers over a mutex-protected 400 kHz I2C bus with bus-reset recovery; `ADS1115` runs in single-shot power-down mode (~15 usable bits in single-ended ±4.096 V mode) and Wi-Fi enables `WIFI_PS_MIN_MODEM` for reduced power between checkpoints. Cant uses the Broad Gauge railhead center-to-center baseline (`gauge_mm + 74 mm` ≈ 1750 mm), and the 0–25 mm KTR stroke is centered around 1676 mm (`1663.5–1688.5 mm`) so both tight and wide gauge tolerances can be detected.

## Pinout

| Signal | GPIO | Notes |
| :--- | :---: | :--- |
| `I2C_SDA` / `I2C_SCL` | `21` / `22` | Shared 400 kHz I2C (`MPU6050` `0x68`, `ADS1115` `0x48`) |
| `MPU_INT` | `23` | `MPU6050` `DATA_RDY` rising-edge `IRAM_ATTR` ISR |
| `ENC_CH_A` / `ENC_CH_B` | `32` / `33` | Rotary encoder quadrature channels (`PCNT`) |

## Build & Test

```bash
# Host C11 unit tests (-Wall -Wextra -Werror -Wshadow -Wconversion)
cmake -S test -B build_test
cmake --build build_test
ctest --test-dir build_test --output-on-failure

# ESP32 firmware (ESP-IDF v5.2+)
idf.py set-target esp32
idf.py menuconfig   # Configure DEMO_SIM_MODE, Wi-Fi/Firebase, checkpoint interval
idf.py build flash monitor
```

## Known Limitations

This ESP-IDF rewrite has been verified in host unit tests and CI builds (both simulation and hardware configs), not yet re-run on physical tracks, so the Firebase HTTPS path (using ESP-IDF's certificate bundle) still needs on-hardware verification. Wheel diameter (`WHEEL_DIAMETER_M`) and encoder `ENCODER_PPR` in `main/app_config.h` must be calibrated to the mounted encoder wheel before field deployment, and accelerometer-aided roll will experience slight bias from centripetal acceleration if pushed quickly through curves.
