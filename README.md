# Indian Railways Track Geometry Trolley — ESP-IDF + FreeRTOS Firmware

[![ESP-IDF & Host C Firmware CI](https://github.com/Karthikeyaburra/railway-track-geometry-trolley/actions/workflows/ci.yml/badge.svg)](https://github.com/Karthikeyaburra/railway-track-geometry-trolley/actions/workflows/ci.yml)

Pure **C11 + FreeRTOS (ESP-IDF v5.x)** firmware for an ESP32-based railway track geometry measurement trolley. Measures **track gauge**, **cross-level roll**, and **cant (superelevation)** at deterministic **500 m** checkpoints using hardware pulse counting, register-level I2C sensor drivers, a 1D Kalman filter, and decoupled wireless cloud telemetry.

---

## Field Deployment & Hardware Prototype

Tested on live **Indian Railways Broad Gauge (1676 mm)** track:

| KTR Linear Gauge Probe on Rail Head | Full Rail-to-Rail Trolley Assembly |
| :---: | :---: |
| ![KTR linear displacement probe contacting rail gauge face](docs/images/ktr_rail_gauge_probe.jpg) | ![Full track geometry trolley spanning Indian Railways broad gauge rails](docs/images/full_trolley_on_track.jpg) |
| Spring-loaded KTR 0–25 mm linear displacement sensor contacting the inner rail gauge face while twin rollers ride the rail crown. | Complete rail-to-rail beam: KTR gauge probe (top rail), centered ESP32/ADS1115/MPU6050 enclosure, USB power pack, and rotary encoder measuring wheel (bottom rail). |

| Inside the Electronics Enclosure | On-Track Field Validation |
| :---: | :---: |
| ![ESP32, ADS1115 16-bit I2C ADC, and MPU6050 IMU inside enclosure](docs/images/electronics_enclosure.jpg) | ![Field inspection and testing of track geometry trolley on Indian Railways track](docs/images/field_testing_live_track.jpg) |
| ESP32 DevKit interfaced over shared 400 kHz I2C with the `ADS1115` 16-bit ADC+PGA and `MPU6050` 6-axis IMU inside a strain-relieved ABS enclosure. | Live field evaluation on Indian Railways broad gauge track with track engineering staff verifying sensor contact and wireless readings. |

---

## System & FreeRTOS Architecture

```mermaid
flowchart LR
    subgraph HW["Hardware Peripherals (ESP32)"]
        ENC["Rotary Encoder\n(Hardware PCNT 4x Quad\n+ 1 us Glitch Filter)"]
        MPU["MPU6050 IMU\n(I2C 400 kHz + INT GPIO23)"]
        ADS["ADS1115 16-bit ADC\n(Single-Shot Power-Down\nKTR 0-25 mm Sensor)"]
    end

    subgraph C1["Core 1 — Deterministic Real-Time"]
        IMU_T["ImuTask (Prio 6, 100 Hz)\n1D Kalman Roll Filter"]
        GEOM_T["GeometrySampleTask (Prio 5)\nEvent-Driven 500 m Snapshot\nGauge + Cant + CRC16"]
    end

    subgraph C0["Core 0 — Wireless & Health"]
        UP_T["CloudUploadTask (Prio 3)\nBatched JSON PUT + Offline Retry\nWi-Fi Modem-Sleep"]
        HLTH_T["HealthMonitorTask (Prio 2)\nTWDT + Stack HWM + WCET"]
    end

    MPU -- "IRAM_ATTR ISR\nvTaskNotifyGiveFromISR" --> IMU_T
    ENC -- "1 m PCNT Watchpoint ISR\nEvery 500 m Notify" --> GEOM_T
    IMU_T -. "Spinlock Atomic Roll" .-> GEOM_T
    ADS -- "Shared I2C Mutex\n(Priority Inheritance)" --> GEOM_T
    GEOM_T -- "Static Queue\n(32 Checkpoints = 16 km)" --> UP_T
```

---

## Key Embedded & RTOS Design Highlights

| Concept | Implementation |
| :--- | :--- |
| **Zero Dynamic Heap Allocation** | All 4 FreeRTOS tasks, the 32-entry telemetry queue, I2C mutex, and Wi-Fi event group use `xTaskCreateStaticPinnedToCore` / `xQueueCreateStatic` / `xSemaphoreCreateMutexStatic`. |
| **Hardware `PCNT` Quadrature Decoder** | Uses ESP32's dedicated Pulse Counter peripheral with a **1 µs hardware glitch filter** and a 1.0 m watchpoint ISR (`IRAM_ATTR`) to prevent 16-bit counter overflow over multi-kilometer runs with zero CPU polling overhead. |
| **Register-Level I2C Drivers + Bus Recovery** | Direct register drivers for `MPU6050` (42 Hz DLPF vibration rejection, ±4 g shock headroom, coherent 14-byte burst read) and `ADS1115` (±4.096 V FSR, 0.125 mV/LSB, bounded timeout), protected by a priority-inheritance mutex and `i2c_master_bus_reset()` recovery on glitches. |
| **1D Kalman Filter (Pure C11)** | 2-state filter (`[roll_deg, gyro_bias_dps]`) attenuating short rail-joint shock impulses while eliminating gyro drift and avoiding MPU6050 DMP FIFO overflow stalls. |
| **Low-Power Wireless Design** | `ADS1115` runs in **single-shot power-down mode** (0.5 µA idle between 500 m triggers); Wi-Fi uses **802.11 Modem-Sleep (`WIFI_PS_MIN_MODEM`)** between batched JSON uploads; `GeometrySampleTask` sleeps at 0% CPU until the 500 m checkpoint interrupt fires. |
| **Safety, Integrity & Diagnostics** | Every `track_sample_t` record is sealed with **CRC16-CCITT** before enqueueing; **Task Watchdog (`TWDT`)** guards the real-time loop; `HealthMonitorTask` reports live stack high-water marks (`uxTaskGetStackHighWaterMark`), IMU WCET (µs), and queue depth. |

---

## Hardware Pinout

| Signal | ESP32 GPIO | Peripheral / Notes |
| :--- | :---: | :--- |
| `I2C_SDA` | `GPIO 21` | Shared 400 kHz I2C bus (`MPU6050` `0x68` + `ADS1115` `0x48`) |
| `I2C_SCL` | `GPIO 22` | Shared 400 kHz I2C bus with mutex + bus recovery |
| `MPU_INT` | `GPIO 23` | `MPU6050` `DATA_RDY` rising-edge `IRAM_ATTR` ISR |
| `ENC_CH_A` | `GPIO 32` | Rotary encoder Channel A → `PCNT` hardware quadrature |
| `ENC_CH_B` | `GPIO 33` | Rotary encoder Channel B → `PCNT` hardware quadrature |

---

## Quick Start

### 1. Run Pure-C11 Host Unit Tests (No Hardware Required)
```bash
cmake -S test -B build_test
cmake --build build_test
ctest --test-dir build_test --output-on-failure
```

### 2. Build & Flash to ESP32 (ESP-IDF v5.2+)
```bash
idf.py set-target esp32
idf.py menuconfig   # Toggle DEMO_SIM_MODE, Wi-Fi/Firebase credentials, checkpoint distance
idf.py build flash monitor
```

