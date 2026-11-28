# RaGaSa - Radar-based Gauging and Surface-velocity Acquisition System

![RaGaSa Banner](https://img.shields.io/badge/RaGaSa-River%20Radar%20DAQ-blue?style=for-the-badge)
![ESP32-S3](https://img.shields.io/badge/ESP32--S3-Dual%20Core-green?style=for-the-badge)
![Thesis](https://img.shields.io/badge/TUP%20Visayas-Bachelor%27s%20Thesis-orange?style=for-the-badge)

> **Non-contact river monitoring station** measuring water stage (HLK-LD2413 24GHz FMCW radar) and surface velocity (CDM324 24.125GHz CW Doppler radar), computing discharge on-device, logging to MicroSD, with BLE-woken WiFi AP and captive portal dashboard.

---

## 📋 System Overview

| Parameter | Specification |
|-----------|---------------|
| **MCU** | ESP32-S3 (Dual-core Xtensa LX7 @ 240 MHz) |
| **Level Sensor** | HLK-LD2413 24 GHz FMCW Radar (UART, ±2 mm accuracy) |
| **Velocity Sensor** | CDM324 24.125 GHz CW Doppler (IF → ADC1_CH3, ADC Continuous Mode) |
| **Sampling Rate** | 16.384 kHz (128-point FFT, ~128 Hz/bin resolution) |
| **Data Logging** | MicroSD SPI, CSV @ 1 Hz base / 5 Hz event (`timestamp_ms,level_mm,velocity_ms,discharge_m3s,battery_v,solar_v,spectrum_validity_pct`) |
| **Network** | Open WiFi AP + mDNS (`radardaq.local`) + Captive Portal |
| **Power Management** | BLE Auto-wake + 5-min AP inactivity timeout |
| **Dashboard** | 4-page responsive web app (Level, Velocity, DAQ Trends, Calibration) |
| **Spectrum Validity** | Peak magnitude > -60 dB, 10–4000 Hz (Obj 3b) |
| **Battery/Solar Monitor** | ADC1_CH2 (GPIO3), ADC1_CH4 (GPIO5) with 100k/47k dividers (Obj 3c) |
| **Hybrid Logging** | 1 Hz base, 5 Hz on level rate >50 mm/s or vel rate >0.15 m/s |

---

## 🏗️ Architecture

```
┌────────────────────────────────────────────────────────────────┐
│                      ESP32-S3                                  │
├──────────────────────────────┬─────────────────────────────────┤
│           CORE 0               │            CORE 1             │
│  (Network Stack)               │  (Signal Processing)          │
│  • WiFi AP / Station           │  • ADC Continuous @ 16.384 kHz│
│  • mDNS (radardaq.local)       │  • 128-point FFT (arduinoFFT) │
│  • BLE Server (Wake-on-connect)│  • HLK-LD2413 UART Parser     │
│  • AsyncWebServer + DNSServer  │  • MicroSD SPI Logging        │
│  • Captive Portal Redirect     │  • Discharge Computation      │
└────────────────────────────────┴───────────────────────────────┘
```

---

## 📐 Physics & Computation

### Surface Velocity (Doppler)
```
vs = c · fc / (2 · f0 · sin θ)

c        = 299,792,458 m/s (speed of light)
f0       = 24.125 GHz (CDM324 carrier)
θ        = 45° (incidence angle)
fc       = peakBin × (fs / N)  [Hz]
VEL_SCALE = c / (2·f0·sinθ) ≈ 0.00875 m/s per Hz
```

### Discharge (Velocity-Area Method)
```
Q = α · β · vs · A(h)

α = 0.80  (surface-to-mean velocity coefficient, ISO 748)
β = 1.00  (footprint factor, calibrated via float runs)
A(h)      = wetted cross-sectional area from survey table
h         = sensorHeightMm - radarDistanceMm
```

### Spectrum Validity (Thesis Obj 3b)
```
Valid if: peakMagnitude > -60 dB AND 10 Hz < peakFrequency < 4000 Hz
Reported as: spectrum_validity_pct = (validFrames / totalFrames) × 100
```

### Battery/Solar Monitoring (Thesis Obj 3c)
```
Voltage divider: R1=100k, R2=47k → ratio = 3.128
Max input: 8.4V (2S LiFePO4) → 2.68V at ADC (within 3.3V range)
GPIO3 = ADC1_CH2 (Battery), GPIO5 = ADC1_CH4 (Solar)
```

---

## 🔌 Hardware Wiring

| Component | ESP32-S3 Pin | Notes |
|-----------|--------------|-------|
| HLK-LD2413 3V3 | 3V3 | **3.3V ONLY** (3.0–3.6V) |
| HLK-LD2413 GND | GND | Common ground |
| HLK-LD2413 OT1 (TX) | GPIO 6 | UART RX (Serial1) |
| HLK-LD2413 RX | GPIO 7 | UART TX (Serial1) |
| CDM324 IF Output | GPIO 4 (ADC1_CH3) | Via MCP6022 + MAX9814 AFE |
| CDM324 VCC | 3V3 | |
| CDM324 GND | GND | |
| MicroSD CS | GPIO 10 | SPI |
| MicroSD MOSI | GPIO 11 | SPI |
| MicroSD SCK | GPIO 12 | SPI |
| MicroSD MISO | GPIO 13 | SPI |
| **Battery Monitor** | **GPIO 3 (ADC1_CH2)** | **100k/47k divider → BAT+** |
| **Solar Monitor** | **GPIO 5 (ADC1_CH4)** | **100k/47k divider → SOLAR+** |

> **Anti-alias Filter:** 4th-order Butterworth @ 1.5 kHz between CDM324 and ADC (fc = fs/2 = 8.192 kHz)
> **Note:** GPIO1/2 are USB CDC — cannot use for ADC. Use GPIO3 & GPIO5 instead.

---

## 🚀 Getting Started

### 1. Hardware Assembly
1. Wire per table above
2. Mount HLK-LD2413 at known height above riverbed (measure `sensorHeightMm`)
3. Aim CDM324 at 45° to water surface, footprint centered in flow
4. Insert MicroSD card (FAT32, ≤32 GB)
5. **Wire voltage dividers:**
   - `BAT+ → 100kΩ → GPIO3 → 47kΩ → GND`
   - `SOLAR+ → 100kΩ → GPIO5 → 47kΩ → GND`

### 2. Firmware Upload
```bash
# Arduino IDE
Board: ESP32S3 Dev Module
USB CDC On Boot: Enabled
Partition: Huge APP (3MB No OTA/1MB SPIFFS)
PSRAM: Disabled (Super Mini N16R0 has no PSRAM)
Flash Size: 16MB
```

Required libraries (Library Manager):
- `ESPAsyncWebServer` (me-no-dev)
- `AsyncTCP` (me-no-dev)
- `arduinoFFT` (kosme)

Click **Verify** → **Upload**

### 3. First Boot & Calibration
1. Power on → BLE advertises as **"LD2413-Radar"**
2. Open **nRF Connect** (Android/iOS) → Connect to BLE device
3. WiFi AP starts: **"LD2413-Radar"** (open, no password)
4. Join WiFi → Browser opens captive portal → `http://radardaq.local`
5. Go to **Calibration** page → Enter sensor height (mm) → **Save**
6. Verify **Level** page shows correct water level

---

## 📱 Device Compatibility

| Device | OS | Browser | Access Method |
|--------|-----|---------|---------------|
| Android | 8.0+ | Chrome, Firefox, Samsung Internet | WiFi + `http://radardaq.local` |
| iPhone/iPad | iOS 14+ | Safari, Chrome | WiFi + `http://radardaq.local` |
| Windows | 10/11 | Edge, Chrome, Firefox | WiFi + `http://radardaq.local` |
| macOS | 10.15+ | Safari, Chrome | WiFi + `http://radardaq.local` |
| Linux | Any | Chrome, Firefox | WiFi + `http://radardaq.local` |

> **No internet required** — ESP32 hosts its own network. BLE 4.0+ needed only for wake-up.

---

## 🌐 Web Dashboard

| Page | Features |
|------|----------|
| **Level** | Real-time distance/level, rolling chart (200 samples), sensor height |
| **Velocity** | Peak frequency, surface velocity (m/s), FFT spectrum (0–8192 Hz) |
| **DAQ Trends** | Discharge (m³/s) trend, α/β coefficients, CSV download, recent log view |
| **Calibration** | Zero-reference height entry, persists to flash (Preferences) |

**Colors:** Blue (`#58a6ff`) for level, Orange (`#f78166`) for velocity/discharge

---

## 💾 Data Logging

**File:** `/river_log.csv` on MicroSD
```csv
timestamp_ms,level_mm,velocity_ms,discharge_m3s,battery_v,solar_v,spectrum_validity_pct
1704067200123,1234.5,0.847,0.0234,7.12,0.00,98.5
1704067201123,1234.2,0.851,0.0235,7.11,5.23,97.2
```

- **Hybrid interval:** 1 Hz base, 5 Hz during events (level rate >50 mm/s or velocity rate >0.15 m/s)
- Auto-creates header on first boot
- Download via **DAQ Trends** page or remove SD card

---

## 🔋 Power Management

| Mode | Current (est.) | Trigger |
|------|----------------|---------|
| **Active (AP + FFT + Logging)** | ~180 mA | BLE connect / manual |
| **Sleep (BLE only)** | ~15 mA | 5 min no WiFi clients |
| **Deep Sleep (optional)** | <1 mA | RTC alarm (DS3231) |

**BLE Wake Flow:**
1. AP times out after 5 min inactivity → shuts down
2. User opens nRF Connect → connects to "LD2413-Radar"
3. ESP32 detects BLE connect → restarts WiFi AP instantly
4. User joins WiFi → accesses dashboard

---

## 📚 Thesis Validation Plan (Imbang River)

| Objective | Method | Standard | Samples | Status |
|-----------|--------|----------|---------|--------|
| **Obj 1** | Stage measurement | ISO 4373:2022 | ≥30 pairs/flow class | ✅ Implemented |
| **Obj 2** | Surface velocity | WMO 2010 | ≥60 float runs | ✅ Implemented |
| **Obj 3a** | Discharge computation | ISO 748:2021 | ≥30 verticals | ✅ Implemented |
| **Obj 3b** | Spectrum validity | Custom metric | Continuous | ✅ Implemented |
| **Obj 3c** | Battery/solar monitor | Custom | Continuous | ✅ Implemented |

**Location:** Imbang River, Brgy. San Fernando, Talisay City, Negros Occidental

---

## 🛠️ Development

### Repository Structure
```
radar_test/
├── radar_test.ino      # Main firmware (~980 lines)
├── README.md           # This file
└── MANUAL.md           # Instruction & Maintenance Manual
```

### Build Requirements
- Arduino IDE 2.x + ESP32 Board Package 3.x
- Or PlatformIO (`platformio.ini` not yet included)

### Key Configurations (in `radar_test.ino`)
```cpp
// Physics
const float INCIDENCE_ANGLE_DEG = 45.0f;
const float VEL_SCALE = SPEED_OF_LIGHT / (2.0f * RADAR_FREQ * sin(INCIDENCE_ANGLE_RAD));

// Discharge coefficients
const float ALPHA_COEFF = 0.80f;
const float BETA_COEFF  = 1.00f;

// Cross-section (edit for your site)
XSPoint crossSection[] = { {0,0}, {100,500}, ... };

// Spectrum validity thresholds
const float MIN_PEAK_MAG_DB = -60.0f;
const float MIN_PEAK_FREQ_HZ = 10.0f;
const float MAX_PEAK_FREQ_HZ = 4000.0f;

// Hybrid logging
const uint32_t LOG_INTERVAL_BASE_MS = 1000;
const uint32_t LOG_INTERVAL_FAST_MS  = 200;
const float LEVEL_CHANGE_THRESHOLD_MM = 50.0;
const float VEL_CHANGE_THRESHOLD_MS  = 0.15;

// AP timeout
const uint32_t AP_TIMEOUT_MS = 5 * 60 * 1000;
```

---

## 📄 License & Citation

**Academic Use:** Bachelor's Thesis, Technological University of the Philippines - Visayas (2025)

**Author:** [Your Name] — [Program/Department]

**Adviser:** [Adviser Name]

If you use this work, please cite:
```
@thesis{raga2025,
  title={RaGaSa: Radar-based Gauging and Surface-velocity Acquisition System for Non-contact River Monitoring},
  author={[Your Name]},
  school={Technological University of the Philippines - Visayas},
  year={2025}
}
```

---

## 🤝 Acknowledgments

- HLK-LD2413 protocol reference: HLK Tech datasheet
- CDM324 application notes: RFbeam Microwave
- arduinoFFT library: kosme
- ESPAsyncWebServer: me-no-dev
- FreeRTOS dual-core patterns: Espressif documentation

---

**Built for Imbang River. Tested at TUP Visayas. Deployed for science.** 🌊