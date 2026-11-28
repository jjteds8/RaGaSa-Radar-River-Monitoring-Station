# RaGaSa Instruction & Maintenance Manual

**Document Version:** 1.1  
**System:** Radar-based Gauging and Surface-velocity Acquisition System  
**Institution:** Technological University of the Philippines - Visayas  
**River Site:** Imbang River, Brgy. San Fernando, Talisay City

---

## Table of Contents

1. [Safety Warnings](#1-safety-warnings)
2. [System Components](#2-system-components)
3. [Installation Procedure](#3-installation-procedure)
4. [Commissioning & Calibration](#4-commissioning--calibration)
5. [Daily Operation](#5-daily-operation)
6. [Data Retrieval](#6-data-retrieval)
7. [Maintenance Schedule](#7-maintenance-schedule)
8. [Troubleshooting](#8-troubleshooting)
9. [Firmware Updates](#9-firmware-updates)
10. [Spare Parts & Consumables](#10-spare-parts--consumables)
11. [Appendix: Technical Specifications](#appendix-technical-specifications)

---

## 1. Safety Warnings

### 1.1 Electrical Safety
- ⚡ **ESP32-S3 operates at 3.3V logic** — Do not apply 5V to any GPIO
- ⚡ **HLK-LD2413 is 3.3V ONLY** (3.0–3.6V) — 5V will destroy it
- ⚡ Use regulated 3.3V supply (LDO or buck converter) from battery/solar
- ⚡ Common ground all components (radars, MCU, SD card, AFE)

### 1.2 RF Radiation
- 📡 HLK-LD2413: 24 GHz FMCW, <20 dBm EIRP (license-exempt ISM band)
- 📡 CDM324: 24.125 GHz CW, <10 dBm EIRP
- Both comply with FCC Part 15 / ETSI EN 300 440 for short-range devices
- No special licensing required for river monitoring deployment

### 1.3 Environmental
- 🌧️ **IP67 enclosure required** for outdoor deployment
- 🌡️ Operating temperature: -20°C to +60°C (ESP32-S3 industrial grade)
- 💧 Conformal coat PCB if humidity >90% RH
- ⚡ Lightning protection: Gas discharge tube on antenna feeds if mast-mounted

### 1.4 River Deployment
- 🌊 Secure mounting to withstand flood velocities (>3 m/s)
- 🌊 Use stainless steel (316) hardware for corrosion resistance
- 🌊 Sensor height > max flood level + 500 mm clearance
- 🌊 Warning signage: "Monitoring Equipment — Do Not Disturb"

---

## 2. System Components

### 2.1 Bill of Materials

| Qty | Component | Part Number | Notes |
|-----|-----------|-------------|-------|
| 1 | ESP32-S3 Dev Module | ESP32-S3-DevKitC-1 / Super Mini | 16MB Flash, **No PSRAM** (N16R0) |
| 1 | 24 GHz FMCW Radar | HLK-LD2413 | Water level |
| 1 | 24.125 GHz Doppler Radar | CDM324 | Surface velocity |
| 1 | Dual Op-Amp | MCP6022 | IF pre-amp (×10) |
| 1 | Electret Mic Amp | MAX9814 | Auto-gain stage |
| 1 | 4th-Order Butterworth Filter | Custom PCB | 1.5 kHz fc, Sallen-Key |
| 1 | MicroSD Module | SPI, 3.3V | ≤32 GB, FAT32 |
| 1 | Solar Panel | 10W, 5V/2A | With MPPT charger |
| 1 | LiFePO4 Battery | 3.2V, 6Ah (2S2P = 6.4V) | With BMS |
| 1 | IP67 Enclosure | 200×150×80 mm | Polycarbonate |
| 1 | Mounting Bracket | 316 SS | For bridge/pole mount |
| Misc | Cable glands, connectors, heat shrink | M12/M16 | IP68 rated |

### 2.2 Block Diagram

```
┌─────────────┐     UART      ┌──────────────────┐
│ HLK-LD2413  │◄──────────────►│   ESP32-S3       │
│ (Level)     │   115200 8N1  │   Core 1: UART   │
└─────────────┘               │   Parser         │
                              └────────┬─────────┘
                                       │
                    ┌──────────────────┼──────────────────┐
                    │                  │                  │
              ┌─────▼─────┐      ┌─────▼─────┐      ┌─────▼─────┐
              │  ADC Cont │      │   SPI     │      │  UART0    │
              │  (Core 1) │      │  (Core 1) │      │  (Debug)  │
              └─────┬─────┘      └─────┬─────┘      └───────────┘
                    │                  │
              ┌─────▼─────┐      ┌─────▼─────┐
              │  CDM324   │      │  MicroSD  │
              │  Doppler  │      │  (CSV)    │
              └───────────┘      └───────────┘
              ┌─────▼─────┐      ┌─────▼─────┐
              │  Battery  │      │   Solar   │
              │  Monitor  │      │  Monitor  │
              │  GPIO3    │      │  GPIO5    │
              └───────────┘      └───────────┘

┌─────────────────────────────────────────────────────────────┐
│                      CORE 0 (Network)                        │
│  WiFi AP  •  mDNS  •  BLE  •  AsyncWebServer  •  DNSServer  │
└─────────────────────────────────────────────────────────────┘
```

---

## 3. Installation Procedure

### 3.1 Pre-Deployment Bench Test
1. **Verify firmware upload** — Open Serial Monitor (115200), confirm:
   ```
   === RaGaSa River Radar DAQ ===
   Loaded sensor height: 0 mm
   mDNS: http://radardaq.local
   BLE Advertising started
   AP Started: LD2413-Radar (192.168.4.1)
   ```

2. **Test HLK-LD2413** — Point at wall 2m away, check Level page shows ~2000 mm

3. **Test CDM324** — Wave hand near sensor, Velocity page should show non-zero peak

4. **Test SD Card** — Check DAQ Trends page → "Download CSV Log" creates file

5. **Test BLE Wake** — Disconnect WiFi, wait 6 min, reconnect via nRF Connect → AP restarts

6. **Test Battery/Solar ADC** — Apply known voltage to dividers, verify dashboard readings

7. **Test Spectrum Validity** — Check DAQ Trends / API for `spectrum_validity_pct`

### 3.2 Site Survey (Imbang River)
1. **Select mounting location:**
   - Bridge pier or dedicated mast on riverbank
   - Clear line-of-sight to water surface (no vegetation, debris)
   - Stable foundation (no vibration from traffic)

2. **Measure & record:**
   - `sensorHeightMm`: Vertical distance from HLK-LD2413 aperture to riverbed (staff gauge zero)
   - CDM324 incidence angle: Confirm 45° ± 2° to water surface
   - CDM324 footprint center: Mid-channel, perpendicular to flow
   - Cross-section survey points (for A(h) table)

3. **Document with photos** — Mounting geometry, sensor angles, surroundings

### 3.3 Mechanical Installation

#### 3.3.1 HLK-LD2413 (Level Radar)
```
Mounting: Vertical, aperture facing DOWN to water
Height:   sensorHeightMm above riverbed (staff gauge zero)
Clearance: >500 mm above max flood level
Orientation: Perpendicular to water surface (±2°)
Cable:    Shielded 4-wire (VCC, GND, TX, RX) through gland
```

#### 3.3.2 CDM324 (Velocity Radar)
```
Mounting: 45° angle to horizontal, aimed at water surface
Azimuth:  Perpendicular to flow direction (±5°)
Height:   1–2 m above low-water level (avoid splash zone)
Footprint: Elliptical ~0.5m × 1m at 1.5m range
AFE Box:  Mount near sensor, shielded, short cables to ADC
```

#### 3.3.3 Electronics Enclosure
```
Location:  On mast/bridge, shaded, accessible
Mounting:  316 SS U-bolts, vibration damped
Cable Entry: M16 glands, drip loops
Vent:     Gore-Tex vent (prevents condensation)
Grounding: Enclosure → earth rod (lightning protection)
```

### 3.4 Electrical Installation

#### 3.4.1 Power System
```
Solar Panel (10W) → MPPT Charger (CN3975) → LiFePO4 2S2P (6.4-7.2V) w/ BMS
                                                    ↓
                                              LT1963 LDO / MP2307 Buck
                                                    ↓
                                              5V Rail → ESP32 5V pin
                                                    ↓
                                              Onboard AMS1117-3.3 → 3.3V Rail
                                                    ↓
                                              HLK-LD2413, CDM324, AFE, SD
```

#### 3.4.2 Voltage Dividers for Battery/Solar Monitoring
```
Battery+ (max 8.4V) → 100kΩ → GPIO3 (ADC1_CH2) → 47kΩ → GND
Solar+   (max 8.4V) → 100kΩ → GPIO5 (ADC1_CH4) → 47kΩ → GND

Divider ratio = (100+47)/47 = 3.128
8.4V × 47/147 = 2.68V at ADC (safe for 3.3V ADC)
```

#### 3.4.3 Wiring Checklist
- [ ] All grounds common (star point at battery negative)
- [ ] HLK-LD2413: 3.3V, GND, GPIO6 (RX), GPIO7 (TX)
- [ ] CDM324: 3.3V, GND, IF → AFE → GPIO4 (ADC1_CH3)
- [ ] Battery divider: BAT+ → 100k → GPIO3 → 47k → GND
- [ ] Solar divider: SOL+ → 100k → GPIO5 → 47k → GND
- [ ] MicroSD: GPIO10 (CS), 11 (MOSI), 12 (SCK), 13 (MISO)
- [ ] No floating pins — enable internal pull-ups where needed
- [ ] Continuity test all connections before power-on

---

## 4. Commissioning & Calibration

### 4.1 Zero-Reference Calibration (Critical)

**When:** After installation, after any sensor remount, monthly verification

**Procedure:**
1. Power on system, wait for AP + BLE
2. Connect phone to BLE ("LD2413-Radar") via nRF Connect
3. Join WiFi "LD2413-Radar", open `http://radardaq.local`
4. Navigate to **Calibration** page
5. **Measure actual sensor height** (tape measure from aperture to riverbed/staff gauge zero)
6. Enter value in mm → **Save Calibration**
7. Verify **Level** page shows correct water level vs staff gauge

**Formula:** `Water Level = sensorHeightMm - Radar Distance`

> ⚠️ **Error in sensorHeightMm = Direct error in water level.** Verify with staff gauge.

### 4.2 Velocity Calibration (Float Runs)

**When:** Initial deployment, after CDM324 remount, seasonal (temperature affects speed of sound)

**Equipment:** Oranges/biodegradable floats, stopwatch, 10m measured reach, GPS/rangefinder

**Procedure:**
1. Choose steady, uniform flow section (straight reach, no eddies)
2. Release float upstream, time travel over 10m reach (≥10 runs)
3. Record: `v_float = distance / time` (m/s)
4. Simultaneously log RaGaSa `velocity_ms` (surface velocity)
5. Compute `β = v_float_mean / v_radar_mean`
6. Update `BETA_COEFF` in firmware → recompile/upload

**Typical β:** 0.85–1.15 (accounts for footprint averaging, wind drift)

### 4.3 Cross-Section Survey (for A(h))

**When:** Initial deployment, after major flood changes channel geometry

**Equipment:** Total station or RTK-GPS, survey rod, data logger

**Procedure:**
1. Establish benchmark (permanent marker on bridge/abutment)
2. Survey cross-section perpendicular to flow at radar footprint
3. Record: `(offset_mm, elevation_mm)` pairs from left bank (water edge = 0)
4. Minimum 10 points, capture bankfull and thalweg
5. Update `crossSection[]` array in firmware
6. Verify `computeWettedArea()` on DAQ Trends page

**Example (Imbang River):**
```cpp
XSPoint crossSection[] = {
  {0, 0},      // Left bank (water edge)
  {100, 500},
  {200, 1000},
  {300, 1500},
  {400, 2000},
  {500, 2500}, // Thalweg (deepest)
  {600, 3000},
  {500, 3500},
  {400, 4000},
  {300, 4500},
  {200, 5000},
  {100, 5500},
  {0, 6000}    // Right bank
};
```

### 4.4 Discharge Coefficient α (Surface → Mean)

**Standard value:** `ALPHA_COEFF = 0.80` (ISO 748:2021 for natural streams)

**Validation:** Current meter gauging at ≥20 verticals per ISO 748
- If measured `Q_meter` vs computed `Q_radar` shows bias
- Adjust: `ALPHA_COEFF = Q_meter / (β * v_surface * A)`

---

## 5. Daily Operation

### 5.1 Normal Operation Flow
```
1. System boots → BLE advertises "LD2413-Radar"
2. AP starts automatically on first boot
3. After 5 min no WiFi clients → AP shuts down (BLE stays active)
4. User arrives → nRF Connect → Connect BLE → AP restarts
5. User joins WiFi → Dashboard auto-loads (captive portal)
6. Data logs continuously to SD @ 1 Hz (5 Hz during events)
7. User downloads CSV or views trends → Leaves
8. 5 min after disconnect → AP shuts down
```

### 5.2 Dashboard Usage

| Page | Purpose | Key Actions |
|------|---------|-------------|
| **Level** | Monitor water stage | Verify vs staff gauge; note anomalies |
| **Velocity** | Check surface velocity | Watch spectrum for interference (peaks at 50/60Hz harmonics) |
| **DAQ Trends** | Discharge trends | Download CSV for offline analysis; check spectrum validity % |
| **Calibration** | Update sensor height | Only when physically remounted |

### 5.3 Field Visit Checklist (Weekly)

- [ ] Visual: Enclosure intact, cables secure, no water ingress
- [ ] Visual: Sensors clean (no spider webs, bird droppings, algae)
- [ ] Visual: Solar panel clean, oriented to sun
- [ ] Electrical: Battery voltage >3.0V per cell (LiFePO4)
- [ ] Data: Download CSV, verify no gaps >5 min
- [ ] Level: Compare dashboard vs staff gauge (record difference)
- [ ] Velocity: Visual flow check (debris movement matches m/s)
- [ ] Spectrum: Check `spectrum_validity_pct` > 80% on DAQ page
- [ ] Battery/Solar: Confirm voltages reasonable on dashboard
- [ ] Log: Note observations in field notebook

---

## 6. Data Retrieval

### 6.1 Via Web Dashboard (Preferred)
1. BLE wake → Join WiFi → `http://radardaq.local`
2. **DAQ Trends** page → **Download CSV Log**
3. File: `river_log_YYYYMMDD.csv` (browser names it)

### 6.2 Via MicroSD Card (Backup)
1. Power off system
2. Remove MicroSD card
3. Insert into laptop → Open `/river_log.csv`
4. Reinsert card, power on

### 6.3 CSV Format
```csv
timestamp_ms,level_mm,velocity_ms,discharge_m3s,battery_v,solar_v,spectrum_validity_pct
1704067200123,1234.5,0.847,0.0234,7.12,0.00,98.5
1704067201123,1234.2,0.851,0.0235,7.11,5.23,97.2
```

**Columns:**
- `timestamp_ms`: Unix epoch milliseconds (UTC, from `millis()`)
- `level_mm`: Water level above riverbed (mm)
- `velocity_ms`: Surface velocity (m/s)
- `discharge_m3s`: Computed discharge (m³/s)
- `battery_v`: Battery voltage (V) via divider on GPIO3
- `solar_v`: Solar panel voltage (V) via divider on GPIO5
- `spectrum_validity_pct`: % of FFT frames with valid peak (Obj 3b)

### 6.4 Post-Processing (Python Example)
```python
import pandas as pd

df = pd.read_csv('river_log.csv')
df['datetime'] = pd.to_datetime(df['timestamp_ms'], unit='ms')
df.set_index('datetime', inplace=True)

# Resample to 15-min averages
df_15m = df.resample('15min').mean()

# Plot
df_15m[['level_mm', 'velocity_ms', 'discharge_m3s']].plot(subplots=True)

# Check spectrum validity
print(f"Mean spectrum validity: {df['spectrum_validity_pct'].mean():.1f}%")
```

---

## 7. Maintenance Schedule

| Interval | Task | Details |
|----------|------|---------|
| **Weekly** | Field visit | Visual inspection, staff gauge comparison, CSV download |
| **Monthly** | Sensor cleaning | Lens wipe (HLK-LD2413), CDM324 horn clean, check alignment |
| **Monthly** | Battery check | Voltage, capacity test, solar output verification |
| **Quarterly** | Full calibration | Zero-reference, float runs (β), cross-section survey (A(h)) |
| **Quarterly** | Firmware check | GitHub for updates, recompile if config changed |
| **After Flood** | Post-event inspection | Debris removal, realignment, recalibration if shifted |
| **Annually** | Component replacement | SD card (wear), battery (if >80% cycles), conformal coat touch-up |

### 7.1 Sensor Cleaning Procedure

**HLK-LD2413 (Radome):**
1. Power off
2. Soft brush → remove loose debris
3. Isopropyl alcohol (99%) on lint-free cloth → gentle circular wipe
4. Dry with clean cloth → verify no streaks
5. Power on → check Level page for noise increase

**CDM324 (Horn):**
1. Power off
2. Compressed air → blow out dust/insects
3. If needed: IPA swab inside horn (gentle!)
4. Verify 45° angle unchanged

---

## 8. Troubleshooting

### 8.1 Quick Diagnosis Matrix

| Symptom | Likely Cause | Check |
|---------|--------------|-------|
| No BLE advertising | Power / MCU fault | Battery voltage, Serial Monitor boot log |
| AP won't start | BLE not connected / timeout | nRF Connect → connect, wait 10s |
| "No data from sensor" (Serial) | HLK-LD2413 wiring | 3.3V/GND, GPIO6←OT1, GPIO7→RX, baud 115200 |
| Level = 0 or -- | Not calibrated | Calibration page → enter sensorHeightMm |
| Velocity = 0 | CDM324 / AFE / ADC | ADC1_CH3 (GPIO4) wiring, AFE power, ADC config |
| Velocity noisy | EMI / grounding | Shielded cables, star ground, ferrite on USB |
| SD write fail | Card / wiring / format | FAT32, ≤32GB, GPIO10-13, card detect |
| mDNS not resolve | Client DNS / firewall | Try `http://192.168.4.1` directly |
| Captive portal fail | Android/iOS detection | Manual browser to `http://radardaq.local` |
| Battery/Solar = 0 | Divider wiring / ADC | Check GPIO3/GPIO5 voltage with multimeter |
| Spectrum validity 0% | No flow / noise | Check CDM324 AFE gain, MIN_PEAK_MAG_DB threshold |

### 8.2 Serial Monitor Commands (Debug)

Open Serial Monitor (115200), type:
```
h        # Help
v        # Firmware version
s        # Statistics (frames, errors)
w        # WiFi status (clients, IP)
r        # Toggle raw hex dump
l <mm>   # Set sensor height manually
```

### 8.3 Common Issues & Fixes

#### HLK-LD2413 Returns 0 mm
- **Cause:** No target in range, or sensor not calibrated
- **Fix:** Clear view to water, check `min_distance`/`max_distance` config (cmd `n`/`x`)

#### Velocity Spectrum Shows 50/60 Hz Peaks
- **Cause:** Mains coupling (switching PSU, poor grounding)
- **Fix:** Battery power only, ferrite cores, separate analog/digital ground

#### AP Disconnects Immediately
- **Cause:** ESP32-S3 WiFi power save conflict
- **Fix:** `WiFi.setSleep(false)` in setup (already in firmware)

#### SD Card Corruption
- **Cause:** Power loss during write
- **Fix:** Add supercapacitor (1F, 5.5V) on 3.3V rail for graceful shutdown

#### BLE Won't Connect (iOS)
- **Cause:** iOS caches BLE state
- **Fix:** Forget device in Settings → Bluetooth, restart nRF Connect

#### Battery/Solar Reading Incorrect
- **Cause:** Wrong divider resistors, ADC calibration failed
- **Fix:** Verify 100k/47k resistors, check Serial for "ADC calibration enabled"

---

## 9. Firmware Updates

### 9.1 OTA Update (Future)
- Not implemented in v1.0 (requires partition scheme change)
- Planned for v2.0 with `ESPAsyncWebServer` OTA handler

### 9.2 Serial Upload (Current)
```bash
# Arduino IDE
1. Connect ESP32-S3 via USB-C
2. Tools → Port → Select COM port
3. Sketch → Upload (Ctrl+U)

# PlatformIO
pio run -t upload

# ESP-IDF (if migrated)
idf.py flash monitor
```

### 9.3 Configuration Changes Requiring Reflash
- `sensorHeightMm` → **No** (saved to Preferences flash, survives reflash)
- `BETA_COEFF`, `ALPHA_COEFF` → **Yes** (compile-time constants)
- `crossSection[]` array → **Yes**
- `INCIDENCE_ANGLE_DEG` → **Yes** (affects VEL_SCALE)
- `MIN_PEAK_MAG_DB`, `MIN_PEAK_FREQ_HZ`, `MAX_PEAK_FREQ_HZ` → **Yes**
- `LOG_INTERVAL_BASE_MS`, `LOG_INTERVAL_FAST_MS` → **Yes**
- `LEVEL_CHANGE_THRESHOLD_MM`, `VEL_CHANGE_THRESHOLD_MS` → **Yes**
- `AP_TIMEOUT_MS` → **Yes**
- WiFi credentials → N/A (open AP)

### 9.4 Version Control
- Firmware in Git: `https://github.com/jjteds8/RaGaSa-Radar-River-Monitoring-Station`
- Tag releases: `v1.0`, `v1.1`, etc.
- Changelog in `CHANGELOG.md` (to be created)

---

## 10. Spare Parts & Consumables

| Item | Qty (Spares) | Reorder Interval | Notes |
|------|--------------|------------------|-------|
| HLK-LD2413 | 1 | 2 years | Sensitive to static — ESD bag |
| CDM324 | 1 | 2 years | Keep in anti-static foam |
| ESP32-S3 DevKit | 1 | 3 years | |
| MicroSD (32GB) | 3 | 6 months | Industrial grade (SLC) preferred |
| LiFePO4 6Ah | 1 | 2 years | Check capacity annually |
| Solar Panel 10W | 1 | 5 years | Clean quarterly |
| M12/M16 Cable Glands | 5 each | As needed | IP68, nylon |
| Conformal Coat | 1 can | Annual | MG Chemicals 422C |
| Silica Gel Packs | 10 | 6 months | Replace when saturated |
| 100kΩ / 47kΩ Resistors | 10 each | As needed | 0.1% for voltage dividers |

---

## Appendix: Technical Specifications

### A.1 HLK-LD2413 Protocol (Data Frame)
```
Header:  F4 F3 F2 F1 (4 bytes)
Length:  2 bytes little-endian (0x0400 = 4 bytes payload)
Payload: 4 bytes float32 distance in mm (IEEE 754)
Footer:  F8 F7 F6 F5 (4 bytes)
```
- Baud: 115200, 8N1
- Report period: 160 ms default (configurable 50–1000 ms)

### A.2 CDM324 Specifications
| Parameter | Value |
|-----------|-------|
| Frequency | 24.125 GHz |
| Bandwidth | 250 MHz |
| Power | +10 dBm EIRP |
| IF Output | 10–100 mVpp (open drain) |
| Supply | 3.3–5V, 30 mA |
| Beam Width | 12° × 12° (H×V) |

### A.3 ADC Continuous Mode Configuration
```cpp
Sample Rate:     16384 Hz
Bits/Sample:     12-bit (ADC_BITWIDTH_12)
Channels:        3 (CDM324 CH3, Battery CH2, Solar CH4)
DMA Buffers:     2 × 128 samples × 3 ch × 2 bytes = 1536 bytes
FFT Size:        128 points (reduced for no-PSRAM)
Freq Resolution: 128 Hz/bin (16384/128)
Nyquist:         8192 Hz
Window:          Hann
```

### A.4 Velocity Calculation
```
fc = peakBin × 128 Hz
vs = fc × VEL_SCALE
VEL_SCALE = c / (2 × f0 × sin45°) = 299792458 / (2 × 24.125e9 × 0.7071) = 0.00875 m/s/Hz
```

### A.5 Spectrum Validity (Obj 3b)
```
Valid if ALL of:
  peakMagnitude > -60 dB
  peakFrequency > 10 Hz
  peakFrequency < 4000 Hz

spectrum_validity_pct = (validFrames / totalFrames) × 100
```

### A.6 Battery/Solar Monitoring (Obj 3c)
```
Divider: R1=100k, R2=47k → ratio = 3.128
ADC: ESP32-S3 ADC1, 12-bit, 11dB attenuation (0-3.3V)
GPIO3 = ADC1_CH2 (Battery)
GPIO5 = ADC1_CH4 (Solar)
Calibration: ESP-IDF 5.x curve fitting scheme
Max measured: 8.4V → 2.68V at ADC
```

### A.7 Hybrid Logging Intervals
```
Base interval:     1000 ms (1 Hz)
Fast interval:     200 ms (5 Hz)
Level threshold:   50 mm/s rate of change
Velocity threshold: 0.15 m/s rate of change
Check period:      1 second
```

### A.8 Memory Map (ESP32-S3 Super Mini N16R0)
| Region | Size | Usage |
|--------|------|-------|
| Flash | 16 MB | Firmware (~1.2 MB), Preferences, OTA (future) |
| PSRAM | **None** | N/A — all buffers in SRAM |
| SRAM | 512 KB | FreeRTOS tasks, ISR, stack, FFT buffers |
| RTC | 8 KB | Boot count, deep sleep config (future) |

### A.9 Pin Assignments (ESP32-S3 Super Mini / DevKitC-1)
```
GPIO  0:  Boot button (strapping)
GPIO  1:  USB-CDC TX
GPIO  2:  USB-CDC RX
GPIO  3:  Battery Monitor (ADC1_CH2) ← 100k/47k divider
GPIO  4:  CDM324 IF → ADC1_CH3 (ADC Continuous)
GPIO  5:  Solar Monitor (ADC1_CH4) ← 100k/47k divider
GPIO  6:  HLK-LD2413 OT1 → UART1 RX
GPIO  7:  HLK-LD2413 RX  → UART1 TX
GPIO  8:  (Free)
GPIO  9:  (Free)
GPIO 10:  SD_CS
GPIO 11:  SD_MOSI
GPIO 12:  SD_SCK
GPIO 13:  SD_MISO
GPIO 14-21: Free (future expansion)
GPIO 33-47: Free (ADC2, touch, etc.)
```

---

## Revision History

| Rev | Date | Author | Changes |
|-----|------|--------|---------|
| 1.0 | 2025-11-28 | [Author] | Initial release |
| 1.1 | 2025-11-29 | [Author] | Added Obj 3b/3c, hybrid logging, voltage dividers, ADC Continuous Mode |

---

**End of Manual**

> **Emergency Contact:** [Your Name] — [Phone] — [Email]  
> **Institution:** Technological University of the Philippines - Visayas  
> **River:** Imbang River, Brgy. San Fernando, Talisay City