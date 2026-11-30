# RAGASA Station — Deployment, Setup, Operation & Maintenance Guide

> **Radar-Assisted Gauging and Analysis of Streamflow**  
> Firmware version: 1.0 | Hardware: ESP32-S3 + HLK-LD2413 + CDM324 + DS3231 + MicroSD  
> Power: 2S2P 32650 LiFePO₄ (6.4 V nominal) + LT1963 LDO → 3.3 V + 20 W 18 V solar + MPPT

---

## 1. System Overview

| Component | Role |
|-----------|------|
| **ESP32-S3** | Dual-core MCU: Core 0 runs 8 kHz ADC timer ISR → Doppler ring buffer; Core 1 runs WebServer, pipeline, logging |
| **HLK-LD2413** | 24 GHz FMCW radar → water level (distance to surface) via UART1 @ 115200 |
| **CDM324** | 24 GHz CW Doppler radar → surface velocity via amplified IF into ADC1_CH0 (GPIO4) |
| **DS3231** | Battery-backed I²C RTC → absolute timestamps (survives power loss) |
| **MicroSD** | SPI circular log → CSV per day (survives reboot, power loss) |
| **LiFePO₄ 2S2P + LT1963** | 6.4 V pack → 3.3 V regulated; BMS protects cells; MPPT charges from 20 W panel |
| **Web UI (AP mode)** | Live scope, FFT, discharge gauges, calibration, CSV/XLSX download — works on phone/tablet offline |

**Measurement principle (RAGASA Eqs 1–5):**
1. Doppler centroid frequency `f_c` → surface velocity `v = f_c / K` (K ≈ 113.7 Hz per m/s at 45°)
2. Water level `h = H_datum − distance` (LD2413)
3. Wetted area `A = Σ max(0, h − z_i) · Δy` (bed survey stations `z_i`)
4. Discharge `Q = α · β · v · A` (α = velocity coefficient ≈ 0.8; β = footprint factor ≈ 1.0)
5. MAD outlier flag on velocity (median absolute deviation, threshold 3.5)

---

## 2. Hardware Assembly

### 2.1 Wiring Diagram

```
                    ┌─────────────────────────────────────┐
                    │           ESP32-S3                  │
                    │  ┌─────────────┐  ┌─────────────┐   │
                    │  │   Core 0    │  │   Core 1    │   │
                    │  │  ADC Timer  │  │  WebServer  │   │
                    │  └──────┬──────┘  └──────┬──────┘   │
                    └─────────┼────────────────┼──────────┘
                              │                │
              ADC1_CH0 (GPIO4)◄──┐            │
                              │  │            │
                    ┌─────────┘  │            │
                    │  CDM324    │            │
                    │  Amplifier │            │
                    │  IF Out    │            │
                    └────────────┘            │
                                              │
                    ┌─────────────────────────┘
                    │
          UART1 RX (GPIO18) ◄── OT1 (TX)
          UART1 TX (GPIO17) ──► RX
                    ┌─────────────────────┐
                    │    HLK-LD2413       │
                    │  3.3V  GND  OT1  RX │
                    └─────────────────────┘
                                              │
                    ┌─────────────────────────┘
                    │
          I2C SDA (GPIO21) ┌──┐
          I2C SCL (GPIO22) └──┘
                    ┌─────────────────────┐
                    │      DS3231         │
                    │  VCC GND SDA SCL    │
                    └─────────────────────┘
                                              │
                    ┌─────────────────────────┘
                    │
          SPI CS  (GPIO5)   ┌──┐
          SPI MOSI(GPIO23)  ├──┤
          SPI MISO(GPIO19)  │  │
          SPI SCK (GPIO14)  └──┘
                    ┌─────────────────────┐
                    │    MicroSD Card     │
                    │  CS MOSI MISO SCK   │
                    └─────────────────────┘
                                              │
                    ┌─────────────────────────┘
                    │
          ADC1_CH1 (GPIO1) ◄── Battery divider
                    ┌─────────────────────┐
                    │  2S2P 32650 Pack    │
                    │  + LT1963 3.3V      │
                    │  + 20W 18V Panel    │
                    │  + MPPT + BMS       │
                    └─────────────────────┘
```

### 2.2 Pin Assignments (Configurable in Firmware `#define` Section)

| Function | Pin | Notes |
|----------|-----|-------|
| LD2413 UART RX (ESP32 ← sensor TX/OT1) | GPIO18 | |
| LD2413 UART TX (ESP32 → sensor RX) | GPIO17 | |
| CDM324 IF Amplifier Output | GPIO4 (ADC1_CH0) | **ADC1 only!** |
| Battery Voltage Divider | GPIO1 (ADC1_CH1) | Divider ratio ~11:1 for 2S LiFePO₄ |
| DS3231 SDA | GPIO21 | 4.7 kΩ pull-ups to 3.3V |
| DS3231 SCL | GPIO22 | 4.7 kΩ pull-ups to 3.3V |
| SD Card CS | GPIO5 | SPI mode |
| SD Card MOSI | GPIO23 | |
| SD Card MISO | GPIO19 | |
| SD Card SCK | GPIO14 | Must **not** be GPIO18 (that's LD2413 RX) |

> ℹ️ **Pin conflict resolved:** earlier firmware drafts put SD SCK on GPIO18, which collided with
> LD2413 RX. The current firmware uses **GPIO14 for SD SCK** so both peripherals work simultaneously.

### 2.3 Power System

```
Solar Panel (20W, 18V)
        │
        ▼
   ┌─────────┐
   │  MPPT   │──► 2S2P 32650 LiFePO₄ (6.4V nominal, 7.2V max)
   │ Charge  │     │
   │Controller│    │  (BMS: overcharge/overdischarge/short-circuit/balance)
   └────┬────┘     │
        │          │
        ▼          │
   ┌─────────┐     │
   │ LT1963  │─────┘  (3.3V LDO, 1.5A max, low quiescent)
   │ 3.3V    │
   └────┬────┘
        │
        ▼
   ESP32-S3 + Sensors + SD + RTC
```

- **Battery monitor divider:** R1 = 100 kΩ (top), R2 = 10 kΩ (bottom) → ratio 11:1
  - Pack max 7.2 V → ADC sees 0.65 V (well within 3.3 V range)
  - Firmware `#define BATT_DIVIDER_RATIO 11.0f`
- **LT1963:** Enable pin tied high; 10 μF ceramic on input & output; thermal pad to copper pour
- **MPPT:** Size for ~1.2 A charge current (20 W panel @ 18 V → ~1.1 A @ 6.4 V)

---

## 3. Firmware Deployment

### 3.1 Requirements

- Arduino IDE 2.x or VS Code + PlatformIO
- ESP32 Arduino Core **3.0.0+** (Tools → Board → Boards Manager → `esp32` by Espressif)
- Board: **ESP32S3 Dev Module** (or ESP32S3 SuperMini)
- USB CDC On Boot: **Enabled**
- Flash: 8 MB or 16 MB, Partition: **Default 4MB with spiffs** or **No OTA**
- **Libraries** (Library Manager): **RTClib** by Adafruit (DS3231 driver). The sketch folder must
  also contain `xlsx_writer.h` (already included — it is the embedded in-browser XLSX writer;
  regenerate it with `python make_header.py` only if you edit `xlsx_writer.js`).

### 3.2 Configuration (Edit Before Flash)

Open `RAGASA_Station.ino` and modify the **CONFIGURATION** section:

```cpp
// Hardware toggles
#define USE_DS3231        1    // Set 0 if no RTC
#define USE_SD_CARD       1    // Set 0 if no SD card
#define USE_BATTERY_ADC   1    // Set 0 if no battery monitor

// Bed survey (REQUIRED - measure at your site!)
#ifndef BED_STATIONS
#define BED_STATIONS 5
#endif
// Default bed elevations (meters, site datum) - OVERRIDE IN CALIBRATION UI
float bed_z[BED_STATIONS] = {2.0f, 1.0f, 0.5f, 0.8f, 1.5f};

// Bed station spacing (meters) - also editable in the Calibration tab
float BED_DY = 1.0f;

// H_datum: radar reference elevation (meters, site datum)
// Stage h = H_datum - distance. Set during installation.
float H_datum = 3.0f;

// Pipeline coefficients - editable in the Calibration tab, persisted to NVS
float ALPHA_COEFF = 0.80f;
float BETA_COEFF  = 1.0f;
```

**Critical:** Measure and enter your actual bed survey elevations (`bed_z`) and station spacing (`BED_DY`) before deployment. These define the cross-section geometry for wetted area calculation.

### 3.3 Flash Procedure

1. Connect ESP32-S3 via USB
2. Select board: **ESP32S3 Dev Module**
3. Port: COMx (or /dev/ttyUSBx)
4. Open `RAGASA_Station.ino`
5. Click **Upload** (Ctrl+U)
6. Open Serial Monitor @ 115200 baud
7. Observe boot log:
   ```
   === RAGASA Station Boot ===
   AP "RAGASA-Station" IP 192.168.4.1
   mDNS: http://ragasa.local
   Detecting LD2413...
   LD2413: FOUND (47 good frames)
   Detecting CDM324 (Doppler)...
   CDM324: mean=2048 counts (1.65V) Vpp=0.850V -> OK
   DS3231: OK, time=2025-01-15T10:30:00Z
   SD card: OK, type=1, size=15.2 MB
   Battery: 6.85V
   Calibration loaded from NVS
   Web server started
   === Setup Complete ===
   Free heap: 287432 bytes
   ```

---

## 4. Field Installation

### 4.1 Site Preparation

1. **Mounting structure:** Rigid pole or bridge mount, vibration-free, above maximum flood level
2. **Sensor orientation:**
   - **LD2413:** Pointed vertically downward at water surface, clear view (no vegetation, debris, ice)
   - **CDM324:** Pointed at ~45° upstream, illuminating a patch of rough water surface (ripples needed for Doppler return)
3. **Cable routing:** UV-resistant conduit, strain relief, drip loops
4. **Grounding:** All metal parts bonded to earth; surge protection on solar input

### 4.2 Mechanical Installation

| Sensor | Mounting | Key Points |
|--------|----------|------------|
| LD2413 | Vertical, 0.5–1.5 m above max water | Use bubble level; avoid foam/aeration zones |
| CDM324 | 45° from horizontal, upstream | Aim at turbulent reach; avoid smooth laminar flow |
| Antenna separation | ≥ 0.5 m horizontal | Prevent mutual interference |
| Electronics box | IP66+, shaded, ventilated | Desiccant pack inside; cable glands |

### 4.3 Electrical Installation

1. Connect battery pack to LT1963 input (observe polarity!)
2. Connect solar panel to MPPT input
3. Verify 3.3 V at ESP32 3V3 pin before connecting MCU
4. Connect sensors per wiring diagram
5. Insert MicroSD card (FAT32, ≤ 32 GB)
6. Power on — LED on ESP32 should blink; AP appears within 10 s

### 4.4 Initial Calibration (Via Web UI)

1. Connect phone/laptop to WiFi **`RAGASA-Station`** (password: `ragasa2024`)
2. Open browser → `http://192.168.4.1` or `http://ragasa.local`
3. Go to **Calibration** tab
4. Enter:
   - **H_datum**: Elevation of LD2413 antenna phase center (meters, your site datum)
   - **Bed station spacing (dy)**: Horizontal distance between survey points (meters)
   - **Alpha (α)**: Velocity coefficient (0.7–0.9 typical; 0.8 default)
   - **Beta (β)**: Radar footprint factor (1.0 default)
   - **Bed elevations z[i]**: Surveyed bed elevation at each station (meters, same datum as H_datum)
5. Click **Save Calibration** → persists to NVS (survives reboot)
6. Verify on **Live** tab: stage, velocity, discharge update every 10 s

### 4.5 Time Synchronization

**With DS3231 (recommended):** RTC keeps time across power cycles. If time drifts:
1. Go to **System** tab
2. Enter current Unix epoch (seconds since 1970-01-01 UTC) → click **Set Time**
3. Updates both RTC and boot_epoch in NVS

**Without DS3231:** Time is relative to boot. Set `boot_epoch` via **System** tab once at deployment so timestamps are absolute.

---

## 5. Operation

### 5.1 Normal Operation

| Interval | Action |
|----------|--------|
| **10 s** | Full pipeline run: Doppler FFT → velocity → stage → area → discharge → log |
| **30 s** | SD card flush (data safe on power loss) |
| **Continuous** | Web server serves live dashboard; LD2413 UART parsed; ADC ring buffer filled |
| **Daily** | New log file created: `/log_YYYYMMDD.csv` |

### 5.2 Web Dashboard

| Tab | Purpose |
|-----|---------|
| **Live** | Real-time Doppler scope, FFT spectrum, discharge/velocity/stage gauges, flags |
| **History** | Last 200 measurements table; download CSV (1 hr) or XLSX (all RAM log) |
| **Calibration** | View/edit H_datum, bed survey, α, β; save to NVS |
| **System** | Sensor status, heap, uptime, battery voltage, time sync |

**Flags legend:**
- `OK` — All sensors healthy, velocity > 0.15 m/s, margin > 10 dB
- `L` — Low/no velocity (below threshold or no Doppler peak)
- `N` — Noisy spectrum (margin < 10 dB)
- `D` — LD2413 distance missing
- `M` — MAD outlier on velocity (statistical anomaly)
- Combinations: `L|N`, `D|M`, etc.

### 5.3 Data Retrieval

**Option A: Web UI (on-site)**
- Connect to AP → History tab → Download CSV / XLSX
- Works on phone/tablet, no internet needed

**Option B: Device CSV Stream (automated)**
```bash
# From any device on the AP network (serves the SD log file; RAM log if no SD)
curl "http://192.168.4.1/log.csv" > ragasa_log.csv
# Or with mDNS
curl "http://ragasa.local/log.csv" > ragasa_log.csv
```

**Option C: SD Card (post-deployment)**
- Remove SD card → read on laptop
- Files: `log_20250115.csv`, `log_20250116.csv`, ...
- Columns: `timestamp_iso,distance_m,stage_m,velocity_ms,centre_hz,margin_db,area_m2,discharge_m3s,flags,valid`

**Option D: Serial Monitor (debug)**
- Connect USB → 115200 baud
- Live output every 10 s + 30 s summary

---

## 6. Maintenance Schedule

| Frequency | Task |
|-----------|------|
| **Monthly (site visit)** | Download data via web UI or SD card; verify timestamps; check battery voltage > 6.0 V |
| **Monthly** | Clean sensor faces (spider webs, algae, sediment splash); verify aim |
| **Monthly** | Check solar panel clean, MPPT LEDs show charging; verify no water ingress |
| **Quarterly** | Verify bed survey hasn't shifted (scour/deposition); re-measure if needed |
| **Quarterly** | Check LT1963 temperature (should be warm, not hot); verify 3.3 V output |
| **Annually** | Replace desiccant in electronics box; inspect BMS balance leads |
| **Annually** | Full calibration check: compare radar stage with staff gauge; verify velocity with float test |

### 6.1 Battery Health

| Voltage (2S LiFePO₄) | State |
|----------------------|-------|
| > 7.0 V | Full |
| 6.4–7.0 V | Normal operating range |
| 6.0–6.4 V | Low — check solar/MPPT |
| < 6.0 V | Critical — BMS may disconnect; investigate immediately |

**Expected runtime:** 2S2P 32650 ≈ 10–12 Ah @ 6.4 V = 64–77 Wh. System draws ~150 mA @ 3.3 V (0.5 W) + sensors ~1 W total. With 80% LDO efficiency: ~2 W from pack. **Theoretical: 30–40 days without sun.** 20 W panel provides ~1.1 A charge → replenishes 24h consumption in ~2h full sun.

### 6.2 Troubleshooting

| Symptom | Likely Cause | Fix |
|---------|--------------|-----|
| AP not visible | ESP32 not powered / crashed | Check 3.3 V, press EN button, check Serial for panic |
| LD2413 "NOT FOUND" | Wiring / power | Check 3.3V/GND, OT1→GPIO18, RX→GPIO17, baud 115200 |
| CDM324 "NO SIGNAL" | Amplifier / aim | Check amp power, bias (2.0–2.7 V), IF output on scope, radar aim |
| Velocity always 0 | Smooth water / no ripple | CDM324 needs surface roughness; move to turbulent reach |
| Stage negative / wrong | H_datum wrong | Re-measure antenna height above datum; update in Calibration |
| SD card "FAILED" | Wiring / format | Check SPI pins, CS, format FAT32, try another card |
| RTC time wrong | Lost power / not set | Set time via System tab; check DS3231 coin cell (CR2032) |
| Battery voltage low | Solar insufficient / MPPT fault | Clean panel, check MPPT LED codes, verify charge current |
| Web UI slow / disconnect | Heap low / WiFi interference | Check Serial for "Free heap", reboot, reduce AP clients |

---

## 7. Firmware Customization

### 7.1 Changing Measurement Interval

```cpp
#define MEASUREMENT_INTERVAL_MS  10000  // 10 s default
// Change to 5000 (5 s), 30000 (30 s), 60000 (60 s)
```

### 7.2 Changing FFT Size (Velocity Resolution vs Latency)

```cpp
#define DOPPLER_N 4096   // 4096 @ 8 kHz = 512 ms window, 1.95 Hz bins
// 2048 = 256 ms, 3.9 Hz bins (faster, coarser)
// 8192 = 1.024 s, 0.98 Hz bins (slower, finer)
```

### 7.3 Adding More Bed Stations

```cpp
#ifndef BED_STATIONS
#define BED_STATIONS 10   // Increase array size
#endif
// Update bed_z[] default values accordingly
```

### 7.4 Enabling Deep Sleep Between Measurements

For ultra-low power (not default — WebServer needs WiFi awake):

```cpp
// In loop(), after runPipeline():
esp_sleep_enable_timer_wakeup(MEASUREMENT_INTERVAL_MS * 1000);
esp_deep_sleep_start();
// Requires: WiFi.softAPdisconnect(true); server.stop(); before sleep
// Wake re-runs setup() — must re-initialize sensors, server, etc.
```

---

## 8. Data Format Reference

### 8.1 CSV Columns (`log_YYYYMMDD.csv`)

| Column | Unit | Description |
|--------|------|-------------|
| timestamp_iso | ISO 8601 UTC | `YYYY-MM-DDTHH:MM:SSZ` |
| distance_m | m | LD2413 distance to water surface |
| stage_m | m | Water level = H_datum − distance |
| velocity_ms | m/s | Surface velocity from Doppler centroid |
| centre_hz | Hz | Doppler centroid frequency |
| margin_db | dB | Spectral peak margin (peak vs median) |
| area_m2 | m² | Wetted cross-sectional area |
| discharge_m3s | m³/s | Q = α × β × v × A |
| flags | — | `OK`, `L`, `N`, `D`, `M` or combinations |
| valid | 0/1 | All sensors OK and velocity valid |

### 8.2 JSON API (`/api/status`)

```json
{
  "timestamp": "2025-01-15T10:30:00Z",
  "uptime_s": 3600,
  "free_heap": 280123,
  "min_free_heap": 275000,
  "pipeline_runs": 360,
  "pipeline_errors": 0,
  "ld2413": {"present": true, "last_distance_m": 1.234, "last_update_ms_ago": 160, "good_frames": 22500, "bad_frames": 3},
  "doppler": {"samples": 28800000, "ring_usage_pct": 100},
  "rtc": {"present": true, "time": "2025-01-15T10:30:00Z"},
  "sd": {"present": true, "size_mb": 15.2, "used_mb": 2.1, "log_file": "/log_20250115.csv"},
  "battery_v": 6.85,
  "result": {"valid": true, "distance_m": 1.234, "stage_m": 1.766, "velocity_ms": 0.842, "centre_hz": 95.8, "margin_db": 18.3, "area_m2": 2.45, "discharge_m3s": 1.654, "flags": "OK"},
  "calibration": {"H_datum": 3.0, "bed_dy": 1.0, "bed_n": 5, "alpha": 0.8, "beta": 1.0, "bed_z": [2.0, 1.0, 0.5, 0.8, 1.5]}
}
```

---

## 9. Safety & Compliance

- **RF Exposure:** CDM324 + LD2413 are low-power 24 GHz radars (< 20 mW EIRP). No special licensing in most jurisdictions (ISM band). Keep antennas > 20 cm from personnel.
- **Electrical:** 3.3 V DC only. No mains voltage. Solar panel ≤ 18 V open-circuit. Use fuses on battery leads.
- **Environmental:** Electronics in IP66 enclosure. Sensors rated for outdoor use. Operating temperature: −20 °C to +60 °C (LiFePO₄: charge 0–45 °C, discharge −20–60 °C).
- **Disposal:** LiFePO₄ cells → battery recycling. PCBs → e-waste.

---

## 10. Appendix: Quick Reference Card

```
┌─────────────────────────────────────────────────────────────┐
│                    RAGASA STATION QUICK REF                 │
├─────────────────────────────────────────────────────────────┤
│ AP SSID:     RAGASA-Station          Pass: ragasa2024      │
│ Web UI:      http://192.168.4.1      or http://ragasa.local│
│ Serial:      115200 baud                                  │
│                                                                        │
│ PIPELINE (every 10 s):                                      │
│   1. Doppler FFT (4096 pts @ 8 kHz) → centroid freq        │
│   2. v = f_c / 113.7  [m/s]                                │
│   3. h = H_datum - distance  [m]                           │
│   4. A = Σ max(0, h - z_i) × Δy  [m²]                      │
│   5. Q = 0.8 × 1.0 × v × A  [m³/s]                         │
│                                                                        │
│ FLAGS:  OK | L(low v) | N(noisy) | D(no dist) | M(MAD out)  │
│                                                                        │
│ CALIBRATION (NVS, survives reboot):                         │
│   H_datum, bed_z[], bed_dy, alpha, beta, boot_epoch        │
│                                                                        │
│ DATA:  /log.csv  (device stream: SD file or RAM log)        │
│        History tab → Download XLSX (built in-browser)       │
│        SD: /log_YYYYMMDD.csv  (daily rotate)                │
│                                                                        │
│ POWER: 2S2P 32650 LiFePO₄ + LT1963 3.3V + 20W MPPT         │
│        Batt > 6.0V OK  |  < 6.0V CHECK SOLAR               │
└─────────────────────────────────────────────────────────────┘
```

---

## 11. Revision History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2025-01-15 | Initial release: combined firmware, web UI, SD logging, NVS calibration, sensor detection, deployment guide |

---

*Generated for RAGASA Station firmware v1.0. For support, consult the thesis "Radar-Assisted Gauging and Analysis of Streamflow" (Eqs 1–5) and sensor datasheets (HLK-LD2413 User Manual V1.0, CDM324 datasheet).*