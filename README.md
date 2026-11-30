# RAGASA Station

**Radar-Assisted Gauging and Analysis of Streamflow** — A combined ESP32-S3 firmware for non-contact river discharge measurement using Doppler radar (surface velocity) + FMCW radar (water level) with SD logging, RTC timestamps, and a headless web dashboard.

---

## Quick Start

| Item | Value |
|------|-------|
| **MCU** | ESP32-S3 (8 MB or 16 MB flash) |
| **Core** | Arduino ESP32 Core **3.0.0+** |
| **Board** | ESP32S3 Dev Module (or SuperMini) |
| **USB CDC** | **Enabled** |
| **Partition** | Default 4MB with SPIFFS (or No OTA) |
| **Libraries** | `RTClib` (Adafruit) — install via Library Manager |
| **Build** | Arduino IDE 2.x / VS Code + PlatformIO |

```bash
# Clone & open
cd RAGASA_Station
# Open RAGASA_Station.ino in Arduino IDE
# Select board/port → Upload (Ctrl+U)
# Serial Monitor @ 115200 baud
# Connect to WiFi "RAGASA-Station" (pass: ragasa2024)
# Browse http://192.168.4.1  or  http://ragasa.local
```

---

## Hardware

| Sensor | Role | Interface | Pins |
|--------|------|-----------|------|
| **HLK-LD2413** | Water level (distance to surface) | UART1 @ 115200 | RX←OT1(GPIO18), TX→RX(GPIO17) |
| **CDM324** | Surface velocity (Doppler IF) | ADC1_CH0 (amplified) | GPIO4 |
| **DS3231** | Battery-backed RTC | I²C | SDA=GPIO21, SCL=GPIO22 |
| **MicroSD** | Daily CSV log (circular) | SPI | CS=5, MOSI=23, MISO=19, SCK=14 |
| **Battery** | 2S2P 32650 LiFePO₄ | ADC1_CH1 (divider) | GPIO1 |

> **Pin fix:** SD SCK uses **GPIO14** (not GPIO18) to avoid conflict with LD2413 RX.

### Power System
```
20W 18V Solar → MPPT → 2S2P 32650 LiFePO₄ (6.4V) → LT1963 3.3V LDO → ESP32 + Sensors
```
- Battery divider: 100k/10k (11:1 ratio) → `BATT_DIVIDER_RATIO = 11.0f`
- Expected runtime: **30–40 days without sun** (10–12 Ah pack, ~2 W draw)

---

## Measurement Principle (RAGASA Eqs 1–5)

1. **Velocity:** `v = f_c / K`  where `K ≈ 113.7 Hz per m/s` at 45° incidence
2. **Stage:** `h = H_datum − distance`  (from LD2413)
3. **Area:** `A = Σ max(0, h − z_i) · Δy`  (bed survey stations `z_i`, spacing `Δy`)
4. **Discharge:** `Q = α · β · v · A`  (α ≈ 0.8 velocity coeff, β ≈ 1.0 footprint factor)
5. **Quality:** MAD outlier flag on velocity (median absolute deviation, threshold 3.5)

**Pipeline runs every 10 s** (configurable). Data logged to SD as daily `log_YYYYMMDD.csv` and served via web API.

---

## Web Dashboard (Offline-First AP Mode)

| Tab | Features |
|-----|----------|
| **Live** | Real-time Doppler scope (IF signal), FFT spectrum, discharge/velocity/stage/area gauges, quality flags |
| **History** | Last 200 measurements table; download CSV (device stream) or XLSX (browser-built, RAM log) |
| **Calibration** | Edit `H_datum`, bed elevations `z[i]`, `Δy`, α, β → **persisted to NVS** (survives reboot) |
| **System** | Sensor health, heap/uptime, battery voltage, time sync (Unix epoch → DS3231 + NVS) |

**Flags:** `OK` • `L` (low velocity) • `N` (noisy spectrum) • `D` (no distance) • `M` (MAD outlier)

---

## Firmware Configuration

Edit the `#define` section in `RAGASA_Station.ino` before flashing:

```cpp
// Hardware toggles
#define USE_DS3231        1    // 0 = no RTC
#define USE_SD_CARD       1    // 0 = no SD
#define USE_BATTERY_ADC   1    // 0 = no battery monitor

// Bed survey (MUST measure at your site!)
#define BED_STATIONS 5
float bed_z[BED_STATIONS] = {2.0f, 1.0f, 0.5f, 0.8f, 1.5f}; // meters, site datum
float BED_DY = 1.0f;         // station spacing (m)
float H_datum = 3.0f;        // antenna height above datum (m)

// Pipeline coefficients (editable in Calibration tab, saved to NVS)
float ALPHA_COEFF = 0.80f;
float BETA_COEFF  = 1.0f;

// Timing
#define MEASUREMENT_INTERVAL_MS  10000  // 10 s
#define DOPPLER_N                4096   // FFT size (4096 @ 8 kHz = 1.95 Hz bins)
```

---

## Data Access

| Method | URL / Path | Notes |
|--------|------------|-------|
| **Web UI CSV** | `http://192.168.4.1/log.csv` | Streams SD file (or RAM log if no SD) |
| **Web UI XLSX** | History tab → "Download XLSX" | Built in-browser via embedded `xlsx_writer.js` |
| **SD Card** | `/log_YYYYMMDD.csv` | Daily rotation, FAT32, survives power loss |
| **JSON API** | `/api/status` | Full sensor state + latest result + calibration |
| **Spectrum** | `/api/spectrum` | FFT bins + metadata (500 ms poll) |
| **Scope** | `/api/samples` | Raw ADC ring buffer slice (500 ms poll) |
| **Serial** | 115200 baud | Live pipeline output + 30 s summaries |

---

## Build & Resource Profile

| Metric | Value |
|--------|-------|
| **Flash** | 1,107,713 bytes (84% of 1.31 MB) |
| **RAM** | 168,840 bytes (51% of 320 KB) |
| **Ring Buffer** | 16,384 × uint16_t = 32 KB (internal SRAM, deterministic ISR) |
| **PSRAM** | **Not required** — only helps for OTA dual partitions, PSRAM-backed log buffering, or larger FFT |

> N16R8 (8 MB PSRAM) is **not needed**. Current headroom is ample for month-long deployment.

---

## Deployment Checklist

- [ ] Bed survey measured & entered (`H_datum`, `bed_z[]`, `BED_DY`)
- [ ] Sensors wired per diagram (verify SD SCK = GPIO14)
- [ ] Battery pack connected → LT1963 → 3.3V verified
- [ ] Solar → MPPT → battery charging confirmed
- [ ] MicroSD inserted (FAT32, ≤ 32 GB)
- [ ] Firmware flashed, Serial boot log shows all sensors `OK`
- [ ] WiFi AP "RAGASA-Station" visible, web UI loads
- [ ] Calibration tab → Save Calibration (persists to NVS)
- [ ] Time set via System tab (Unix epoch) → DS3231 updated
- [ ] Live tab shows plausible stage/velocity/discharge
- [ ] Enclosure sealed (IP66), desiccant installed, cables strain-relieved

---

## Maintenance

| Interval | Tasks |
|----------|-------|
| **Monthly** | Download data, check battery > 6.0 V, clean sensor faces, verify aim, check solar/MPPT |
| **Quarterly** | Re-verify bed survey (scour/deposition), check LT1963 temperature |
| **Annually** | Replace desiccant, inspect BMS, full calibration vs staff gauge & float test |

**Battery health:** > 7.0 V full • 6.4–7.0 V normal • 6.0–6.4 V low • < 6.0 V critical

---

## Project Structure

```
RAGASA_Station/
├── RAGASA_Station.ino      # Main firmware (compiles clean, 84% flash / 51% RAM)
├── xlsx_writer.h           # Embedded in-browser XLSX writer (PROGMEM, 7.9 KB)
├── DEPLOYMENT_GUIDE.md     # Full hardware, installation, operation, maintenance guide
└── README.md               # This file
```

---

## License & Attribution

- Firmware: MIT-style — free for research, education, and field deployment
- `xlsx_writer.js`: Dependency-free OOXML writer, embedded via PROGMEM
- Based on "Radar-Assisted Gauging and Analysis of Streamflow" (thesis Eqs 1–5)
- Sensor datasheets: HLK-LD2413 User Manual V1.0, CDM324 datasheet

---

## Support

For issues, consult:
1. `DEPLOYMENT_GUIDE.md` — Troubleshooting table (§6.2)
2. Serial Monitor @ 115200 — Live logs, heap, pipeline timing
3. System tab — Sensor status, free heap, uptime, battery
4. Thesis reference: "Radar-Assisted Gauging and Analysis of Streamflow"