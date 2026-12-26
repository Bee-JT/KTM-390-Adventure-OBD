# KTM 390 Adventure BLE CAN Telemetry & Diagnostic Tool

An open-source, hardware-first CAN bus telemetry streamer and OBD-II / UDS diagnostic scanner built for the **2021 KTM 390 Adventure (Euro 5 / BS6)** using an **ESP32**, an **8 MHz MCP2515** CAN controller, and an offline-capable **Web Bluetooth Progressive Web App (PWA)**.

**Live Web App:** `https://bee-jt.github.io/KTM-390-Adventure-OBD/` *(open in Chrome on Android and tap **Add to Home screen** for offline use)*

---

## Features

* **20 Hz Listen-Only Ride Dashboard:** Uses exact 11-bit MCP2515 silicon acceptance filtering to decode native broadcast frames while staying strictly passive (zero frames or ACKs transmitted onto the motorcycle bus). Streams 18-byte binary packets over BLE notifications and exports 20 Hz CSV logs.
* **2 Hz Live Tuning Panel (Stationary):** Continuously polls Engine ECU Mode `0x01` fuelling and health parameters (`STFT`, `LTFT`, O2 sensor voltage with min/max tracking, fuel loop status, MAP, ignition advance, engine load, IAT, coolant temperature, and ECU charging voltage) with an automatic 3-second watchdog that returns the CAN controller to Listen-Only mode when stopped.
* **Workshop Diagnostics (Stationary):**
  * **Exhaustive Mode `0x01` PID Discovery:** Walks supported SAE J1979 PID bitmasks (`0x00`–`0xA0`) and cross-checks OBD-II coolant (`0x05`) against broadcast coolant (`0x540`).
  * **Multi-ECU Fault Codes:** Reads Engine OBD-II Stored (`0x03`), Pending (`0x07`), Permanent (`0x0A`), and Freeze Frame (`0x02`) codes with an offline `P`/`U` code dictionary, plus read-only Extended Session (`0x10 03`) UDS `0x19` probing on both Engine (`0x7E0`) and ABS (`0x7E1`).
  * **ECU Identity Discovery:** Reads VIN via Mode `0x09 02` and probes read-only UDS `0x3E` / `0x22 F1xx` identification DIDs.
  * **Unfiltered CAN Snapshot & Baseline Diff:** Captures all active broadcast CAN IDs for 1.5 s in Listen-Only mode and diffs against a baseline stored in browser `localStorage`.
  * **Guarded Engine DTC Clear (Mode `0x04`):** Locked behind a UI confirmation checkbox, an explicit command token, and a live firmware RPM interlock that refuses to clear unless the engine is confirmed at `0 rpm`.
* **Built-In Demo Mode:** Test every gauge, tab, and workshop workflow off the bike directly from the web interface.

---

## Hardware & Wiring

### Components
* **MCU:** ESP32 DevKit (classic ESP32 with BLE)
* **CAN Module:** MCP2515 + TJA1050 (8 MHz crystal)
* **Level Shifting:** `1 kΩ` / `2.2 kΩ` resistive voltage divider on the `SO` (MISO) line (scales 5 V MCP2515 output to ~3.4 V for 3.3 V ESP32 GPIO; SPI clocked at 2 MHz for clean signal edges)
* **Power:** External 5 V USB power bank (motorcycle Pin 4 `+12 V` isolated)

### ESP32 ↔ MCP2515 Pinout

| MCP2515 Pin | ESP32 GPIO | Notes |
|---|---|---|
| `VCC` | `5V` / `VIN` | TJA1050 requires 4.75–5.25 V |
| `GND` | `GND` | Common ground |
| `SCK` | `GPIO 18` | 2 MHz SPI clock |
| `SI` (MOSI) | `GPIO 23` | Direct 3.3 V connection |
| `SO` (MISO) | `GPIO 19` | Through `1 kΩ` (series) / `2.2 kΩ` (to GND) divider |
| `CS` | `GPIO 4` (`D4`) | Chip select |
| `INT` | Unused | Polled continuously in `loop()` |
| **`J1` Jumper** | **Removed (Open)** | Disables onboard `120 Ω` terminator on the already-terminated `60 Ω` motorcycle bus |

### Motorcycle Diagnostic Port (ISO 19689 Euro 5 Red 6-Pin)

| Red Plug Pin | Wire Colour | Signal | Connection |
|---|---|---|---|
| Pin 2 | Green | `CAN_H` | MCP2515 `H` |
| Pin 5 | Yellow | `CAN_L` | MCP2515 `L` |
| Pin 3 | Black / Yellow | `GND` | Common `GND` |
| Pin 4 | White / Red | `+12 V` | **Not connected — isolate / tape off** |

---

## Verified 2021 KTM 390 Adventure CAN Map

Bus specification: **ISO 15765-4 High-Speed CAN, 500 kbps, 11-bit standard identifiers.**

### Decoded Broadcast Signals (Listen-Only)

| CAN ID | Rate | Bytes / Bits | Signal | Formula / Notes |
|---|---|---|---|---|
| `0x120` | 50 Hz | `B0–B1` (uint16 BE) | Engine RPM | `value` (1:1 rpm) |
| `0x120` | 50 Hz | `B2` (uint8) | Throttle Grip (APS) | `B2 × 100 / 254` (%) |
| `0x129` | 50 Hz | `B0` bits `7..4` | Gear Position | `0` = Neutral, `1`–`2` verified (`3`–`6` expected) |
| `0x129` | 50 Hz | `B0` bit `3` (`0x08`) | Clutch Lever Switch | `1` = pulled in, `0` = released |
| `0x290` | 100 Hz | `B0–B1` top 12 bits | Front Brake Pressure | `(B0 << 4) \| (B1 >> 4)` (raw counts, `0`–`4095`) |
| `0x540` | 10 Hz | `B5–B6` (uint16 BE) | Coolant Temperature | `value / 10.0` (°C, verified against OBD-II PID `0x05`) |
| `0x540` | 10 Hz | `B2` bit `6` (`0x40`) | Engine Running Flag | `0x40` = engine off, `0x00` = running |
| `0x128` | 50 Hz | `B2` (uint8) | Throttle / Key State | `0x03` = closed/idle, `0x02` = open, `0x01` = key-off |

### Diagnostic Addressing
* **OBD-II (SAE J1979 Modes `0x01`–`0x0A`):** Functional request on `0x7DF`, Engine ECU response strictly filtered to `0x7E8`.
* **UDS (ISO 14229):**
  * `0x7E0` / `0x7E8` — Bosch Engine ECU (responds to `0x3E`, `0x22`)
  * `0x7E1` / `0x7E9` — Bosch ABS Module (responds to `0x3E`, `0x19`)

---

## Repository Contents

* `ktm390_ble_pro.ino` — ESP32 BLE + MCP2515 dual-mode firmware
* `index.html` — Single-file Web Bluetooth dashboard (Ride, Live Tuning, Workshop, Demo)
* `manifest.json` — PWA metadata for full-screen Android home-screen installation
* `sw.js` — Service Worker for offline caching
* `ktm390_adv_2021.dbc` — Verified CAN database file (compatible with SavvyCAN)

---

## Setup & Usage

1. **Flash the ESP32:**
   * Open `ktm390_ble_pro.ino` in Arduino IDE with the `autowp-mcp2515` library installed.
   * Set **Tools → Partition Scheme → `Huge APP (3MB No OTA/1MB SPIFFS)`** (required for the ESP32 BLE stack).
   * Upload and verify Serial Monitor prints `MCP2515 Filtered Listen-Only ready.` and `BLE advertising as KTM390-OBD.`
2. **Install the Offline Web App:**
   * Open `https://bee-jt.github.io/ktm390-obd/` in Chrome on Android.
   * Tap the menu (`⋮`) → **Add to Home screen** → **Install**.
3. **Connect to the Bike:**
   * With ignition **OFF**, connect `CAN_H`, `CAN_L`, and `GND`, power the ESP32 via USB, then switch ignition and kill switch **ON**.
   * Open the **390 Pro** app icon and tap **Connect 390** → select **KTM390-OBD** *(do not pre-pair in Android system Bluetooth settings; Web Bluetooth connects directly from Chrome)*.

---

## Safety & Disclaimer

* Ride Mode runs strictly in **Listen-Only** mode; Workshop and Live Tuning modes are intended for **stationary use only**.
* Never connect or disconnect bare diagnostic pins while the motorcycle ignition is switched on, and always verify jumper `J1` is removed before connecting to the bike.
* This firmware intentionally avoids UDS write, security-access (`0x27`), actuator (`0x2F`), and routine-control (`0x31`) services. Use at your own risk.
