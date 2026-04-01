# 💊 FellowMed Pro — Automatic Pill Dispenser with Rover Delivery

> An ESP32-based smart medicine dispenser with offline web UI, patient scheduling, rover delivery integration, and a full dispensing log with PDF export.

---

## 📌 Table of Contents

- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Hardware Requirements](#hardware-requirements)
- [Pin Configuration](#pin-configuration)
- [Libraries Required](#libraries-required)
- [File Structure](#file-structure)
- [How to Flash](#how-to-flash)
- [Web UI — Pages & Features](#web-ui--pages--features)
- [API Endpoints Reference](#api-endpoints-reference)
- [State Machines & Core Logic](#state-machines--core-logic)
- [Rover Communication Protocol](#rover-communication-protocol)
- [LittleFS Data Files](#littlefs-data-files)
- [Configuration Constants](#configuration-constants)
- [Dashboard Preview (Standalone HTML)](#dashboard-preview-standalone-html)
- [Known Limitations](#known-limitations)
- [Credits](#credits)

---

## Overview

**FellowMed Pro** is a fully offline, Wi-Fi-accessible automatic pill dispenser built around the **ESP32 DevKit V1**. It serves a mobile-friendly web interface directly from the ESP32 (no internet needed), manages up to **5 patients**, supports per-patient **schedules** with exact dispensing times, and coordinates a **line-following rover** to physically deliver the pill tray to the patient.

All data (patients, schedules, logs, settings) is stored on the ESP32's internal flash using **LittleFS**, so everything survives power cycles.

### Key Features

- ✅ 100% offline — zero CDN, zero internet dependency
- ✅ Up to 5 patients with names, ages, and photos
- ✅ Per-patient pill schedules (time + pill count + container assignment)
- ✅ 2 pill dispenser boxes (DC motor driven, individually configurable)
- ✅ IR sensor for pill detection and auto-stop
- ✅ HC-SR04 ultrasonic sensor for tray pickup detection
- ✅ Jiggle/unjam logic if pill doesn't drop within 5 seconds
- ✅ Line-following rover integration over Serial2 handshake
- ✅ 16×2 I2C LCD live status display
- ✅ DS3231 RTC for accurate scheduling
- ✅ Full dispense log with PDF export
- ✅ Kill switches for IR and ultrasonic sensors
- ✅ Dispenser-only mode (disables rover)

---

## System Architecture

```
┌──────────────────────────────────────────┐
│            ESP32 DevKit V1               │
│                                          │
│  ┌────────────┐    ┌──────────────────┐  │
│  │  WebServer │    │   LittleFS       │  │
│  │  (Port 80) │    │  patients.json   │  │
│  │  AP Mode   │    │  schedules.json  │  │
│  │  Web UI    │    │  logs.json       │  │
│  └────────────┘    │  settings.json   │  │
│                    │  boxnames.json   │  │
│  ┌────────────┐    └──────────────────┘  │
│  │ DS3231 RTC │                          │
│  │ (I2C 0x68) │    ┌──────────────────┐  │
│  └────────────┘    │  16x2 I2C LCD    │  │
│                    │  (I2C 0x27)      │  │
│  ┌────────────┐    └──────────────────┘  │
│  │ IR Sensor  │                          │
│  │  GPIO 34   │    ┌──────────────────┐  │
│  └────────────┘    │  HC-SR04         │  │
│                    │  TRIG:32 ECHO:33 │  │
│  ┌────────────┐    └──────────────────┘  │
│  │ 2x DC      │                          │
│  │ Box Motors │    ┌──────────────────┐  │
│  │ GPIO13,26  │    │ Rover L298N      │  │
│  │ GPIO14,27  │    │ ENA:4 ENB:19     │  │
│  └────────────┘    │ IN1:5 IN2:18     │  │
│                    │ IN3:25 IN4:23    │  │
│  Serial2 (RX:16,TX:17) ──────────────┘  │
└──────────────────────────────────────────┘
           │ Serial2 (9600 baud)
           ▼
┌──────────────────────────────────────────┐
│           Arduino Uno (Rover Base)       │
│  SoftwareSerial RX:11, TX:13            │
│  L298N: ENA:5 IN1:6 IN2:7 IN3:8        │
│         IN4:9 ENB:10                    │
│  IR Left: A0    IR Right: A1            │
│  HC-SR04: TRIG:2  ECHO:3               │
└──────────────────────────────────────────┘
```

---

## Hardware Requirements

| Component | Quantity | Notes |
|-----------|----------|-------|
| ESP32 DevKit V1 (30-pin) | 1 | Main controller |
| Arduino Uno | 1 | Rover base controller |
| DS3231 RTC Module | 1 | I2C, address 0x68 |
| 16×2 LCD with I2C backpack (PCF8574) | 1 | Address 0x27 |
| DC Motor (for pill boxes) | 2 | Driven via H-bridge or direct GPIO |
| IR Sensor (digital) | 1 | Pill detection, GPIO 34 |
| HC-SR04 Ultrasonic Sensor | 1 | Tray detection |
| L298N Motor Driver | 1 | Rover TT motors |
| TT Gear Motor | 2 | Rover wheels |
| IR Line Sensors | 2 | Rover line following (A0, A1 on Uno) |
| HC-SR04 (Rover) | 1 | Obstacle avoidance on rover |
| LiPo Battery / Power Bank | 1 | Power for rover |
| Jumper Wires, PCB, enclosure | — | As needed |

---

## Pin Configuration

### ESP32 (FellowMed_PRO_V22_1C3_1_Aria_.ino)

| GPIO | Function |
|------|----------|
| 13 | Box 1 Motor — Pin A |
| 26 | Box 1 Motor — Pin B |
| 14 | Box 2 Motor — Pin A |
| 27 | Box 2 Motor — Pin B |
| 34 | IR Sensor (pill detection) |
| 32 | HC-SR04 TRIG (tray sensor) |
| 33 | HC-SR04 ECHO (tray sensor) |
| 21 | I2C SDA (LCD + RTC) |
| 22 | I2C SCL (LCD + RTC) |
| 16 | Serial2 RX (Rover comms) |
| 17 | Serial2 TX (Rover comms) |
| 4  | Rover L298N — ENA (Left PWM) |
| 5  | Rover L298N — IN1 |
| 18 | Rover L298N — IN2 |
| 19 | Rover L298N — ENB (Right PWM) |
| 25 | Rover L298N — IN3 |
| 23 | Rover L298N — IN4 |

### Arduino Uno (Rover_Base.ino)

| Pin | Function |
|-----|----------|
| 5   | ENA — Left motor PWM |
| 6   | IN1 — Left motor dir A |
| 7   | IN2 — Left motor dir B |
| 8   | IN3 — Right motor dir A |
| 9   | IN4 — Right motor dir B |
| 10  | ENB — Right motor PWM |
| A0  | IR Left sensor |
| A1  | IR Right sensor |
| 2   | HC-SR04 TRIG |
| 3   | HC-SR04 ECHO |
| 11  | SoftwareSerial RX (from ESP32 TX) |
| 13  | SoftwareSerial TX (to ESP32 RX) |

---

## Libraries Required

Install all of the following via Arduino Library Manager or PlatformIO:

| Library | Purpose |
|---------|---------|
| `ArduinoJson` (v7) | JSON parsing and serialization |
| `LiquidCrystal_I2C` | 16×2 LCD over I2C |
| `uRTCLib` | DS3231 RTC interface |
| `WebServer` | Built into ESP32 Arduino core |
| `LittleFS` | Built into ESP32 Arduino core |
| `WiFi` | Built into ESP32 Arduino core |
| `SoftwareSerial` | Arduino Uno — rover comms |

> ⚠️ ArduinoJson v7 changed the API. If you see compilation errors related to `JsonNull` or array handling, make sure you are on **v7** and using `.is<JsonArray>()` instead of `JsonNull`.

---

## File Structure

```
FellowMed_Pro/
├── FellowMed_PRO_V22_1C3_1_Aria_.ino   ← Main ESP32 firmware
├── Rover_Base.ino                        ← Arduino Uno rover firmware
├── fellowmed_full_dashboard_interactive.html  ← Standalone demo dashboard
└── README.md
```

### LittleFS Files (auto-created on ESP32 flash)

```
/patients.json      ← Patient records (name, age, boxes, photo)
/schedules.json     ← Dispense schedule entries
/logs.json          ← Dispense history log
/settings.json      ← Motor PWM, kill switches, tray threshold, rover mode
/boxnames.json      ← Custom names for each box
```

---

## How to Flash

### ESP32 — Main Firmware

1. Install **Arduino IDE 2.x** and add the ESP32 board package.
2. Select board: `ESP32 Dev Module`
3. Set **Partition Scheme** to `Default 4MB with spiffs` or `Minimal SPIFFS (1.3MB APP…)` — either works with LittleFS.
4. Upload the `.ino` file.
5. If upload fails, **hold the BOOT button** on the ESP32 while clicking upload, release after the upload starts.
6. Open Serial Monitor at `115200 baud` to see logs.

> The LittleFS partition is initialized automatically on first boot (`LittleFS.begin(true)` formats if empty).

### Arduino Uno — Rover Base

1. Open `Rover_Base.ino` in Arduino IDE.
2. Select board: `Arduino Uno`
3. Upload normally.
4. Wiring: ESP32 TX (GPIO 17) → Uno SoftwareSerial RX (pin 11) via 3.3V→5V level shifter; Uno TX (pin 13) → ESP32 RX (GPIO 16).

---

## Web UI — Pages & Features

Connect to the Wi-Fi access point **`Fellow_Med_Dispenser`** (password: `12345678`), then open `http://192.168.4.1` in any browser.

The UI is a **4-tab single-page application** served entirely from the ESP32.

---

### Page 1 — Patients

**Purpose:** Add, edit, and manage patient profiles.

| Element | Description |
|---------|-------------|
| Patient Grid (2×3) | Shows up to 5 patient cards + 1 "Add" card. Filled cards show name, age, and assigned boxes. Empty slots show a `+` button. |
| Patient Card | Click any filled card to open the Edit Patient panel. Shows name and a colored top accent bar. |
| Edit/Add Patient Panel | Modal panel with full patient form |
| Photo Circle | Tap to upload a patient photo from device camera/gallery. Shows initials placeholder if no photo. |
| Name Field | Patient's full name |
| Age Field | Numeric input |
| Box Selector | Checkbox grid — select which dispenser box(es) this patient is assigned to |
| Notes / Condition Field | Optional text area for medical notes |
| Schedule Section | Shows all schedules for this patient with time, pill count, and delete button |
| Add Schedule Button | Opens the Add Schedule sub-panel |
| Add Schedule Panel | Inputs: time (HH:MM), pill count (1–10), day-of-week chip selector (Mon–Sun), container assignment |
| Day Chips | Toggle buttons for each day of the week. Selected days are highlighted in accent purple. |
| Save Patient | Saves to `/patients.json` via POST |
| Delete Patient | Removes patient and all their schedules |

---

### Page 2 — Box Testing

**Purpose:** Manually test and control dispenser boxes in real time.

| Element | Description |
|---------|-------------|
| IR Sensor Status Bar | Shows live IR sensor state — `CLEAR` (green) or `BLOCKED` (red). Updates every 2 seconds. |
| Box Cards (1 per box) | Each box gets a colored card (Box 1: cyan, Box 2: red/pink) with its label and control buttons |
| **Dispense** Button | Runs the box motor in full dispense mode — waits for IR pill detection, auto-stops on detection or timeout (10s). Logs the dispense. |
| **Semi** Button | Runs motor slowly (reduced PWM) in continuous mode — stops immediately when IR detects a pill. Does not log. |
| **CL** Button (Clockwise) | Manual motor test — runs forward at configured speed for up to 10 seconds. Tap again to stop. |
| **AL** Button (Anti-clockwise) | Manual motor test — runs in reverse. Tap again to stop. |
| Rover Motor Section | Controls for testing the rover's TT motors directly from the ESP32 |
| Rover Left / Right / Both | Test individual or both rover wheels |
| FWD / REV / SEMI | Direction buttons: Forward, Reverse, or Semi-speed forward |
| Test All Motors | Fires all box motors + both rover motors simultaneously for 2 seconds — full hardware sanity check |
| Tray Sensor Card | Live ultrasonic distance reading, threshold setting (1–30 cm), and current tray state |
| Save Tray Threshold | Saves the distance threshold to settings |

---

### Page 3 — Schedules

**Purpose:** View and manage all scheduled dispenses across all patients.

| Element | Description |
|---------|-------------|
| Schedule List | All active schedules sorted by time. Shows patient name, time, pill count, container, and assigned days. |
| Delete Button (per row) | Removes that schedule entry |
| Add Schedule Button | Global add — same panel as from Page 1, but not tied to a specific patient unless you select one |
| RTC Sync Section | Shows current RTC time. Button to sync RTC to device's current time. |
| Mode Toggles | Two 3D flip switches: **IR Kill Switch** (ignore IR sensor) and **Ultrasonic Kill Switch** (ignore tray sensor) |
| Rover/Dispenser Mode Toggle | Slide switch — toggles between **Rover Mode** (full system) and **Dispenser Only** (no rover handshake needed) |
| Emergency Stop Button | Large red button — immediately stops all motors, clears the dispense queue, resets system to Idle |

---

### Page 4 — Dispense Log

**Purpose:** View the full history of all dispensed pills.

| Element | Description |
|---------|-------------|
| Log Table | Chronological list of all dispense events — timestamp, patient name, box number, pill name, count |
| Clear Log Button | Wipes the log after confirmation |
| Export PDF Button | Generates and downloads a formatted PDF of the full log using Canvas 2D API (no external libraries) |
| Patient Photo in Log | If a patient photo was uploaded, it appears as a small avatar next to their log entries |

---

## API Endpoints Reference

All endpoints are served by the ESP32 WebServer on port 80.

| Method | Endpoint | Parameters | Description |
|--------|----------|------------|-------------|
| GET | `/` | — | Serves the full web UI HTML |
| GET | `/getStatus` | — | Returns JSON: `{time, status, irKillSwitch, ultrasonicKillSwitch, pillDetected, lastDispense}` |
| GET | `/getIR` | — | Returns `{blocked, ignored}` — live IR sensor state |
| GET | `/getTray` | — | Returns `{dist, trayPresent, threshold, ignored, state}` — ultrasonic tray sensor |
| GET | `/getPatients` | — | Returns full `patients.json` array |
| POST | `/savePatients` | Body: JSON array | Saves patient list to LittleFS |
| GET | `/getSchedules` | — | Returns full `schedules.json` array |
| POST | `/saveSchedules` | Body: JSON array | Saves schedule list to LittleFS |
| GET | `/getLogs` | — | Returns full `logs.json` array |
| POST | `/saveLogs` | Body: JSON array | Saves log list to LittleFS |
| GET | `/getSettings` | — | Returns `{dispenserOnlyMode, trayAbsentCm, irKillSwitch, ultrasonicKillSwitch, 1:{motorSpeed}, 2:{motorSpeed}}` |
| GET | `/saveConfig` | `c` (box 1–2), `s` (PWM 0–255) | Updates motor PWM for a box |
| GET | `/saveRoverMode` | `st` (0 or 1) | Toggles dispenser-only mode |
| GET | `/saveKillSwitches` | `ir` (0/1), `ultra` (0/1) | Updates IR and ultrasonic kill switch states |
| GET | `/saveTrayDist` | `v` (float 1–30) | Sets ultrasonic tray threshold distance in cm |
| GET | `/testMotor` | `c` (1–2), `pid` (patient ID) | Triggers a manual dispense on box `c` for patient `pid` |
| GET | `/semiMotor` | `c` (1–2) | Triggers semi-speed continuous run on box `c` |
| GET | `/motorTest` | `c` (1–2), `dir` (CL/AL) | Raw motor test — clockwise or anti-clockwise |
| GET | `/roverMotor` | `m` (L/R/BOTH), `dir` (FWD/REV/SEMI) | Tests rover wheel motor(s) |
| GET | `/testAllMotors` | — | Runs all dispenser + rover motors for 2 seconds |
| GET | `/stopSystem` | — | Emergency stop — clears queue, stops all motors |
| GET | `/syncRTC` | `h,m,s,d,mo,y` | Sets DS3231 RTC time |
| GET | `/getBoxNames` | — | Returns custom box name labels |
| POST | `/saveBoxNames` | Body: JSON `{"1":"Name","2":"Name"}` | Saves box names |

---

## State Machines & Core Logic

### Dispenser Run Modes (`DispenserRunMode`)

| Mode | Description |
|------|-------------|
| `DISP_IDLE` | No motor running |
| `DISP_AUTO` | Automatic schedule-triggered dispense — IR stops, logs, handles multi-pill |
| `DISP_MANUAL_DISPENSE` | Manual dispense from web UI — same IR/logging behavior as AUTO |
| `DISP_MANUAL_SEMI` | Semi mode — slow motor, stops on IR, no logging |
| `DISP_MANUAL_TEST` | Raw test — runs until timeout or manual stop, no logging |

### Tray State Machine (`TrayState`)

After the last pill for a patient is dispensed, the system arms the tray detector:

```
TRAY_IDLE
    │ (pill dispensed, all tasks for patient done)
    ▼
WAITING_TRAY_REMOVAL   ← LCD: "Take your pills!" / "Please Take Pill"
    │ (HC-SR04 detects tray absent > threshold for 400ms)
    ▼
TRAY_REMOVED           ← Sends <DONE> to rover, LCD: "Tray Removed"
    │ (HC-SR04 detects tray present again)
    ▼
TRAY_RETURNED          ← Logs confirmed delivery, back to IDLE

    (If /stopSystem called while tray is absent)
    ▼
TRAY_RETURN_TERMINATED ← LCD: "Terminated / Put tray back"
    │ (Tray returned)
    ▼
TRAY_IDLE
```

### Dispense Queue

The dispense queue (`std::vector<DispenseTask>`) serializes all pending dispenses. Each entry holds:
- `container` — which box (1 or 2)
- `motorSpeed` — PWM value for that box
- `pillCount` — number of pills to dispense
- `patientId` — which patient this is for

The queue only dequeues when:
- No motor is currently running
- Tray state is `TRAY_IDLE`
- Rover has arrived (or dispenser-only mode is active)

### Jiggle / Unjam Logic

If a pill is not detected by IR within **5 seconds** of motor start:
1. Motor is briefly reversed (220ms at full speed)
2. Motor goes forward briefly (180ms)
3. Motor resumes normal forward at original PWM
4. If still no pill by **10 seconds** total → timeout, system returns to Idle

### Schedule Timing

- `checkSchedules()` runs every 10 seconds
- The system reads the current RTC time **+10 seconds** ahead — this gives a 10-second early trigger window so the dispenser is ready exactly at the schedule time
- The rover dispatch (`checkRoverSchedules()`) adds **+25 seconds** ahead — this gives the rover time to travel before the pill arrives

---

## Rover Communication Protocol

ESP32 and Arduino Uno communicate over hardware Serial2 (ESP32) and SoftwareSerial (Uno) at **9600 baud**.

| Message | Direction | Meaning |
|---------|-----------|---------|
| `<MOVE:PatientName>` | ESP32 → Uno | Instructs rover to navigate to patient |
| `<ACK>` | Uno → ESP32 | Rover acknowledges move command |
| `<ARRIVED>` | Uno → ESP32 | Rover reached destination (both IR sensors triggered) |
| `<DONE>` | ESP32 → Uno | Pill taken — rover can return to base |
| `<STOP>` | ESP32 → Uno | Emergency stop — rover brakes immediately |

**Rover line-following logic (Uno):**

| IR Left | IR Right | Action |
|---------|----------|--------|
| 0 | 0 | Forward (on line) |
| 1 | 0 | Turn left |
| 0 | 1 | Turn right |
| 1 | 1 | Stop — arrived at station |

Obstacle avoidance: If HC-SR04 reads < 15 cm, rover pauses. Resumes when obstacle clears.

---

## LittleFS Data Files

### `patients.json`
```json
[
  {
    "id": "1",
    "name": "Rajan Kumar",
    "age": 68,
    "boxes": [1],
    "notes": "Diabetes medication",
    "photo": "data:image/jpeg;base64,..."
  }
]
```

### `schedules.json`
```json
[
  {
    "id": "s1",
    "patientId": "1",
    "container": 1,
    "pillCount": 2,
    "times": ["08:00"],
    "days": ["Mon","Wed","Fri"]
  }
]
```

### `logs.json`
```json
[
  {
    "ts": "2025-04-01 08:00:12",
    "patientId": "1",
    "patientName": "Rajan Kumar",
    "boxNum": 1,
    "pillName": "Box 1",
    "count": 2
  }
]
```

### `settings.json`
```json
{
  "dispenserOnlyMode": false,
  "trayAbsentCm": 6.0,
  "irKillSwitch": false,
  "ultrasonicKillSwitch": false,
  "motorPwm": [150, 150]
}
```

---

## Configuration Constants

These are defined at the top of `FellowMed_PRO_V22_1C3_1_Aria_.ino` and can be changed before flashing:

| Constant | Default | Description |
|----------|---------|-------------|
| `AP_SSID` | `"Fellow_Med_Dispenser"` | Wi-Fi AP name |
| `AP_PASS` | `"12345678"` | Wi-Fi AP password |
| `MAX_PATIENTS` | `5` | Maximum number of patient slots (set to 20 when ready) |
| `NUM_MOTORS` | `2` | Number of dispenser boxes |
| `TRAY_ABSENT_CM` | `6.0` | Distance (cm) above which tray is considered removed |
| `TRAY_CONFIRM_MS` | `400` | Debounce time for tray state change |
| `SCHEDULE_CHECK_MS` | `10000` | How often to poll schedules (ms) |
| `MOTOR_TIMEOUT_MS` | `10000` | Max time a dispense motor can run before timeout |
| `DISPENSE_JIGGLE_AT_MS` | `5000` | When to trigger unjam if no pill detected |
| `DISPENSE_TOTAL_MS` | `10000` | Hard timeout for one pill dispense cycle |
| `INTER_CYCLE_DELAY` | `800` | Pause between consecutive pill dispenses (ms) |
| `ROV_TEST_SPEED` | `180` | Default PWM speed for rover motor tests |
| `ROV_SEMI_SPEED` | `120` | Semi-speed PWM for rover |
| `SEMI_MIN_PWM` | `90` | Minimum PWM for semi-mode dispenser motors |
| `BASE_SPEED` (Uno) | `150` | Rover forward speed |
| `TURN_SPEED` (Uno) | `180` | Rover turning speed |
| `MIN_DIST_CM` (Uno) | `15` | Obstacle avoidance threshold (cm) |

---

## Dashboard Preview (Standalone HTML)

The file `fellowmed_full_dashboard_interactive.html` is a **standalone browser demo** of the FellowMed Pro dashboard. It simulates the full UI without needing the ESP32 hardware.

Open it directly in any browser — no server needed.

> This file is for demonstration and UI development only. It does not connect to real hardware.

---

## Known Limitations

- The web server is **single-threaded**. Long blocking calls (like `testAllMotors` with `delay(2000)`) will block all HTTP requests during that time. This is expected behavior on the ESP32 Arduino WebServer.
- Patient photos stored as base64 in `patients.json` can make the file large. Very high-resolution photos may cause JSON parse issues — resize photos before uploading.
- `MAX_PATIENTS` is currently set to `5` for testing. Increase it to `20` in the source code when ready for production.
- Rover Serial2 comms are at 9600 baud. At higher speeds, SoftwareSerial on the Uno may drop bytes. Do not increase baud rate without testing.
- The LCD I2C runs at **100 kHz** intentionally (not 400 kHz). Higher speeds cause garbled characters on most PCF8574-based LCD backpacks with the ESP32.

---

## Credits

**Project:** FellowMed Pro V22  
**Department:** Electronics & Communication Engineering  
**Institution:** Government Engineering College, Wayanad  
**Platform:** ESP32 DevKit V1 + Arduino Uno  
**UI Version:** Aria (V22 — 1C3.1)

### Developers

| Name | Role |
|------|------|
| **Ajmal Badushah** | Lead Developer — Firmware, Web UI, System Architecture |
| **Anshid Ali** | Hardware Design & Integration |
| **Ahmed Hidah** | Rover System & Communication Protocol |
| **Basil Biju** | Testing, Scheduling Logic & Documentation |

---

## Inspiration

This project was inspired by the **Mellow Labs DIY Pill Dispenser** by FireMarshmellow.

- 📺 **YouTube Demo:** [Mellow Labs DIY Pill Dispenser](https://youtu.be/1kCoDDYpgkE?si=opXseSU0B4VVjUwg)
- 💻 **Original GitHub Repository:** [FireMarshmellow/Mellow_labs_DIY_Pill_Dispenser](https://github.com/FireMarshmellow/Mellow_labs_DIY_Pill_Dispenser)

FellowMed Pro significantly extends the original concept with a full offline web UI, multi-patient management, rover delivery integration, ultrasonic tray detection, jiggle/unjam logic, and a persistent dispense log with PDF export.

---

*Built with ❤️ as a mini project for real-world healthcare automation.*
