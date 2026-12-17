# PID Line Follower Robot (10-Sensor TCRT-10RC)

A high-precision **10-channel PID Line Follower Robot (LFR)** built by **ZAN Tech**, powered by an **Arduino Nano (ATmega328P)**, a **TechShopBD Digital IR Sensor Array (TCRT-10RC)**, a **Dual TB6612FNG** motor driver, and **N20 6V 500RPM** micro metal gear motors.

Designed to track straightaways, smooth curves, sharp 90° corners, acute-angle zigzags, and intersections with a fixed **400 Hz PID control loop** and automatic per-sensor startup calibration.

![ZAN Tech PID Line Follower Robot on Track](doc/lfr-track-run.jpeg)

---

## Table of Contents

- [Key Features](#key-features)
- [Repository Structure](#repository-structure)
- [Bill of Materials (Hardware)](#bill-of-materials-hardware)
- [Power Distribution Architecture](#power-distribution-architecture)
- [Complete Pin Connections](#complete-pin-connections)
- [Engineering Notes & Hardware Findings](#engineering-notes--hardware-findings)
- [Step-by-Step Build, Test & Deployment](#step-by-step-build-test--deployment)
- [Operating & Auto-Calibration Procedure](#operating--auto-calibration-procedure)
- [PID & Speed Tuning Guide](#pid--speed-tuning-guide)
- [Gallery](#gallery)

---

## Key Features

- **10-Sensor High-Resolution Tracking:** Uses all 10 TCRT5000 channels (1 cm pitch, 9 cm total span) for sub-centimeter weighted line position (`0` to `9000`, center `4500`).
- **Fast Direct-Port Rise-Time Acquisition:** Reads the TCRT-10RC array with cached AVR port registers (`portInputRegister`) — no external libraries required.
- **Per-Sensor Auto-Calibration:** 4-second startup calibration sweeps and normalizes every individual sensor to `0–1000`, compensating for phototransistor sensitivity variance across channels.
- **Deterministic 400 Hz PID Loop:** Fixed `2500 µs` loop period keeps the derivative term (`Kd`) smooth and free of timing jitter.
- **Sharp Turn & Line-Loss Recovery:** Remembers the last seen side (`lastTurnDir`) and pivots cleanly on 90° and acute-angle corners; drives straight across all-black intersections (`>= 8` active sensors).
- **Modular Bring-Up Sketches:** Includes standalone `sensor_test` and `motor_test` sketches so hardware can be verified step by step before running full PID.

---

## Repository Structure

```text
pid-line-follower-10rc/
├── lfr_pid/
│   └── lfr_pid.ino               # Main 10-sensor PID Line Follower firmware
├── sensor_test/
│   └── sensor_test.ino           # Standalone 10-channel TCRT-10RC Serial test sketch
├── motor_test/
│   └── motor_test.ino            # Standalone TB6612FNG Left/Right/Forward/Reverse test
├── doc/
│   ├── lfr-track-run.jpeg        # Robot running on the ZAN Tech track
│   └── TCRT-10RC-User-Manual.pdf # TechShopBD TCRT-10RC sensor array manual
├── .gitignore
└── README.md
```

---

## Bill of Materials (Hardware)

| Component | Model / Specification | Qty | Purpose |
|---|---|---:|---|
| **Microcontroller** | Arduino Nano (ATmega328P, New Bootloader) | 1 | Sensor acquisition & 400 Hz PID control |
| **IR Sensor Array** | TechShopBD Digital IR Sensor Array **TCRT-10RC** ([Product](https://techshopbd.com/product/digital-ir-sensor-array-10rc) / [Manual](doc/TCRT-10RC-User-Manual.pdf)) | 1 | 10-channel line detection (1 cm spacing) |
| **Motor Driver** | Dual **TB6612FNG** (`TB717A3 6612FNG`) | 1 | Dual H-bridge MOSFET driver with PWM |
| **Motors** | **N20 6V 500RPM** Micro Metal Gear Motor | 2 | Differential drive (Left & Right) |
| **Buck Converter** | **LM2596S** Adjustable DC-DC Step-Down 3A (Premium) | 1 | Steps 11.1V LiPo down to regulated **7.0V** |
| **Battery** | **Wild Scorpion 11.1V (3S) 1100mAh 25C** LiPo | 1 | Main robot power source |
| **Chassis Hardware** | Wheels, motor mounts, front **ball caster** | 1 set | Sets sensor ground clearance to ~1.2 cm |

---

## Power Distribution Architecture

```mermaid
flowchart LR
    BAT["3S LiPo Battery\n11.1V 1100mAh 25C"] --> BUCK["LM2596S Buck Converter\nTuned to 7.0V"]
    BUCK -- "7.0V" --> VM["TB6612FNG VM\n(Motor Power)"]
    BUCK -- "7.0V" --> VIN["Arduino Nano VIN\n(Onboard 5V Regulator)"]
    VIN -- "Regulated 5.0V" --> V5["Arduino Nano 5V Pin"]
    V5 -- "5.0V" --> VCC["TB6612FNG VCC"]
    V5 -- "5.0V" --> STBY["TB6612FNG STBY"]
    V5 -- "5.0V" --> IR5V["TCRT-10RC 5V"]
    VM --> MOT["2x N20 6V 500RPM Motors\n(AO1/AO2 & BO1/BO2)"]
```

### Critical Power Rules
1. **Tune LM2596S BEFORE connecting electronics:** Measure the buck converter output with a multimeter and lock it at **`7.0V`** before wiring it to `VIN` and `VM`.
2. **Never connect `STBY` to `VM`:** On TB6612FNG, `STBY` is a **5V logic input** (abs. max 6V). Connecting it to `7V` or `11.1V` risks destroying the driver's logic stage. Always wire `STBY` to **Nano `5V`** (together with `VCC`).
3. **Never feed `7V` into Nano `5V`:** `7.0V` goes strictly to **`Nano VIN`** and **`TB6612FNG VM`**. Nano's onboard 5V regulator provides clean, isolated `5V` logic power to the sensor array and motor driver, preventing brownout resets during sharp motor reversals.
4. **Protect the 6V N20 motors on 7V `VM`:** Firmware caps forward PWM (`MAX_SPEED = 185`, safe up to `~215`) so average motor voltage stays within safe thermal limits while preserving crisp torque.
5. **Common Ground (`GND`):** Battery `-`, LM2596S `GND`, Arduino Nano `GND`, TB6612FNG `GND`, and TCRT-10RC `GND` must share a solid common ground.

---

## Complete Pin Connections

### 1. TCRT-10RC Sensor Array → Arduino Nano

| Sensor Array Pin | Arduino Nano Pin | Role / Notes |
|---|---|---|
| `1` | `A0` (`D14`) | Sensor 1 (Digital I/O) |
| `2` | `A1` (`D15`) | Sensor 2 (Digital I/O) |
| `3` | `A2` (`D16`) | Sensor 3 (Digital I/O) |
| `4` | `A3` (`D17`) | Sensor 4 (Digital I/O) |
| `5` | `A4` (`D18`) | Sensor 5 (Digital I/O) |
| `6` | `A5` (`D19`) | Sensor 6 (Digital I/O) |
| `7` | **`D11`** | Sensor 7 *(moved off `A6` — see notes below)* |
| `8` | **`D12`** | Sensor 8 *(moved off `A7` — see notes below)* |
| `9` | `D9` | Sensor 9 |
| `10` | `D10` | Sensor 10 |
| `LED ON` | **`D2`** | IR emitter enable (`HIGH` = ON) |
| `5V` | `5V` | Regulated 5V logic power |
| `GND` | `GND` | Common ground |

> **Why `D11` & `D12` instead of `A6` & `A7`?**
> On Arduino Nano (ATmega328P), `A0–A5` support full digital I/O, but **`A6` and `A7` are analog-input-only pins** without internal digital output drivers (`DDR`/`PORT`). RC-timing sensors require switching each pin between `OUTPUT` and `INPUT`, so `A6`/`A7` cannot read them. `D0`/`D1` (UART Serial) and `D13` (onboard LED) are also avoided for sensor signal lines.

### 2. Dual TB6612FNG Motor Driver → Arduino Nano & Motors

| TB6612FNG Pin | Connected To | Function |
|---|---|---|
| `AIN1` | `D7` | Right motor direction 1 |
| `AIN2` | `D8` | Right motor direction 2 |
| `PWMA` | `D6` *(PWM)* | Right motor speed (0–255) |
| `BIN1` | `D4` | Left motor direction 1 |
| `BIN2` | `D3` | Left motor direction 2 |
| `PWMB` | `D5` *(PWM)* | Left motor speed (0–255) |
| `STBY` | **Nano `5V`** | Driver enable (active HIGH logic) |
| `VCC` | **Nano `5V`** | Driver 5V logic supply |
| `VM` | **LM2596S `7.0V`** | Motor power supply |
| `GND` | **Common `GND`** | Ground |
| `AO1`, `AO2` | **Right Motor** | `AIN1=HIGH, AIN2=LOW` → Forward |
| `BO1`, `BO2` | **Left Motor** | `BIN1=HIGH, BIN2=LOW` → Forward |

---

## Engineering Notes & Hardware Findings

During hardware bring-up on this exact build, four practical discoveries made the difference between unreliable behavior and rock-solid tracking:

1. **Sensor Mounting Height (~1.2 cm via Front Ball Caster):**
   - Mounting the TCRT5000 array flush against the track (`0 mm` gap) causes the internal optical divider wall inside each TCRT5000 package to block reflected IR light from reaching the phototransistor — producing false black readings on white surfaces.
   - Installing a front **ball caster** to lift the IR sensor tips to **`~12 mm` (1.2 cm)** above the track (within the 3–50 mm spec; ideal LFR range 5–15 mm) yielded clean, symmetric contrast across all 10 channels.
2. **Rise-Time Polarity (`LOW → HIGH`) on this TCRT-10RC Board:**
   - Standard QTR-RC code charges each pin `HIGH` and times the `HIGH → LOW` fall. Hardware rise/fall diagnostics on this TCRT-10RC unit revealed it operates in **Rise-Time mode** when `LED ON (D2) = HIGH`: driving each pin `LOW` for `50 µs`, releasing to `INPUT`, and counting fast port-read ticks until `HIGH`.
   - Verified live readings on the ZAN Tech track (black line centered under `S5` and `S6`):
     ```text
     S1   S2   S3   S4   S5    S6    S7   S8   S9   S10  | Line
     15   12   24   67   135   272   60   15   12   15   | . . . . # # . . . .
     ```
   - White surface: `~12–24` ticks | Black line edges (`S4`, `S7`): `60–67` ticks | Black line center (`S5`, `S6`): `135–272` ticks (~10×–20× separation with smooth analog-like edge gradients).
3. **Per-Sensor Normalization:**
   - Across the 10 individual TCRT5000 elements, full-black raw counts range from `~68` to `~272`. Startup auto-calibration records individual `sensorMin[i]` and `sensorMax[i]` values and maps every channel to `0–1000` so weighted center calculation has zero channel bias.
4. **Sensor Array Orientation (`INVERT_SENSOR_ORDER = true`):**
   - Because the sensor PCB is mounted with `S1` on the right side and `S10` on the left side relative to forward travel, `INVERT_SENSOR_ORDER` is set to `true` in `lfr_pid/lfr_pid.ino` so steering always corrects toward the line without re-soldering.

---

## Step-by-Step Build, Test & Deployment

### Prerequisites
- **Arduino IDE** (or `arduino-cli` with `arduino:avr` core installed)
- Board selection: **Arduino Nano** → Processor: **ATmega328P** *(new bootloader; if using an older clone, select **ATmega328P (Old Bootloader)**)*
- Serial Monitor Baud Rate: **`115200`**

### Step 1 — Verify the 10-Sensor Array (`sensor_test`)
Upload [`sensor_test/sensor_test.ino`](sensor_test/sensor_test.ino):
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 sensor_test
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 sensor_test
```
Open Serial Monitor at `115200` baud and move the robot across white and black surfaces:
- White surface should print low counts (`~10–30`, `.`).
- Black line should print high counts (`~65–275`, `#`).
- Verify all 10 sensors respond cleanly from `S1` to `S10`.

### Step 2 — Verify Motor Directions (`motor_test`)
Lift the robot's wheels off the table, power on the battery, and upload [`motor_test/motor_test.ino`](motor_test/motor_test.ino):
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 motor_test
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 motor_test
```
Confirm the 4-stage sequence (at gentle PWM `100`):
1. **Left motor ONLY** spins forward (2.5 s)
2. **Right motor ONLY** spins forward (2.5 s)
3. **Both motors** spin forward (2.5 s)
4. **Both motors** spin backward (2.0 s)

### Step 3 — Upload Full PID Firmware (`lfr_pid`)
Upload [`lfr_pid/lfr_pid.ino`](lfr_pid/lfr_pid.ino):
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 lfr_pid
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 lfr_pid
```
Disconnect USB before placing the robot on the track.

---

## Operating & Auto-Calibration Procedure

Every time the robot powers on (or the Nano `RESET` button is pressed):

1. **Calibration Phase (4.0 seconds — Nano `L` LED blinks rapidly):**
   - Motors remain stopped.
   - Sweep the robot smoothly **side-to-side 2–3 times** across the black line and white surface so **all 10 sensors** experience both pure white and pure black.
2. **Ready Phase (1.5 seconds — Nano `L` LED stays solid ON):**
   - Place the robot straight over the black line and release it.
3. **Run Phase (`L` LED turns OFF):**
   - The robot automatically begins 400 Hz PID line following.

---

## PID & Speed Tuning Guide

All tunable parameters live at the top of [`lfr_pid/lfr_pid.ino`](lfr_pid/lfr_pid.ino):

| Parameter | Default | Description |
|---|---:|---|
| `INVERT_SENSOR_ORDER` | `true` | Flip to `false` if sensor PCB is mounted the opposite way (robot steers away from line) |
| `BLACK_LINE_ON_WHITE` | `true` | Set `false` for a white line on a black track |
| `BASE_SPEED` | `115` | Straight-line cruising PWM (increase to `140–175` after tuning) |
| `MAX_SPEED` | `185` | Max forward PWM cap (safe up to `~215` for 6V N20 on 7V `VM`) |
| `MIN_SPEED` | `-130` | Max reverse PWM allowed on inner wheel during sharp corners |
| `SEARCH_SPEED` | `120` | Pivot speed when recovering a lost line / sharp 90° corner |
| `Kp` | `0.045` | Proportional steering strength (error range `-4500` to `+4500`) |
| `Ki` | `0.000` | Integral gain (keep `0.0` for most tracks; anti-windup clamped) |
| `Kd` | `0.350` | Derivative damping (suppresses oscillation / wobble) |

### Quick Tuning Rules
- **Robot oscillates / wobbles on straights:** Increase `Kd` (`0.35 → 0.50`) or slightly decrease `Kp` (`0.045 → 0.035`).
- **Robot overshoots sharp curves:** Increase `Kp` (`0.045 → 0.060`), increase `SEARCH_SPEED`, or slightly lower `BASE_SPEED`.
- **Increasing overall speed:** Raise `BASE_SPEED` in steps of `+15` and raise `Kd` proportionally to maintain crisp cornering.

---

## Gallery

### Track Run (ZAN Tech Track)
![ZAN Tech LFR navigating acute turns on track](doc/lfr-track-run.jpeg)

<!-- Additional build, top-view wiring, and underside sensor-mount photos can be placed in doc/ and linked here -->

---

*Built & documented by **ZAN Tech**.*
