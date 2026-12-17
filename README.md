# PID Line Follower Robot (10-Sensor TCRT-10RC)

A competition-grade **10-channel PID Line Follower Robot (LFR)** built by **ZAN Tech**, powered by an **Arduino Nano (ATmega328P)**, a **TechShopBD Digital IR Sensor Array (TCRT-10RC)**, a **Dual TB6612FNG** motor driver, and **N20 6V 500RPM** micro metal gear motors.

This repository includes everything needed to build, print, test, tune, and practice with the robot:
- **Competition PID Firmware** (`lfr_pid/`) with 4× oversampling for printed 3 cm tracks, Left-Hand Rule loop exit, acute V-turn memory lock, dashed-line gap coasting, Diamond Y-split tracking, and checkpoint-friendly non-locking stop
- **Modular Bring-Up Sketches** (`sensor_test/`, `motor_test/`)
- **Custom 3D-Printable Chassis CAD** (`cad/`) — support-free `.STL` files + Fusion 360 editable `.STEP` solids
- **Printable 6×4 ft Challenge Practice Track** (`print_track/`) — exact 3.00 cm line width in PDF, SVG, and PNG

![ZAN Tech PID Line Follower Robot on Track](doc/lfr-track-run.jpeg)

---

## Table of Contents

- [Key Features](#key-features)
- [Repository Structure](#repository-structure)
- [Bill of Materials (Hardware)](#bill-of-materials-hardware)
- [Power Distribution Architecture](#power-distribution-architecture)
- [Complete Pin Connections](#complete-pin-connections)
- [3D-Printable Chassis (CAD)](#3d-printable-chassis-cad)
- [Printable 6×4 ft Practice Track](#printable-6x4-ft-practice-track)
- [Engineering Notes & Hardware Findings](#engineering-notes--hardware-findings)
- [Step-by-Step Build, Test & Deployment](#step-by-step-build-test--deployment)
- [Operating & Auto-Calibration Procedure](#operating--auto-calibration-procedure)
- [PID & Speed Tuning Guide](#pid--speed-tuning-guide)
- [Gallery](#gallery)

---

## Key Features

- **10-Sensor High-Resolution Tracking:** Uses all 10 TCRT5000 channels (1 cm pitch, 9 cm total span) for smooth weighted line position (`0` to `9000`, center `4500`).
- **4× Oversampled Direct-Port Rise-Time Acquisition:** Reads the TCRT-10RC array via cached AVR port registers (`portInputRegister`) with 4× oversampling — boosting contrast resolution on glossy printed PVC/flex tracks with zero external libraries.
- **Per-Sensor Auto-Calibration (5 s):** Sweeps and normalizes every individual channel independently to `0–1000`, compensating for phototransistor sensitivity differences and lower-contrast printed ink.
- **Deterministic 333 Hz PID Loop:** Fixed `3000 µs` loop period keeps the derivative term (`Kd`) smooth and jitter-free.
- **Competition Obstacle State Machine (Ibn Ahmad Al-Biruni Science Fest / Robodemy Track):**
  - **Staggered / Offset Dashed Lines:** Coasts straight (`GAP_SPEED`) across gaps and automatically resets `cornerMemory` once cleanly centered (`CENTER_CLEAR_MS = 55 ms`), while requiring `center` black for 90° triggers so offset 3 cm dashes never falsely spin.
  - **Dead-End Stems & Oval Whiskers:** If a white gap exceeds `GAP_STRAIGHT_MS` (`250 ms`), automatically reverses onto the dead-end stub (`handleDeadEndRecovery`) and executes a crisp 180° U-turn back to the main track.
  - **90° & Acute (35°–60°) V-Turns & Diodes (`|>|`):** Outer-edge `cornerMemory` locking (`180 ms` lock) + 2-phase committed pivot + `35 ms` TB6612FNG active short-brake.
  - **Flared Oval & 4-Petal Flower:** Y-split priority-side masking (`PRIORITY_DIR = -1` Left-Hand Rule, 1-line switchable to `+1` Right-Hand Rule), straight `X`-center crossing, and Left-T oval exit.
  - **Double Figure-8 & Teardrop Loops:** Skew-tolerant `+` cross verification checks the outer 3 opposite sensors during the `85 ms` step so curved crossings never trigger false turns.
  - **Checkpoint-Friendly Non-Locking Stop:** Stops motors only when 9–10 sensors stay continuously black for `>= 280 ms` (Finish Box or lifted in air) and **automatically resumes** when placed back on any checkpoint line — no reset or recalibration required!

---

## Repository Structure

```text
pid-line-follower-10rc/
├── lfr_pid/
│   └── lfr_pid.ino                                # Main competition 10-sensor PID LFR firmware
├── sensor_test/
│   └── sensor_test.ino                            # Standalone 10-channel TCRT-10RC Serial test
├── motor_test/
│   └── motor_test.ino                             # Standalone TB6612FNG Left/Right/Fwd/Rev test
├── cad/
│   ├── generate_chassis.py                        # Parametric build123d CAD generator script
│   ├── zantech_lfr_chassis.stl / .step            # Main support-free chassis (153 x 106 mm)
│   ├── zantech_lfr_motor_mount.stl / .step        # Coaxial N20 motor clamp (print 2x)
│   ├── zantech_lfr_sensor_spacer_10mm.stl / .step # 10 mm TCRT-10RC spacer (print 2x)
│   └── zantech_lfr_caster_shim_6.5mm.stl / .step  # Optional 6.5 mm front ball-caster shim
├── print_track/
│   ├── lfr_challenge_track_6x4ft_3cm.pdf          # Print-ready 6x4 ft challenge track (3 cm line)
│   ├── lfr_challenge_track_6x4ft_3cm.svg          # Editable vector source (3 cm line)
│   ├── lfr_challenge_track_6x4ft_3cm_print.png    # High-res print PNG
│   └── lfr_challenge_track_6x4ft_preview_annotated.png
├── doc/
│   ├── lfr-track-run.jpeg                         # Robot running on the ZAN Tech track
│   ├── prototype-top-dimensions.jpeg              # Prototype top layout with ruler measurements
│   ├── chassis-3d-preview.png                     # 4-view 3D render & annotated 2D CAD blueprint
│   ├── competition-track-reference.jpeg           # Target competition track reference
│   └── TCRT-10RC-User-Manual.pdf                  # TechShopBD TCRT-10RC sensor array manual
├── .gitignore
└── README.md
```

---

## Bill of Materials (Hardware)

| Component | Model / Specification | Qty | Purpose |
|---|---|---:|---|
| **Microcontroller** | Arduino Nano (ATmega328P, New Bootloader) | 1 | Sensor acquisition & 333 Hz PID control |
| **IR Sensor Array** | TechShopBD Digital IR Sensor Array **TCRT-10RC** ([Product](https://techshopbd.com/product/digital-ir-sensor-array-10rc) / [Manual](doc/TCRT-10RC-User-Manual.pdf)) | 1 | 10-channel line detection (1 cm spacing) |
| **Motor Driver** | Dual **TB6612FNG** (`TB717A3 6612FNG`) | 1 | Dual H-bridge MOSFET driver with active braking |
| **Motors** | **N20 6V 500RPM** Micro Metal Gear Motor | 2 | Differential drive (Left & Right) |
| **Buck Converter** | **LM2596S** Adjustable DC-DC Step-Down 3A (Premium) | 1 | Steps 11.1V LiPo down to regulated **7.0V** |
| **Battery** | **Wild Scorpion 11.1V (3S) 1100mAh 25C** LiPo | 1 | Main robot power source |
| **Power Switch** | Mini Rocker Switch (KCD11, `13.5 × 19.2 mm` cutout) | 1 | Main battery cutoff switch |
| **Chassis & Hardware** | 3D-printed chassis (`cad/`), 43 mm N20 rubber wheels, front ball caster, M3 screws/nuts | 1 set | Coaxial motor alignment & ~8 mm sensor clearance |

---

## Power Distribution Architecture

```mermaid
flowchart LR
    BAT["3S LiPo Battery\n11.1V 1100mAh 25C"] --> SW["Power Switch"] --> BUCK["LM2596S Buck Converter\nTuned to 7.0V"]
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
3. **Never feed `7V` into Nano `5V`:** `7.0V` goes strictly to **`Nano VIN`** and **`TB6612FNG VM`**. Nano's onboard 5V regulator provides clean `5V` logic power to the sensor array and driver, preventing brownout resets during sharp motor reversals.
4. **Protect 6V N20 motors on 7V `VM`:** Firmware caps forward PWM (`MAX_SPEED = 175`, safe up to `~215`) to keep motor temperature low while maintaining crisp torque.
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
> On Arduino Nano (ATmega328P), `A0–A5` support full digital I/O, but **`A6` and `A7` are analog-input-only pins** without digital output drivers (`DDR`/`PORT`). RC-timing sensors require switching each pin between `OUTPUT` and `INPUT`, so `A6`/`A7` cannot read them. `D0`/`D1` (Serial) and `D13` (onboard LED) are also avoided for sensor signal lines.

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

## 3D-Printable Chassis (CAD)

A custom, **100% support-free** competition chassis designed specifically for this hardware stack (`cad/`), replacing hot-glued motor alignment with coaxial M3-bolted N20 motor mounts and centering the 3S LiPo directly over the drive axle.

![ZAN Tech 10RC LFR 3D Chassis Preview and 2D Blueprint](doc/chassis-3d-preview.png)

### Parts List (Ready for 3D Printing & Fusion 360)

| Part | Qty | Dimensions | 3D Print (`.STL`) | Fusion 360 (`.STEP`) | Est. PLA |
|---|---:|---|---|---|---:|
| **Main Chassis** | 1× | `153 × 106 × 6.0 mm` | [zantech_lfr_chassis.stl](cad/zantech_lfr_chassis.stl) | [zantech_lfr_chassis.step](cad/zantech_lfr_chassis.step) | ~23.5 g |
| **N20 Motor Mount Clamp** | 2× | `20 × 26 × 12.6 mm` | [zantech_lfr_motor_mount.stl](cad/zantech_lfr_motor_mount.stl) | [zantech_lfr_motor_mount.step](cad/zantech_lfr_motor_mount.step) | ~1.3 g ea |
| **TCRT-10RC 10 mm Spacer** | 2× | `Ø7.6 × 10.0 mm` | [zantech_lfr_sensor_spacer_10mm.stl](cad/zantech_lfr_sensor_spacer_10mm.stl) | [zantech_lfr_sensor_spacer_10mm.step](cad/zantech_lfr_sensor_spacer_10mm.step) | ~0.2 g ea |
| **Ball Caster 6.5 mm Shim** | 1× *(opt.)* | `42 × 15 × 6.5 mm` | [zantech_lfr_caster_shim_6.5mm.stl](cad/zantech_lfr_caster_shim_6.5mm.stl) | [zantech_lfr_caster_shim_6.5mm.step](cad/zantech_lfr_caster_shim_6.5mm.step) | ~1.9 g |

- **Parametric Generator:** [`cad/generate_chassis.py`](cad/generate_chassis.py) (`build123d` / OpenCASCADE B-Rep)
- **Key Geometry:**
  - **Wheel Track:** `106 mm` center-to-center (`126 mm` outer width with 43 mm N20 wheels)
  - **Wheel Axle → Sensor Center:** `94 mm` (ideal 8–10 cm sweet spot for 3 cm lines & acute V-turns)
  - **Ground Clearance (`Z=0`):** `26.5 mm` with 43 mm wheels → **TCRT-10RC tips sit at `~8.0 mm`** using the 10 mm spacers
  - **Coaxial Motor Alignment:** 8× top-countersunk M3 holes sit completely flush under the 3S LiPo battery bay (`Y = -18..+18 mm`, centered on `Y = 0`)
  - **Component Bays:** 400-pt breadboard (`82 × 55 mm`), 13-pin sensor cable slot (`38 × 6.5 mm`), LM2596S (`30 × 15 mm` M3 holes), KCD11 rocker switch (`13.5 × 19.2 mm`), slotted caster mount (`22–34 mm` span)
- **Recommended Print Settings:** PLA or PETG, **Supports: OFF**, `0.2 mm` layer height, `3` perimeters, `25%` Gyroid infill (~28 g total). Print `zantech_lfr_motor_mount` upright with the motor tunnel vertical for zero supports and maximum layer strength.
- **Editing in Fusion 360:** Open any `.step` file via **File → Open → Open from my computer** as a native editable solid body.

---

## Printable 6×4 ft Practice Track

Ready-to-print **6 ft × 4 ft (`182.88 × 121.92 cm`)** challenge practice track with an exact **`3.00 cm`** black line width in [`print_track/`](print_track/):

![6x4 ft LFR Challenge Track Annotated Preview](print_track/lfr_challenge_track_6x4ft_preview_annotated.png)

- **Print-ready PDF:** [`print_track/lfr_challenge_track_6x4ft_3cm.pdf`](print_track/lfr_challenge_track_6x4ft_3cm.pdf)
- **Editable Vector SVG:** [`print_track/lfr_challenge_track_6x4ft_3cm.svg`](print_track/lfr_challenge_track_6x4ft_3cm.svg)
- **High-Res Print PNG:** [`print_track/lfr_challenge_track_6x4ft_3cm_print.png`](print_track/lfr_challenge_track_6x4ft_3cm_print.png)
- **Included Obstacles (8 total):** Start/Stop Box (`26 × 26 cm`), 90° Crossing Loop, Flared Oval, 4-Petal Flower, Electronic Diode (`|>|`), Acute Zig-Zag with Dead-End Stems, 90°/45° Diagonal Box, and Staggered Offset Dashed Line.

---

## Engineering Notes & Hardware Findings

1. **Sensor Mounting Height (~8–12 mm):** Mounting TCRT5000 sensors flush (`0 mm`) causes the internal optical divider wall to block reflected IR light (false black readings). Lifting IR tips to `8–12 mm` above the track yields clean, uniform separation across all 10 sensors.
2. **Rise-Time Polarity (`LOW → HIGH`) on TCRT-10RC:** Hardware diagnostics confirmed this TCRT-10RC board operates in **Rise-Time mode** when `LED ON (D2) = HIGH`: discharging each pin `LOW` and polling `0 → 1` via direct port registers gives clean contrast on both matte tape and glossy printed banners:
   - **Matte black tape (`1.2 cm`):** White `~12–24` | Black `~135–272`
   - **Glossy printed 3 cm PVC banner (`1.2 cm`):** White `~8–14` | Black `~55–61` (enhanced 4× via oversampling in `lfr_pid.ino`)
3. **Per-Sensor Normalization:** Individual TCRT5000 elements vary in sensitivity; 5-second startup calibration maps each sensor independently to `0–1000` with a printed-track-safe fallback (`delta >= 12` on the 4× summed scale).
4. **Sensor Array Orientation (`INVERT_SENSOR_ORDER = true`):** Matches physical mounting (`S10` on Left, `S1` on Right) in firmware with no re-soldering.

---

## Step-by-Step Build, Test & Deployment

### Prerequisites
- **Arduino IDE** or `arduino-cli` (`arduino:avr` core)
- Board: **Arduino Nano** → Processor: **ATmega328P** *(new bootloader)*
- Serial Monitor Baud Rate: **`115200`**

### Step 1 — Verify the 10-Sensor Array (`sensor_test`)
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 sensor_test
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 sensor_test
```
Open Serial Monitor (`115200` baud) and sweep across white and black to confirm all 10 sensors (`S1–S10`) respond cleanly.

### Step 2 — Verify Motor Directions (`motor_test`)
Lift wheels off the surface, switch battery ON, and upload:
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 motor_test
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 motor_test
```
Confirm: (1) Left forward → (2) Right forward → (3) Both forward → (4) Both backward.

### Step 3 — Upload Competition PID Firmware (`lfr_pid`)
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 lfr_pid
arduino-cli upload -p <SERIAL_PORT> --fqbn arduino:avr:nano:cpu=atmega328 lfr_pid
```
Disconnect USB before running on the track.

---

## Operating & Auto-Calibration Procedure

1. **Calibration Phase (5.0 s — Nano `L` LED blinks rapidly):**
   - Motors stay stopped.
   - Sweep the robot smoothly **side-to-side 2–3 times** across both the 3 cm black line and white surface so **all 10 sensors** (far-left to far-right) see pure white and pure black.
2. **Ready Phase (1.5 s — Nano `L` LED stays solid ON):**
   - Place the robot centered on the black line and release it.
3. **Run & Checkpoint Resume (`L` LED turns OFF):**
   - Robot tracks automatically at 333 Hz.
   - On the Finish Box (or when picked up into the air), `9–10` sensors read black for `>= 280 ms` and motors stop automatically (`L` LED ON).
   - Placing the robot back on any **checkpoint line** automatically resumes tracking after `0.25 s` using the existing calibration — **no reset or recalibration needed!**

---

## PID & Speed Tuning Guide

All key parameters are defined at the top of [`lfr_pid/lfr_pid.ino`](lfr_pid/lfr_pid.ino):

| Parameter | Default | Description |
|---|---:|---|
| `INVERT_SENSOR_ORDER` | `true` | Flip to `false` if sensor PCB is mounted reversed |
| `BLACK_LINE_ON_WHITE` | `true` | Set `false` for a white line on a black track |
| `BASE_SPEED` | `95` | Straight-line cruising speed for technical tracks |
| `MAX_SPEED` | `175` | Max forward PWM cap (safe up to `~215` for 6V N20 on 7V `VM`) |
| `MIN_SPEED` | `-135` | Max reverse PWM allowed on inner wheel during PID curves |
| `TURN_SPEED` | `100` | Low-overshoot pivot speed for 90° / acute / oval turns |
| `GAP_SPEED` | `95` | Straight coast speed across dashed-line gaps |
| `Kp` / `Ki` / `Kd` | `0.050` / `0.000` / `0.420` | PID gains tuned for a 3 cm wide black line (`-4500..+4500` error) |
| `JUNCTION_STEP_MS` | `85` | Forward step (~2.5 cm) to clear a 3 cm 90° corner bar |
| `ACUTE_CLEAR_MS` | `85` | Extra forward window for clearing thick acute V-wedges |
| `ALL_BLACK_STOP_MS` | `280` | Continuous all-10-black duration before non-locking stop |
| `BRAKE_MS` | `35` | Active short-brake after committed pivot |

---

## Gallery

### Track Run (ZAN Tech Track)
![ZAN Tech LFR on track](doc/lfr-track-run.jpeg)

### Prototype Top Layout & Ruler Measurements
![Prototype top layout and dimensions](doc/prototype-top-dimensions.jpeg)

### Custom 3D-Printable Chassis & Blueprint
![3D-printable chassis preview](doc/chassis-3d-preview.png)

### Target Competition Track Reference (3rd Ibn Ahmad Al-Biruni Science Fest 2026)
![Competition track reference](doc/competition-track-reference.jpeg)

---

*Built & documented by **ZAN Tech**.*
