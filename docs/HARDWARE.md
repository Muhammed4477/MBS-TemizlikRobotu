# Hardware Architecture & Wiring Guide

This document details the electromechanical design, Bill of Materials (BOM), Arduino Uno pinout, power distribution, and calibration procedures for the **Cable-Driven Vertical Surface Cleaning Robot**.

---

## 1. Bill of Materials (BOM)

| Qty | Component | Specification | Purpose |
| :---: | :--- | :--- | :--- |
| 1 | Microcontroller | Arduino Uno R3 (ATmega328P, 16 MHz) | Kinematics, trajectory interpolation, FSM control |
| 2 | Winch Stepper Motors | 28BYJ-48 (5V DC, unipolar, 64:1 gearbox) | Left (`B`) and right (`A`) cable spool actuation |
| 2 | Stepper Driver Boards | ULN2003A Darlington Transistor Array | High-current coil switching for 28BYJ-48 |
| 1 | Cleaning Motor | 5V DC Brushed Motor + Microfiber/Sponge Pad | Rotating surface cleaning actuator |
| 1 | DC Motor Driver Stage | Logic-level N-Channel MOSFET (e.g., IRLZ44N / 2N7000 / TIP120) + 1N4007 Flyback Diode + 1 kΩ / 10 kΩ Resistors | Safe PWM switching and back-EMF suppression |
| 3 | Control Pushbuttons | Momentary 4-pin Tactile Switches | Button 1 (Auto Clean), Button 2 (`L`), Button 3 (`R`) |
| 1 | Prototyping Board | Half-size Solderless Breadboard + Jumper Wires | Button array and power rail distribution |
| 1 | Chassis Enclosure | Transparent Acrylic (Plexiglass) Box (~18 × 13 cm) | Lightweight rigid frame housing electronics & spools |
| 2 | Cable Spools | Custom Cylindrical Spools (Ø ~3.2 cm) | Mounted at upper-left & upper-right chassis corners |
| 2 | Suspension Cables | Low-stretch Nylon / Braided Fishing Line (~1.5 m each) | Connects chassis spools to top-corner anchors `A` & `B` |
| 1 | Power Supply | 5V / 2A+ USB Powerbank (or 5V regulated bench supply) | Portable untethered operation on vertical board |

---

## 2. Arduino Uno Pinout Table

Pin assignments are centralized in [`firmware/vertical_cleaner_robot/config.h`](../firmware/vertical_cleaner_robot/config.h):

| Arduino Pin | Signal Name | Connected Peripheral | Direction / Mode |
| :---: | :--- | :--- | :--- |
| `D0 (RX)` / `D1 (TX)` | UART Serial | USB-Serial Bridge (Telemetry) | Reserved (115200 baud) |
| `D2` | `PIN_LEFT_STEPPER_IN1` | Left ULN2003 `IN1` | Digital Output |
| `D3` | `PIN_LEFT_STEPPER_IN2` | Left ULN2003 `IN2` | Digital Output |
| `D4` | `PIN_LEFT_STEPPER_IN3` | Left ULN2003 `IN3` | Digital Output |
| `D5` | `PIN_LEFT_STEPPER_IN4` | Left ULN2003 `IN4` | Digital Output |
| `D6` | `PIN_RIGHT_STEPPER_IN1` | Right ULN2003 `IN1` | Digital Output |
| `D7` | `PIN_RIGHT_STEPPER_IN2` | Right ULN2003 `IN2` | Digital Output |
| `D8` | `PIN_RIGHT_STEPPER_IN3` | Right ULN2003 `IN3` | Digital Output |
| `D9` | `PIN_RIGHT_STEPPER_IN4` | Right ULN2003 `IN4` | Digital Output |
| `D10 (PWM)` | `PIN_CLEAN_MOTOR_PWM` | Cleaning DC Motor MOSFET Gate | Hardware PWM Output |
| `D11 (PWM)` | `PIN_BUZZER` | Optional Buzzer (`ENABLE_BUZZER`) | Digital / PWM Output |
| `D13` | `PIN_STATUS_LED` | Built-in Status LED | Digital Output |
| `A0 (D14)` | `PIN_BTN_AUTO_CLEAN` | Button 1 — Full Auto Clean | `INPUT_PULLUP` (Active-LOW) |
| `A1 (D15)` | `PIN_BTN_GOTO_L` | Button 2 — Move to Point `L (0, 25)` | `INPUT_PULLUP` (Active-LOW) |
| `A2 (D16)` | `PIN_BTN_GOTO_R` | Button 3 — Move to Point `R (50, 0)` | `INPUT_PULLUP` (Active-LOW) |
| `A4 (SDA)` / `A5 (SCL)` | I2C Bus | Free for optional 0.96" OLED / LCD | Reserved for expansion |

---

## 3. Wiring Schematic (ASCII)

```text
                      +5V Power Rail (5V / 2A+ Powerbank)
                     ┌─────────────────┬─────────────────┬──────────────────┐
                     │                 │                 │                  │
                     ▼                 ▼                 ▼                  ▼
              ┌─────────────┐   ┌─────────────┐   ┌─────────────┐    ┌─────────────┐
              │ ULN2003 (L) │   │ ULN2003 (R) │   │ 1N4007  ▲   │    │ Arduino Uno │
  D2..D5 ────►│ IN1..IN4    │   │             │   │ Diode   │   │    │   5V / USB  │
              │  (28BYJ-48) │   │             │   │  (Flyback)  │    │             │
              └──────┬──────┘   │             │   │   ┌─────┴───┘    │             │
                     │          │             │   └───┤ DC Cleaning  │             │
  D6..D9 ────────────┼─────────►│ IN1..IN4    │       │    Motor     │             │
                     │          │  (28BYJ-48) │       └──────┬───────┘             │
                     │          └──────┬──────┘              │ Drain               │
                     │                 │              ┌──────┴──────┐              │
  D10 (PWM) ─────────┼─────────────────┼──[220 Ω]────►│ N-MOSFET    │              │
                     │                 │       │      │ (Logic-Lvl) │              │
                     │                 │    [10 kΩ]   └──────┬──────┘              │
                     │                 │       │             │ Source              │
                     ▼                 ▼       ▼             ▼                     │
  ════════════════════════════════════ COMMON GND ═════════════════════════════════╝
                     ▲                 ▲                 ▲
                     │                 │                 │
               [Button 1]        [Button 2]        [Button 3]
                  (A0)              (A1)              (A2)
            (Internal Pull-Up) (Internal Pull-Up) (Internal Pull-Up)
```

> **Important Electrical Note:** Never drive the 5V DC cleaning motor or stepper coils directly from Arduino GPIO pins (max 20–40 mA per pin). Always use the ULN2003 driver boards for the steppers and a transistor/MOSFET stage with a reverse-biased **1N4007 flyback diode** across the DC motor terminals to protect the ATmega328P from inductive voltage spikes.

---

## 4. Power Budget & Brownout Mitigation

| Load | Typical Current (5V) | Peak / Stall Current |
| :--- | :---: | :---: |
| Arduino Uno R3 | ~50 mA | ~80 mA |
| 2× 28BYJ-48 (half-step, 1–2 coils active each) | ~320–480 mA | ~550 mA |
| Cleaning DC Motor (soft-start PWM ~82%) | ~200–350 mA | ~650 mA (inrush without ramp) |
| **Total System** | **~600–880 mA** | **~1.2 A** |

**Design Safeguards:**
- **Soft-Start PWM Ramping:** `CleaningMotor` ramps PWM gradually (`+5` every `15 ms`) instead of switching straight to full duty cycle, preventing inductive inrush spikes from triggering 5V powerbank over-current shutoffs or Arduino brownout resets.
- **Decoupling Capacitors:** Placing a `470 µF – 1000 µF` electrolytic capacitor across the breadboard `5V` and `GND` rails further stabilizes supply voltage during simultaneous motor transitions.

---

## 5. Mechanical Setup & Calibration

1. **Board Preparation:** Mount two sturdy anchor nails/pins at the top-left corner **B** `(0, 50)` cm and top-right corner **A** `(100, 50)` cm of the `100 cm × 50 cm` vertical board.
2. **Spool Measurement:** Measure the effective diameter of each spool (including one layer of line) and update `SPOOL_DIAMETER_CM` in `config.h`.
3. **Chassis Offsets:** Measure the horizontal distance from the chassis center to each spool exit point (`SPOOL_OFFSET_X_CM`) and vertical offset above center (`SPOOL_OFFSET_Y_CM`).
4. **Initial Homing:** Position the robot center at `HOME (50, 25)` cm, pull both cables taut without slack, and power on or press Reset. The firmware initializes internal step counters to exact theoretical `HOME` cable lengths.
