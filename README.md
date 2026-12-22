<div align="center">

# 🤖 MBS-TemizlikRobotu

**Cable-Driven Vertical Surface Cleaning Robot — Microcomputer Systems Project**
*Mikrobilgisayar Sistemleri Dersi — Çift Kablolu Dikey Yüzey Temizlik Robotu*

[![Platform](https://img.shields.io/badge/MCU-Arduino%20Uno%20(ATmega328P)-00979D?style=for-the-badge&logo=arduino&logoColor=white)](https://docs.arduino.cc/hardware/uno-rev3)
[![Language](https://img.shields.io/badge/Firmware-Embedded%20C%2B%2B17-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](firmware/vertical_cleaner_robot)
[![Build](https://img.shields.io/badge/Build-PlatformIO%20%7C%20Arduino%20IDE-FF7F00?style=for-the-badge&logo=platformio&logoColor=white)](platformio.ini)
[![License](https://img.shields.io/badge/License-MIT-2EA44F?style=for-the-badge)](LICENSE)

<br/>

![MBS-TemizlikRobotu Live Cleaning Simulation](docs/media/cleaning_demo.gif)

*Live 2D kinematics animation of the robot sweeping a **100 cm × 50 cm** vertical board (`HOME → A → B → zigzag → D → HOME`) using only two top-corner cables.*

</div>

---

## 🎯 What Is This & Why Was It Built?

**MBS-TemizlikRobotu** is a lightweight, untethered robot that moves across a **100 cm × 50 cm vertical surface** (whiteboard, glass, or panel) by winding and unwinding **two tensioned cables** anchored at the top-left (**B**) and top-right (**A**) corners — just like a miniature window-washing / polargraph gantry. A rotating cleaning pad on the back wipes the surface while an **Arduino Uno** calculates exact cable lengths in real time so the robot moves in straight lines and never leaves the board.

> **🇹🇷 Kısaca Proje Özeti:** **İnönü Üniversitesi Bilgisayar Mühendisliği — Mikrobilgisayar Sistemleri** dersi kapsamında geliştirilen bu gömülü sistem projesi, yalnızca üst iki köşeye (`A` ve `B`) bağlı iki ipi 28BYJ-48 step motorlarla hassas biçimde sarıp salarak **100×50 cm** dikey bir yüzeyi otonom olarak zikzak (boustrophedon) rota ile temizler. Detaylı Türkçe akademik rapor için: **[docs/PROJE_RAPORU_TR.md](docs/PROJE_RAPORU_TR.md)**.

---

## 📸 Real Hardware Prototype

| Live Test on `100 × 50 cm` Whiteboard | Benchtop Electronics & Mechanics |
| :---: | :---: |
| ![Live test on vertical whiteboard](docs/media/whiteboard_test.jpg) | ![Benchtop prototype](docs/media/prototype_bench.jpg) |
| *Tracking calibrated coordinates (`A`, `D`, `R`) while suspended by dual cables.* | *Arduino Uno, 2× 28BYJ-48 + ULN2003 winches, 3 buttons, cleaning pad & 5V powerbank.* |

---

## 🎮 How It Works (3-Button Control)

Place the robot at the center **`HOME (50, 25)`**, power on, and press any of the three onboard buttons:

| Button | Pin | Action |
| :---: | :---: | :--- |
| **1️⃣ Auto Clean** | `A0` | Moves from `HOME (50, 25)` → top-right **A** → turns cleaning motor **ON** → sweeps row by row (`A → B → ... → D`) → stops cleaner → returns to `HOME (50, 25)`. |
| **2️⃣ Go to Point L** | `A1` | Moves in a straight line to left-center **L `(0, 25)`** (clamped safely inside board edges). |
| **3️⃣ Go to Point R** | `A2` | Moves in a straight line to bottom-center **R `(50, 0)`** (clamped safely inside board edges). |
| **🛑 Any Button (Moving)** | `A0–A2` | **Instant Emergency Stop** — halts steppers, cuts cleaning motor PWM, recovers exact `(x, y)` via Forward Kinematics, and returns to `IDLE`. |

---

## ⚙️ Key Embedded Engineering Features

| Feature | Why It Matters |
| :--- | :--- |
| **Non-Blocking Architecture** | Zero `delay()` calls — `micros()` stepping, `millis()` button debouncing, and PWM ramping run concurrently so E-STOP always responds immediately. |
| **Straight-Line Interpolation** | Cable lengths are nonlinear ($\sqrt{\Delta x^2 + \Delta y^2}$). Splitting moves into `1 cm` micro-segments with **Bresenham/DDA sync** prevents downward arcing on horizontal sweeps. |
| **Boundary & Parity Safety** | Runtime clamping keeps the chassis inside `100 × 50 cm`; compile-time `static_assert` guarantees an even number of sweep passes so cleaning always ends at **D**. |
| **Soft-Start PWM Cleaner** | Gradually ramps the DC cleaning motor to prevent inductive inrush spikes from resetting the 5V powerbank / Arduino Uno. |
| **Zero Heap Allocation** | Pure static C++17 with a portable Hardware Abstraction Layer (`IHardwareIO`) — verified with `-Wall -Wextra -Werror` and `< 0.001 cm` IK↔FK accuracy. |

---

## 🔌 Hardware & Pinout at a Glance

| Component | Arduino Uno Pins | Notes |
| :--- | :---: | :--- |
| **Left Stepper** (28BYJ-48 + ULN2003) | `D2, D3, D4, D5` | Anchored at top-left **B `(0, 50)`** |
| **Right Stepper** (28BYJ-48 + ULN2003) | `D6, D7, D8, D9` | Anchored at top-right **A `(100, 50)`** |
| **Cleaning DC Motor** (via MOSFET + Diode) | `D10` (PWM) | Soft-start rotating microfiber/sponge head |
| **Control Pushbuttons** (3× Tactile) | `A0, A1, A2` | Active-LOW with internal `INPUT_PULLUP` |
| **Status LED / Optional Buzzer** | `D13` / `D11` | `D0/D1` free for Serial (`115200`), `A4/A5` free for I2C OLED |

<details>
<summary><b>📐 View Firmware Architecture & State Machine Diagrams</b></summary>

```mermaid
flowchart LR
    INO["vertical_cleaner_robot.ino"] --> FSM["RobotFSM<br/>(Sweep & E-STOP)"]
    FSM --> BTN["ButtonManager<br/>(Debounced)"]
    FSM --> CLN["CleaningMotor<br/>(PWM Soft-Start)"]
    FSM --> MP["MotionPlanner<br/>(1cm Interp + DDA)"]
    MP --> KIN["Kinematics<br/>(IK/FK + Clamp)"]
    MP --> STP["Stepper28BYJ ×2<br/>(8-Phase Half-Step)"]
    BTN & CLN & STP --> HAL["IHardwareIO HAL"]
```

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> CleaningTransitToA : BTN 1
    CleaningTransitToA --> CleaningSweep : At A (Cleaner ON)
    CleaningSweep --> CleaningReturnHome : At D (Cleaner OFF)
    CleaningReturnHome --> Idle : At HOME
    Idle --> GotoPointL : BTN 2
    Idle --> GotoPointR : BTN 3
    GotoPointL --> Idle : Arrived
    GotoPointR --> Idle : Arrived
    CleaningSweep --> EmergencyStop : Any BTN
    EmergencyStop --> Idle : Halted & FK Resynced
```

</details>

---

## 🚀 Quick Start (Build & Flash)

### PlatformIO (Recommended)
```bash
git clone https://github.com/Muhammed4477/MBS-TemizlikRobotu.git
cd MBS-TemizlikRobotu
pio run --target upload
pio device monitor -b 115200
```

### Arduino IDE (1.8 / 2.x)
1. Open [`firmware/vertical_cleaner_robot/vertical_cleaner_robot.ino`](firmware/vertical_cleaner_robot/vertical_cleaner_robot.ino).
2. Select **Tools → Board → Arduino Uno** and your USB port, then click **Upload**.
3. Tune spool diameter (`SPOOL_DIAMETER_CM`) and offsets in [`config.h`](firmware/vertical_cleaner_robot/config.h) to match your build.

---

## 📚 Detailed Documentation

| Document | Contents |
| :--- | :--- |
| [docs/HARDWARE.md](docs/HARDWARE.md) | Full Bill of Materials (BOM), ASCII wiring schematic, power budget & mechanical calibration |
| [docs/KINEMATICS.md](docs/KINEMATICS.md) | Dual-cable IK/FK math, Bresenham/DDA interpolation & sweep parity proof |
| [docs/PROJE_RAPORU_TR.md](docs/PROJE_RAPORU_TR.md) | Türkçe akademik proje raporu ve [orijinal ders yönergesi](docs/media/assignment_spec.jpg) |

---

<div align="center">
  <sub>Developed at <b>İnönü University — Department of Computer Engineering</b> (Microcomputer Systems, 2024–2025 Spring) • Licensed under <a href="LICENSE">MIT</a></sub>
</div>
