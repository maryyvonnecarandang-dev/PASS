<div align="center">

# 🚦 PASS
### Pedestrian Awareness, Speed-Monitoring, and Safety System

**A smarter crossing begins with knowing what's coming.**

![Status](https://img.shields.io/badge/STATUS-PROTOTYPE%20COMPLETED-2ea44f?style=flat-square)
![Arduino](https://img.shields.io/badge/Arduino-UNO%20R3-00979D?style=flat-square&logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-Embedded-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Project](https://img.shields.io/badge/PROJECT-Road%20Safety-F5A623?style=flat-square)

<br>

<img src="assets/prototype.jpg" alt="Completed PASS miniature pedestrian crossing prototype" width="760">

*Built for unsignalized pedestrian crossings. Tested on a scaled physical prototype.*

[Overview](#overview) · [How It Works](#how-it-works) · [Hardware](#hardware) · [Results](#testing--results)

</div>

---

## Project Overview

What if a pedestrian crossing could detect approaching vehicles, estimate when they would arrive, and respond to changing road conditions?

**PASS** is an Arduino-based pedestrian safety prototype that combines infrared sensing, ultrasonic monitoring, physics-based vehicle speed and arrival-time calculations, and automated crossing control. It gives pedestrians and drivers coordinated visual and audible instructions instead of relying on a fixed warning alone.

Developed by BS Computer Science students at Batangas State University – Alangilan Campus for **PHY 111: General Physics 1** (December 2026).

## Key Features

| Feature | What it does |
| :--- | :--- |
| 🚶 Pedestrian detection | Automatically registers a crossing request when a pedestrian is detected. |
| 🚘 Vehicle monitoring | Detects approaching vehicles and distinguishes moving from stationary vehicles. |
| ⏱️ Speed & ETA | Measures vehicle speed and estimates arrival time at the crossing. |
| 🚦 Adaptive warnings | Coordinates traffic LEDs, driver LCD messages, pedestrian OLED instructions, and buzzer alerts. |
| ⚠️ Violation detection | Flags simulated overspeeding and failure to follow STOP / SLOW warnings. |
| 🔒 Automated barrier | Regulates pedestrian access and resets after the crossing interval. |

## How It Works

```mermaid
flowchart TD
    A[IDLE - Vehicles may proceed] --> B{Pedestrian detected?}
    B -- No --> A
    B -- Yes --> C[WAIT - Check traffic conditions]
    C --> D[Monitor vehicle speed, ETA and movement]
    D --> E{Crossing conditions met?}
    E -- No --> F[Warn drivers or allow vehicle to clear]
    F --> D
    E -- Yes --> G[GO - Red traffic LED and open pedestrian barrier]
    G --> H[Crossing interval ends]
    H --> A
```

The system uses two fundamental physics equations:

| Measurement | Formula | Description |
| :--- | :---: | :--- |
| Vehicle speed | `v = d / t` | Distance between two IR sensors divided by travel time. |
| Estimated time of arrival | `ETA = D / v` | Remaining distance to the crossing divided by vehicle speed in m/s. |

The firmware uses a 5 cm speed-sensor gap and a 23 cm distance to the crossing from the second speed sensor. These are **prototype-scale** measurements, not public-road design parameters.

## Hardware

<details>
<summary><b>View components and their roles</b></summary>

| Component | Qty. | Role |
| :--- | :---: | :--- |
| Arduino Uno R3 | 1 | Main controller |
| LM393 IR proximity sensor | 4 | Pedestrian detection, vehicle timing, and passage/violation detection |
| HC-SR04 ultrasonic sensor | 1 | Vehicle distance and movement monitoring |
| 16×2 I2C LCD | 1 | Driver instructions and warnings |
| SSD1306 128×64 OLED | 1 | Pedestrian WAIT / GO instructions |
| SG90 micro servo | 1 | Automated pedestrian barrier |
| Red, yellow, green LEDs | 3 | Traffic indicators |
| Active buzzer | 1 | Crossing and violation alerts |
| 3.7 V 18650 Li-ion batteries | 2 | Prototype power supply |
| Breadboard, resistors, jumper wires, battery holder | — | Circuit assembly |

</details>

<details>
<summary><b>View circuit schematic</b></summary>

<br>

<img src="assets/schematic.png" alt="PASS circuit schematic from the research paper" width="760">

</details>

### Software

- **Language:** Arduino C/C++
- **Development environment:** Arduino IDE (suggested for working with the sketch)
- **Libraries:** `Wire`, `LiquidCrystal_I2C`, `U8g2`, `Servo`
- **Program states:** `IDLE`, `WAIT`, `GO`
- **Timing:** Hardware interrupts for IR vehicle timing and ultrasonic readings for movement monitoring.

## Testing & Results

<div align="center">

| **96.14%** | **94.71%** | **24/24** |
| :---: | :---: | :---: |
| Mean speed accuracy | Mean ETA accuracy | Successful integrated trials |

</div>

The prototype was tested across **8 predefined traffic scenarios**, with **3 trials per scenario**. Speed and ETA accuracy were evaluated separately against reference measurements.

<details>
<summary><b>View all eight testing scenarios</b></summary>

| # | Simulated condition | Result |
| :---: | :--- | :---: |
| 1 | No pedestrian detected | 3/3 passed |
| 2 | Pedestrian present; no approaching vehicle | 3/3 passed |
| 3 | Approaching vehicle warned and stopped | 3/3 passed |
| 4 | Vehicle permitted to pass due to insufficient braking time | 3/3 passed |
| 5 | Vehicle ignored STOP / SLOW warning | 3/3 passed |
| 6 | Overspeeding vehicle | 3/3 passed |
| 7 | Vehicle already beyond speed sensors | 3/3 passed |
| 8 | Vehicle beyond speed sensors voluntarily stopped | 3/3 passed |

</details>

All 24 final integrated trials passed in the controlled miniature environment. These results demonstrate prototype functionality, **not verified real-world road safety**.

## Limitations & What's Next

PASS currently monitors one approaching vehicle at a time and has not been tested on public roads. It does not identify vehicles, enforce traffic laws, or physically stop vehicles. Future improvements proposed in the study include:

- Multi-vehicle tracking with independent timestamps or an ESP32.
- Continuous ETA recalculation and more accurate speed sensing.
- Violation logging and a potential monitoring website.
- Broader testing under varied lighting and traffic conditions, followed by authorized real-world evaluation.

## Project Team

| BS Computer Science — CS-2105 | |
| :--- | :--- |
| Beverly Rose T. Buendia | Liam Keiji P. Buendia |
| Mary Yvonne C. Carandang | John Kristian Shine D. Carro |
| Chris David L. Dalisay | Angelo N. De Castro |
| Mark Joseph P. Holgado | Cyv F. Ramos |
| Kassandra F. Silagan | |

**Course facilitator:** Mrs. Baby Karen L. Mendoza  
**Institution:** Batangas State University – The National Engineering University, Alangilan Campus

---

<div align="center">

**Detect. Evaluate. Alert. Protect.**

*Engineering awareness into every crossing.*

</div>
