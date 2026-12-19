# SafeRise: IoT-Integrated Smart Balcony Barrier System

**[Open the interactive project page](https://minhhaidao29.github.io/SafeRise-Smart-Balcony-Barrier/)**

![MCU](https://img.shields.io/badge/MCU-ESP32--S%20%26%20ATmega328P-00599C?style=flat-square)
![PCB](https://img.shields.io/badge/PCB-Altium%20Designer%2021-A5915F?style=flat-square)
![Connectivity](https://img.shields.io/badge/Connectivity-ESP--NOW%20%7C%204G%20SMS%20%7C%20E--Ra%20IoT-2E7D32?style=flat-square)

**SafeRise** is an automated, IoT-enabled balcony safety system designed to resolve a core dilemma of high-rise apartment living: preventing accidental falls and weather damage during daily use while guaranteeing an unobstructed emergency escape route during a fire.

> **Competition:** Ho Chi Minh City Science and Engineering Fair (2026–2027) — *Embedded Systems*  
> **Authors:** Dao Minh Hai, Nguyen Tien Minh  
> **School:** Le Quy Don High School for the Gifted

---

## Demo Video

[![Watch the SafeRise Demo](assets/prototype_photo.jpg)](https://youtu.be/wnO17yXPGJI)

**[Watch Full System Demonstration on YouTube](https://youtu.be/wnO17yXPGJI)**

---

## Problem & Solution

Conventional balcony safety fixtures (such as fixed steel cages or static nets) protect children from falling, but they become lethal obstacles that block evacuation and rescue access during apartment fires.

**SafeRise** replaces static barriers with a motorized, sensor-driven barrier governed by a **fire-priority state machine**:
* **Active Fall & Weather Protection:** Automatically deploys the barrier when a person approaches within 10 cm of the railing, or upon detecting rain, or strong winds (> 10 m/s).
* **Absolute Fire-Escape Priority:** Immediately overrides all other conditions to retract the barrier flush with the floor when smoke, flame, or an adjacent fire alert is detected.
* **Offline Resilience:** Maintains operation during power outages and Wi-Fi disruptions via an automatic **Lithium UPS backup** and a **4G cellular module (SIM EG800K)** for emergency SMS alerts.
* **Zero-Internet Inter-Apartment Alerting:** Uses the **ESP-NOW** protocol to link neighboring fire-detection nodes, triggering early evacuation alerts before fire spreads.

---

## System Architecture

![System Block Diagram](assets/system_block_diagram.png)

### Dual-MCU & Multi-Node Communication
1. **Arduino Nano (ATmega328P):** Handles real-time analog/digital sensor acquisition (HC-SR04 ultrasonic, MQ-2 smoke, flame, rain, anemometer), 20x4 I2C LCD telemetry, DS3231 RTC timestamping, local 12V siren activation, and 4G SMS dispatch via AT commands (`SIM EG800K`).
2. **ESP32-S (Main Controller):** Communicates with the Nano over UART (9600 baud), interfaces with the 24 GHz mmWave Radar (`HLK-LD2410B`), executes the priority state machine to drive the dual-servo barrier via LEDC PWM, syncs real-time telemetry and remote controls with **E-Ra IoT**, and exchanges fire alerts over **ESP-NOW**.
3. **ESP32 Fire Node (Secondary Unit):** Deployed in adjacent rooms or neighboring apartments with flame, MQ-2, and MQ-135 sensors. Automatically scans and synchronizes with the main router's Wi-Fi channel to broadcast low-latency ESP-NOW fire alerts without internet dependency.

---

## Experimental Results

All scenarios were validated across **20 repeated trials** on the physical prototype:

| Test Scenario | Metric | Measured Result |
| :--- | :--- | :--- |
| **Dual-Verification Child Detection** (Radar + Ultrasonic < 10 cm) | Detection Accuracy | **95%** (19/20 trials) |
| **Barrier Deployment** (Fall Prevention / Rain / Wind > 12 m/s) | Response Time | **2.8 s** (with 85 dB alarm) |
| **Emergency Fire-Escape Retraction** (Smoke / Flame Override) | Response Time | **2.1 s** |
| **Inter-Apartment Fire Alert** (ESP-NOW, Offline) | Transmission Latency | **0.8 s** |
| **Emergency 4G SMS Alert** (SIM EG800K, Offline) | Delivery Time | **3.4 s** |
| **Continuous System Stability Test** | Uptime / Crashes | **48 hours** / **0 crashes** |

![System Response Time Chart](assets/response_time_chart.png)

---

## Hardware & PCB Design

The custom control board was designed in **Altium Designer 21** to integrate the dual-MCU module, motor driver, power regulation, and sensor headers while minimizing signal interference.

| 2D PCB Layout | 3D PCB Render |
| :---: | :---: |
| ![PCB 2D](hardware/pcb_2d_layout.png) | ![PCB 3D](hardware/pcb_3d_render.png) |

The Altium Designer source project for PCB Rev A (project, schematic and PCB layout) is included in `hardware/saferise_altium_reva.zip`.

---

## Engineering Challenges & Iterations

* **Eliminating False Alarms:** Early tests using a standalone ultrasonic sensor suffered from environmental noise (wind gusts and passing vehicles). Integrating a **24 GHz mmWave Radar (HLK-LD2410B)** for dual-verification (human presence *AND* distance < 10 cm) resolved false triggers while maintaining 95% accuracy.
* **Resolving 3D-Printed Gear Jamming:** During high-frequency stress testing, surface friction on 3D-printed structural ribs caused servo overload. Sanding the contact surfaces and lubricating the gear train eliminated jamming (0/20 jams) and reduced retraction time from 3.5 s to 2.1 s.
* **ESP-NOW Channel Synchronization:** The secondary fire node initially failed to pair when the main router dynamically switched Wi-Fi channels. Implementing an automated periodic Wi-Fi channel scanner on the secondary node ensured reliable reconnection without internet dependency.

---

## Prototype Status and Next Version

SafeRise is a working prototype that proves the concept at desktop scale. It is not a certified safety product. These are its known limits and what the next version would change.

* **Detection:** Radar and ultrasonic sensing detect that a person is near the railing, not their age, and the 10 cm trigger is tuned for the model. A full-size balcony needs a wider sensing zone and a faster panel.
* **Power:** The Li-ion backup covers short outages only. The next version needs a larger battery pack with protection circuits and a measured power budget.
* **Wireless alerts:** ESP-NOW messages between apartments are not encrypted yet. The next version adds encryption and authentication.
* **Weather:** The sensors and enclosure are not fully waterproofed, and wind load on the panel is not calculated yet. A production version needs waterproof sensors, an IP65-rated enclosure and a wind-load design.

## Repository Structure

```text
SafeRise-Smart-Balcony-Barrier/
├── firmware/
│   ├── esp32_main/          # Main ESP32-S controller (E-Ra IoT, Radar, Servo, ESP-NOW)
│   ├── esp32_fire_node/     # Secondary ESP32 fire-detection node (ESP-NOW)
│   └── arduino_nano/        # ATmega328P sensor hub, LCD, RTC, and 4G SIM EG800K
├── hardware/                # Altium 2D/3D PCB renders and Rev A source project
├── docs/                    # Original competition report, poster, and research logbook
└── assets/                  # Block diagram, experimental charts, and prototype media
```
