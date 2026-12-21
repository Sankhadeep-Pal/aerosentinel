# AeroSentinel: Active Predictive Volatile Gas Sentinel with Dual-Actuation Isolation and Real-Time MQTT Edge Gateway

![AeroSentinel Banner](assets/Banner.jpeg)

[![GitHub License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Hardware](https://img.shields.io/badge/Hardware-Arduino%20Uno%20%7C%20ESP8266-orange.svg)](#system-architecture)
[![Software](https://img.shields.io/badge/Stack-MERN%20%7C%20MQTT-brightgreen.svg)](#software--gateway-architecture)
[![Status](https://img.shields.io/badge/Status-Fully%20Built%20%26%20Tested-success.svg)](#proposed-outcome)

---

## 📌 Problem Statement

Toxic and explosive gas leaks escalate from minor anomalies to lethal concentrations within minutes. Current domestic and industrial safety systems suffer from three critical engineering flaws:

- **Undefined Threat Modeling:** Commercial detectors frequently obscure their physical limitations, implying universal safety. A single sensor cannot detect non-reactive asphyxiants and heavy metal particulates simultaneously.
- **Spatial Blindness:** Standard detectors fail to account for basic fluid dynamics—missing lighter-than-air gases (methane, smoke) pooling at ceilings and heavier-than-air gases (LPG) sinking to floors until the entire room reaches toxic saturation.
- **Reactive Architecture:** Most systems act merely as threshold buzzers, waiting for a hazardous state rather than predicting it. Furthermore, modern alarms rely entirely on external Wi-Fi, rendering them inert during power and network outages.

---

## 💡 Project Idea & The Solution

**AeroSentinel** is a fully autonomous, offline-first, multi-zone sentinel that actively aspirates air, predicts hazard trajectories mathematically at the edge, and physically isolates the threat, made by Team AeroForge.

By executing a distributed, multi-microcontroller architecture utilizing multi-hardware sensor fusion, it brings industrial safety mechanics to vulnerable households and small factories. Rather than attempting universal gas detection, AeroSentinel is strictly engineered to neutralize the most statistically probable threats: **volatile reactive hydrocarbons and combustible fire hazards** (LPG, methane, ammonia, carbon monoxide, and solvent fumes).

---

## 🛠️ System Architecture

![System Flowchart](assets/flowChart.png)

### 1. Multi-Zone Active Aspiration (Fluid Dynamics)

- **Active Air Column Blending:** A micro air pump draws air through a detachable plastic T-splitter and silicone tubing. One tube routes to the ceiling (capturing rising methane and smoke), and the other routes to the floor (capturing sinking LPG and butane).
- **Baffled Chamber:** Blended air is pulled into a custom baffled chamber over the gas sensors without direct wind causing thermal shock to their internal heaters.

### 2. Core Predictive Architecture (Edge Computing)

- **SRAM Ring Buffer:** The Arduino Uno maintains a continuous 60-second ring buffer in its SRAM, computing the rate of gas accumulation derivative (`dPPM/dt`) every second.
- **Autonomous Lockdown:** If the projected slope breaches a hazard threshold within a 5-minute window, the system triggers a lockdown autonomously with zero network packets required.

### 3. Targeted Sensor Fusion (Combustion & VOCs)

- **Dual-Sensor Logic:** Pairs a broad-spectrum **MQ-135** sensor (monitoring volatile organic compounds) with an **MQ-2** sensor (tuned for combustible gases and smoke), dynamically stabilized using environmental temperature/humidity readings via I2C (BMP280 / DHT11).
- **Anomaly Filtering:** The Arduino processes both analog registers simultaneously to mathematically filter out harmless, transient anomalies from sustained, catastrophic combustion or explosive leaks.

### 4. Fail-Safe Dual-Actuation (Universal Control Matrix)

- **Bitwise `PORTB` Trigger:** Upon predicting a hazard, the Arduino executes a single-cycle bitwise `PORTB` manipulation to simultaneously fire a 2-channel relay matrix:
    - **Port 1 (Exhaust Fan — NO):** Supplies trigger voltage to external exhaust fans to actively purge contaminated air.
    - **Port 2 (Solenoid Valve — Fail-Safe Closed):** Cuts holding voltage to the normally-closed solenoid gas valve, forcing its internal spring to snap the gas source shut.
- **Manual Override:** A physical DPDT wall switch routes power directly to the fan while physically breaking the relay circuit to the valve. An opto-isolated feedback line tells the Arduino to pause automated cycling, ensuring human operators retain mechanical supremacy.

### 5. Software & Gateway Architecture (Real-Time MQTT)

- **Dedicated Edge Gateway:** The ESP8266 is powered via an AMS1117-3.3V regulator and receives pre-calculated telemetry (`Raw ADC`, `PPM`, `dPPM/dt`, `System State`, `Valve State`) from the Arduino over a logic-level shifted custom UART protocol.
- **Concurrent Multi-Node Visibility:** The ESP8266 translates local UART data into lightweight MQTT payloads. Because MQTT uses an asynchronous publish/subscribe model, the centralized MERN-stack web dashboard can subscribe to hundreds of independent sentinel nodes concurrently without blocking the local microcontroller's life-safety loops.

---

## 📸 Dashboard Screenshots

<p align="center">
    <img src="./assets/websiteSS1.jpeg" alt="Website Screenshot 1" width="45%">
    <img src="./assets/websiteSS2.jpeg" alt="Website Screenshot 2" width="45%">
</p>

---

## 💰 Expense Chart & Bill of Materials

> **Note:** Components not listed in the expense tracker below (such as Arduino Uno, ESP8266 listed in [`assets/componentList.txt`](assets/componentList.txt)) were already available/owned.

| Component Name                                            | Category / Purpose            | Acquisition Status | Cost (INR) |
| :-------------------------------------------------------- | :---------------------------- | :----------------: | :--------: |
| MQ-135 Gas Sensor Module                                  | Gas Sensing (Air Quality)     |      PROCURED      |    ₹150    |
| MQ-2 Gas Sensor Module                                    | Gas Sensing (Combustible)     |      PROCURED      |    ₹150    |
| DHT11 Sensor Module                                       | Environmental Calibration     |      PROCURED      |    ₹50     |
| Female Barrel Jack Port                                   | Connection                    |      PROCURED      |    ₹20     |
| BMP280 Sensor Module (I2C)                                | Environmental Calibration     |      PROCURED      |    ₹70     |
| 12V DC Air Pump                                           | Active Aspiration             |      PROCURED      |    ₹250    |
| Silicone Aquarium Tubing (4–6 mm ID)                      | Multi-Zone Manifold           |      PROCURED      |    ₹30     |
| Plastic T-Splitter / Y-Connector                          | Pneumatics / Splitter         |      PROCURED      |    ₹20     |
| 5V DC Main Power Supply (5V / 2A–3A Adapter)              | Main Power Supply             |      PROCURED      |     ₹0     |
| AMS1117-3.3V Voltage Regulator Module                     | Voltage Regulation            |      PROCURED      |    ₹50     |
| 100µF & 10µF Electrolytic Capacitors                      | Power Filtering               |      PROCURED      |    ₹20     |
| 2-Channel 5V Relay Module (Opto-isolated)                 | Dual Actuation                |      PROCURED      |    ₹100    |
| 12V DC Normally Closed (NC) Solenoid Gas Valve            | Flow Control Actuation        |      PROCURED      |    ₹200    |
| 12V / 5V DC Exhaust / Ventilation Fan                     | Exhaust Actuation             |      PROCURED      |    ₹100    |
| DPDT (Double Pole Double Throw) Switch                    | Power & Circuit Switching     |      PROCURED      |    ₹100    |
| Optocoupler (PC817 or similar)                            | Signal Isolation              |      PROCURED      |     ₹5     |
| 0.96-inch I2C OLED Display (SSD1306)                      | Local UI                      |      PROCURED      |    ₹200    |
| 1N4007 / 1N4148 Flyback Diodes                            | Inductive Kickback Protection |      PROCURED      |     ₹5     |
| Logic Level Shifter (4-Channel Bi-directional 5V to 3.3V) | Logic Level Conversion        |      PROCURED      |    ₹50     |
| Hot Glue Gun Stick                                        | Assembly & Prototyping        |      PROCURED      |    ₹36     |
| Breadboard                                                | Circuit Prototyping           |      PROCURED      |    ₹60     |
| Copper Wire                                               | Wiring & Interconnect         |      PROCURED      |    ₹50     |
| 12V Power Supply                                          | Power                         |      PROCURED      |    ₹300    |
| L7805 Converter & TIP122 MOSFET                           | Power Management              |      PROCURED      |    ₹25     |
| **Total**                                                 |                               |                    | **₹2,041** |

---

## 📎 Documentation & Demo Media

- **Abstract:** [`assets/abstract.pdf`](assets/abstract.pdf)
- **Presentation Deck:** [`assets/AeroSentinel_Presentation.pdf`](assets/AeroSentinel_Presentation.pdf)
- **Full Component List:** [`assets/componentList.txt`](assets/componentList.txt)
- **Demo Videos:**
    - [Demo Video 1](assets/video1.mp4)
    - [Demo Video 2](assets/video2.mp4)
    - [Demo Video 3](assets/video3.mp4)

---

## 🎯 Proposed Outcome

- **Active Disaster Prevention:** Shifts the safety paradigm from passive evacuation alarms to active threat neutralization by predicting leaks, purging air, and cutting the gas supply at the source.
- **Defined Threat Mitigation:** Openly defines its operational boundary—targeting volatile reactive hydrocarbons and combustible fire threats via hardware sensor fusion.
- **Democratization of Industrial Safety:** Demonstrates that active fluid dynamics, edge predictive calculus, and concurrent multi-node MQTT topologies can be engineered on accessible microcontrollers for both factories and households.

---

## 📜 Project Context & Archive Note

This project was fully built and demonstrated live on stage. Although it was not shortlisted for the final round, this repository serves as a complete archive of the hardware design, edge-computing firmware, MQTT infrastructure, and full-stack dashboard.
