<div align="center">

# ⚙️ ESP32-S3 Motor Health Monitoring System

**Real-Time Predictive Maintenance, Multi-Sensor Telemetry & Interactive Rotor Diagnostics**

[![Platform](https://img.shields.io/badge/Platform-ESP32--S3-0D1117?style=for-the-badge&logo=espressif&logoColor=E7352C)](https://github.com/LokeshBhavani/Motor-Health-Monitor)
[![Firmware](https://img.shields.io/badge/Firmware-Arduino%20C%2B%2B-0D1117?style=for-the-badge&logo=arduino&logoColor=00979D)](./Motor_health.ino)
[![Dashboard](https://img.shields.io/badge/UI-Embedded%20HTML%2FJS-0D1117?style=for-the-badge&logo=html5&logoColor=00FFFF)](./Sample%20HTML%20Dashboard.html)
[![Live Preview](https://img.shields.io/badge/Live%20Demo-Open%20Dashboard-00FFFF?style=for-the-badge&logo=googlechrome&logoColor=0D1117)](https://htmlpreview.github.io/?https://github.com/LokeshBhavani/Motor-Health-Monitor/blob/main/Sample%20HTML%20Dashboard.html)

</div>

---

### 📌 Overview

An embedded **predictive maintenance and condition monitoring system** built on the **ESP32-S3** for a **12V DC motor**. Instead of relying on external cloud dashboards or separate web servers, the microcontroller hosts a **self-contained, single-file web application** directly from flash memory—streaming live rotational speed, thermal state, and 3-axis vibration telemetry over Wi-Fi to any browser.

---

### ✨ Key Features

* **Multi-Sensor Fusion:** Synchronizes optical/magnetic RPM tracking, digital surface temperature sensing, and high-resolution 3-axis accelerometer vibration measurements in real time.
* **Interactive Rotor Visualizer:** Live animated rotor model that dynamically adjusts its **spin speed** (RPM), **physical shake amplitude** (vibration g-force), and **thermal glow color** (temperature).
* **Composite Health Scoring:** Real-time diagnostic engine that evaluates operating thresholds and classifies motor state into **Healthy**, **Warning**, or **Critical** fault conditions.
* **Live Telemetry Charts:** Smooth, real-time scrolling graphs tracking RPM, Temperature (°C), and X/Y/Z vibration trends.
* **One-Click Diagnostic Exports:** Client-side **CSV raw data logging** and **PDF diagnostic report generation** directly from the embedded web interface—zero internet or backend server required.

---

### 🔌 Hardware Architecture & Wiring

<div align="center">
  <img src="./Connections.png" alt="ESP32-S3 Motor Health Monitor Wiring Diagram" width="85%">
</div>

#### Bill of Materials & ESP32-S3 Pinout

| Component | Function | Interface | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32-S3 DevKit** | Main MCU & Embedded Web Server | Wi-Fi / GPIO | — | Hosts web UI & processes sensor fusion |
| **KY-035 Hall Sensor** | Non-contact Shaft RPM Measurement | Digital Interrupt | `GPIO 4` | Detects neodymium magnet mounted on motor shaft |
| **DS18B20 Sensor** | Motor Casing Thermal Monitoring | 1-Wire Digital | `GPIO 5` | Requires `4.7kΩ` pull-up resistor between DATA & 3.3V |
| **ADXL345 Accelerometer** | 3-Axis Vibration & Imbalance Detection | I2C (`SDA` / `SCL`) | `GPIO 8` / `GPIO 9` | Measures X, Y, Z acceleration & vibration RMS |
| **12V DC Motor** | Monitored Target Load | External 12V Supply | — | Isolated 12V power rail with common GND |

---

### 🖥️ Interactive Web Dashboard

> **[Click here to test the interactive HTML Dashboard live in your browser](https://htmlpreview.github.io/?https://github.com/LokeshBhavani/Motor-Health-Monitor/blob/main/Sample%20HTML%20Dashboard.html)**

* **Zero External Dependencies:** All HTML, CSS, and JavaScript assets are packed directly inside `Motor_health.ino` so the ESP32-S3 serves the complete UI offline in AP or Station mode.
* **Standalone Preview:** `Sample HTML Dashboard.html` lets you inspect and test the UI layout, rotor animations, and report export controls directly on any PC or phone.

---

### 🚀 Getting Started

1. **Install Required Arduino Libraries**
   Open **Arduino IDE** → **Library Manager** and install:
   * `OneWire` & `DallasTemperature` (for DS18B20)
   * `Adafruit ADXL345` & `Adafruit Unified Sensor` (for ADXL345)

2. **Configure Board & Wi-Fi**
   * Select **ESP32S3 Dev Module** under **Tools → Board**.
   * Open `Motor_health.ino` and update your Wi-Fi credentials (or use the built-in Access Point mode).

3. **Flash & Launch**
   * Wire the sensors according to `Connections.png` and upload `Motor_health.ino` to the ESP32-S3.
   * Open Serial Monitor (`115200 baud`) to copy the device IP address and open it in your browser.

---

### 📂 Repository Structure

```text
Motor-Health-Monitor/
├── Motor_health.ino             # Complete ESP32-S3 firmware with embedded web dashboard
├── Sample HTML Dashboard.html   # Standalone browser preview of the telemetry UI
├── Connections.png              # Hardware schematic & GPIO pinout diagram
└── README.md                    # Project documentation
