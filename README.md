# ⚡ Spark 1 — ESP32 Drone Receiver Firmware

> Custom ESP32 firmware that bridges a WiFi-connected Android app to a Betaflight flight controller via SBUS protocol, with MSP telemetry and autonomous failsafe.

[![Platform](https://img.shields.io/badge/Platform-ESP32-blue?logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Protocol](https://img.shields.io/badge/SBUS-Flight_Control-orange)](https://en.wikipedia.org/wiki/S.BUS)
[![Protocol](https://img.shields.io/badge/MSP-Telemetry-green)](http://www.multiwii.com/wiki/?title=Multiwii_Serial_Protocol)
[![IDE](https://img.shields.io/badge/IDE-Arduino-00979d?logo=arduino&logoColor=white)](https://www.arduino.cc/)

---

## 🎯 Overview

This firmware runs on an **ESP32** microcontroller and acts as the communication bridge between the [Spark 1 Controller App](https://github.com/Rayees1234/Spark-1-Controller) (Android) and a **Betaflight-based flight controller**.

```
┌─────────────────┐     WiFi AP      ┌──────────────────┐     SBUS      ┌─────────────────┐
│   Android App   │◄────────────────►│   ESP32 (this)   │──────────────►│ Flight Controller│
│   (WebSocket)   │  192.168.4.1     │                  │               │ (Betaflight)     │
│                 │                  │  • WiFi AP       │◄──────────────│                  │
│                 │◄─── Telemetry ───│  • SBUS Gen      │    MSP        │  • Motor control │
│                 │   (battery, etc) │  • MSP Parser    │  Telemetry    │  • PID loops     │
│                 │                  │  • State Machine │               │  • Sensors       │
│                 │                  │  • Failsafe      │               │  • Battery ADC   │
└─────────────────┘                  └──────────────────┘               └─────────────────┘
```

---

## ✨ Features (v3.4 ENHANCED — Latest)

| Feature | Description |
|---------|-------------|
| **WiFi Access Point** | Creates `DroneAP` network for direct phone-to-drone connection |
| **WebSocket Server** | Real-time bidirectional communication with sub-50ms latency |
| **SBUS Output** | Generates 16-channel SBUS signal for Betaflight FC |
| **MSP Telemetry** | Reads battery voltage, cell count from FC via MSP protocol |
| **State Machine** | `NORMAL` → `AUTO_LANDING` → `LANDED` → `FAILSAFE` states |
| **Failsafe System** | Auto-landing on signal loss with throttle ramp-down |
| **Watchdog Timer** | 10-second WDT auto-restart if firmware freezes |
| **MSP Handshake** | Automatic MSP connection with retry and auto-restart |
| **Battery ADC** | Direct voltage reading via GPIO 34 voltage divider |

---

## 🔌 Wiring Diagram

```
ESP32                          Flight Controller (Betaflight)
┌──────────┐                   ┌──────────────────┐
│ GPIO 17  │───── SBUS ──────►│ UART RX (SBUS)   │
│ (TX2)    │                   │                  │
│          │                   │                  │
│ GPIO 16  │◄─── MSP TX ──────│ UART3 TX         │
│ (RX1)    │                   │                  │
│          │                   │                  │
│ GPIO 4   │───── MSP RX ────►│ UART3 RX         │
│ (TX1)    │                   │                  │
│          │                   │                  │
│ GPIO 34  │◄─── Voltage ──────│ Battery (via     │
│ (ADC)    │     Divider       │  voltage divider)│
│          │                   │                  │
│ GND      │─────────────────── │ GND              │
└──────────┘                   └──────────────────┘
```

---

## 📁 Project Structure

```
ESP32_Firmware/
├── Spark1_Receiver_v3.4_ENHANCED/     ← 🔥 Latest firmware (USE THIS)
│   └── Spark1_Receiver_v3.4_ENHANCED.ino
├── Spark1_Receiver_v3.3_STATE_MACHINE/
├── Spark1_Receiver_v3.2_FIXED.ino
├── Spark1_Receiver_v3.1_STABLE.ino
├── Spark1_Receiver_v3.0_MERGED.ino
├── Spark1_Receiver_v2.2_FINAL.ino
├── Spark1_Receiver_v2.1_FIXED/
├── Betaflight configs & test codes
└── README.md
```

---

## 🚀 Getting Started

### Prerequisites
- [Arduino IDE](https://www.arduino.cc/en/software) 2.0+
- ESP32 Board Package (`esp32` by Espressif in Board Manager)
- Libraries: `ArduinoJson`, `ESPAsyncWebServer`, `AsyncTCP`

### Flash the Firmware
1. Open `Spark1_Receiver_v3.4_ENHANCED/Spark1_Receiver_v3.4_ENHANCED.ino` in Arduino IDE
2. Select board: **ESP32 Dev Module**
3. Set upload speed: **115200**
4. Click **Upload**

### Betaflight Configuration
```
# Enable SBUS on UART2
serial 1 64 115200 57600 0 115200

# Enable MSP on UART3
serial 2 1 115200 57600 0 115200

# Verify battery ADC
set battery_meter = ADC
set vbat_scale = 110
```

---

## 📊 Version History

| Version | Key Changes |
|---------|-------------|
| **v3.4 ENHANCED** | Watchdog timer, bidirectional MSP, auto-restart |
| **v3.3 STATE MACHINE** | Flight state machine (Normal/Landing/Failsafe) |
| **v3.2 FIXED** | MSP telemetry parsing fixes |
| **v3.1 STABLE** | Stable SBUS + battery failsafe |
| **v3.0 MERGED** | WebSocket + SBUS merged codebase |
| **v2.2 FINAL** | RemoteXY + MSP protocol |
| **v2.1 FIXED** | Initial WiFi + SBUS implementation |

---

## 🛠️ Tech Stack

- **MCU**: ESP32 (Dual-core 240MHz, WiFi + BT)
- **Language**: C++ (Arduino framework)
- **Protocols**: SBUS, MSP (MultiWii Serial Protocol), WebSocket
- **FC Integration**: Betaflight 4.5.x via UART

---

## 📜 License

MIT License

## 👨‍💻 Author

**Rayees** — Part of the [Spark 1 Drone Project](https://github.com/Rayees1234/Spark-1-Controller)
