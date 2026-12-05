# V01-TECH

An automated rotational viscometer designed for viscosity measurement,
sample classification, industrial automation, and remote monitoring.

## Architecture

| Component | Description |
| --- | --- |
| Central ESP32 | System coordination, motion control, HMI, and process automation. |
| Viscometer ESP32 | Motor control, signal acquisition, calibration, PID, and viscosity measurement. |
| IoT Extension ESP32 | PLC communication, peripheral control, and classification servos. |
| Vision ESP32-S3 | Computer vision for storage occupancy and live video streaming. |
| Cloud | Backend and frontend for remote monitoring. |
| HMI | Nextion touchscreen interface for local operation. |

The system integrates Bluetooth Classic, ESP-NOW, UART, USB serial,
Wi-Fi, and WebSockets to coordinate its distributed architecture.

## Operating Modes

- **Manual:** Independent control of system components.
- **Automatic:** Single-cycle and interlocked sample processing.
- **Remote:** Real-time video monitoring through the web platform.
- **LabVIEW:** Instrumentation, PID control, and automated operation.

## Technologies

ESP32 · ESP32-S3 · ESP-IDF · PlatformIO · C/C++ · Arduino · OpenPLC ·
Nextion · LabVIEW · TypeScript · React · Node.js

## Team

**Team 3 — Equipo Buena Maravilla Onda Dinamita Escuadrón Lobo**

- Arturo César Morales Montaño
- José Daniel Elvira Xolo
- Patricio Espinosa Bellido
- Víctor René Villafáñez Bárcena

Tecnológico de Monterrey | Mechatronics Engineering | 2026
