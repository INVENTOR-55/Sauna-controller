# 3-Phase Electric Sauna Controller (ESP32-S3)

Custom replacement controller for a **3-phase electric sauna heater** built on an **ESP32-S3** microcontroller (programmed in Arduino IDE), designed as a replacement for an **M&S S150** controller whose original operation was not intuitive. It combines local control via a **16x2 I2C LCD display and rotary encoder**, a **web interface**, and smart home integration over **MQTT (including Home Assistant MQTT Discovery)** and **ArduinoOTA**. A full Czech user manual is available in [`czech_manual_sauna_controller.pdf`](czech_manual_sauna_controller.pdf).

> **Safety Notice:** Controlling 3-phase sauna heaters and power contactors involves hazardous mains / three-phase voltage. Build and wire the system only with proper electrical qualifications, appropriate overcurrent protection, a residual-current device (RCD), safe isolation, and compliance with local electrical standards. The author assumes no responsibility for damage caused by improper wiring or use.

---

## Documentation

* [`czech_manual_sauna_controller.pdf`](czech_manual_sauna_controller.pdf) – Detailed Czech manual in the repository root covering operation, menus, settings, and usage.

---

## Gallery

Images stored in `images/` and displayed directly below:

* `images/00.jpg` – Finished unit
* `images/01.jpg` – Internal electronics and wiring
* `images/02.jpg` – Web interface

![Finished unit](images/00.jpg)

![Internal electronics and wiring](images/01.jpg)

![Web interface](images/02.jpg)

---

## Key Features

### Replacement for M&S S150
* Built to replace an **M&S S150** sauna controller because its original control interface was not intuitive.
* Offers clear status feedback, straightforward target temperature and runtime adjustment, structured basic and advanced menus, and a simple web interface for everyday use.

### Dual-Core ESP32-S3 Architecture
* **Core 1 (`loop`):** sauna state machine, safety checks, power regulation, relay control, temperature sensing, 16x2 LCD + rotary encoder UI, and NVS configuration storage.
* **Core 0 (`netTask`):** Wi-Fi management, NTP time sync, web server, MQTT client (with Home Assistant Discovery), and ArduinoOTA without blocking real-time control.

### 3-Phase Heater Control & Regulation Modes
Drives **3 phase contactor relays** and a **sauna light relay** (including light blink notifications when ready or when a timer finishes):
* **All On (`REG_ALL`)** – switches all active phases based on temperature error.
* **Staged (`REG_STAGED`)** – steps phases with configurable inter-stage delay, minimum contactor on/off times (`minOnSec`, `minOffSec`), and optional lead-phase rotation (`phaseRotate`).
* **Hold (`REG_HOLD`)** – switches to a configured number of hold phases (`1` or `2`) once target temperature is reached.

### Hardware & Software Safety Protection
* **Two thermal fuses in series on the relay supply:** relay power is routed through **two thermal fuses wired in series**—one placed **near the heater** and the other **near the temperature sensor**. If either location overheats, the thermal fuse opens the supply path and **disconnects the relays**, preventing further heating output.
* **Software safety monitoring:**
  * Hard over-temperature cutoff (`HARD_MAX_TEMP_C`) latching into fault state (`ST_FAULT`).
  * Configurable soft temperature limit (`maxTemp`) with heater inhibit/recovery hysteresis.
  * Sensor open, short, and out-of-range detection.
  * No-temperature-rise detection (`FAULT_NO_RISE`) when heating is active without expected temperature increase.
  * Manual and scheduled run-time limits plus an auto-start ban option (`autoStartBan`).

### Sensor Support & Custom Calibration Table
* Supports **NTC**, **PT1000**, **KTY81-110**, and **Custom** sensors.
* **Custom calibration table (temperature ↔ resistance):** stores up to `CUSTOM_MAX_POINTS` (200 by default) ordered points in NVS with $\ln(R)$ linear interpolation between points and extrapolation outside the table. Points can be added, edited, deleted, or bulk-imported from both the LCD menu and the web UI.
* Includes software **offset** and **gain** calibration parameters.

### Local UI, Web UI, MQTT & Home Assistant
* **LCD + Rotary Encoder:** quick target temperature adjustment on the main screen, basic/advanced menus, 6-page diagnostics view, Wi-Fi SSID/password text editor, custom sensor calibration editor, and configurable LCD backlight timeout/wake/blink behavior.
* **Web UI:** main control view (live state, temperature, remaining time, start/stop, light toggle, target temperature, heating duration with quick presets) plus advanced settings, diagnostics, sensor calibration, and config backup/restore/reset/reboot/NTP actions.
* **MQTT & Home Assistant:** publishes state JSON, subscribes to commands (`heat`, `light`, `target`, `ack`), and supports Home Assistant MQTT Discovery.

---

## Pinout & Wiring (ESP32-S3)

* **I2C Bus (16x2 LCD):** `SDA = GPIO8`, `SCL = GPIO9` (`0x3F` or `0x27`).
* **Rotary Encoder:** `CLK (A) = GPIO10`, `DT (B) = GPIO11`, `SW = GPIO12` (internal pull-ups).
* **Phase Relays 1–3:** `GPIO4`, `GPIO5`, `GPIO6` (default active level `LOW`, configurable in code).
* **Light Relay:** `GPIO13`.
* **Temperature Sensor (ADC1):** `GPIO1` (`ADC1_CH0`, voltage divider `3V3 -> Rref -> [GPIO1] -> sensor -> GND`).
* **Thermal Fuses:** wired **in series** in the relay supply line (one near the heater, one near the temperature sensor).

*(Avoids strapping pins GPIO0/3/45/46, native USB GPIO19/20, UART0 GPIO43/44, and flash/PSRAM pins; keeps temperature sensing on ADC1 to avoid Wi-Fi conflicts.)*

---

## 3D Printed Parts (`3D/`)

The `3D/` folder contains two models from Printables for mounting **30A relays** onto a **DIN rail**:

* `3D/1.stl` – DIN rail mounting part ([1](https://www.printables.com/model/922401-ender-3-ng-v12-corexy-conversion/files))
* `3D/2.step` – DIN rail mount bracket for a relay ([2](https://www.printables.com/model/1345448-ender-3-ng-v12-din-mount-bracket-for-hiletgo-3-01/files))

---

## Building & Flashing in Arduino IDE

1. Install **ESP32** board support in Arduino IDE (including ESP32-S3).
2. Install required libraries:
   * **PubSubClient** (Nick O'Leary)
   * **LiquidCrystal I2C** (Frank de Brabander / Marco Schwartz)
3. Select board **ESP32S3 Dev Module** and a **Partition Scheme** with OTA support (e.g., *Default 4MB with spiffs*).
4. Flash the sketch to the ESP32-S3.
5. Open the web UI via the device IP address or `http://sauna.local` (mDNS) to configure Wi-Fi, optional MQTT, and **change the default ArduinoOTA password** (`"sauna"`).
