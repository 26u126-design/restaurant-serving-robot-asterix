# Restaurant Serving Robot (ESP32 + Phone Web UI + Twin Simulator)

Complete hardware prototype firmware, embedded phone web control interface, and interactive browser-based digital twin simulator for **Problem Statement 3: Restaurant Serving Robot**.

## Project Structure
- `firmware/` — ESP32 Arduino/PlatformIO firmware (`firmware.ino`, `src/main.cpp`, `src/hal_esp32.cpp`, `src/web_server.cpp`, `include/pins.h`, `include/web_ui_generated.h`, and portable C++17 `lib/robot_core/`).
- `web/phone/` — Standalone phone-accessible control UI (`index.html`, `styles.css`, `app.js`) bundled into `firmware/include/web_ui_generated.h` via `scripts/build_web_header.mjs`.
- `web/simulator/` — Interactive browser-based visualization & physics/FSM simulator (`index.html`, `styles.css`, `app.js`, `renderer.js`, `robot_fsm.js`, `sim_engine.js`).
- `tests/` — Unit tests (`tests/fsm/fsm.test.mjs`) and Edge CDP E2E test suites (`tests/e2e/run_e2e.mjs`).

## Hardware & Electrical Scope
- **Controller & Motors:** ESP32 DevKit + L9110S dual motor driver (`PWMA1=25`, `PWMA2=26`, `PWMB1=32`, `PWMB2=33`) driving a 2WD BO-motor chassis.
- **Line Sensors:** 2 IR sensors (`IR_LEFT=34`, `IR_RIGHT=35`, ESP32 input-only GPIOs) spaced ~2 cm apart straddling the black tape. Both sensors detecting black simultaneously marks a table/station cross-line (`500 ms` debounce).
- **Ultrasonic Sensor:** HC-SR04 (`TRIG_PIN=18`, `ECHO_PIN=19`). **Important:** Use a resistor voltage divider on `ECHO_PIN` to step 5V down to 3.3V for ESP32 GPIO safety.
- **Tray Switch & Signals:** Push switch under tray (`TRAY_SWITCH=23`, `INPUT_PULLUP`: `LOW` = loaded, `HIGH` = lifted), active buzzer (`BUZZER=21`), onboard LED (`STATUS_LED=2`).
- **Power:** 9V battery through a main on/off switch feeding the L9110S motor driver and ESP32 `VIN`, with all grounds tied together.

## Running the Simulator & Tests
1. **FSM Unit Tests:**
   ```bash
   node tests/fsm/fsm.test.mjs
   ```
2. **Full E2E Browser & Firmware Suite:**
   ```bash
   node tests/e2e/run_e2e.mjs
   ```
3. **Interactive Simulator:** Serve the repo with any static server (e.g., `npx serve .` or `python -m http.server 8080`) and open `/web/simulator/index.html`.
4. **Rebuild Embedded Phone UI Header:**
   ```bash
   node scripts/build_web_header.mjs
   ```
