# Blinds Controller + TFT Touchscreen — Wiring & Setup Guide

## Overview

This migrates the stepper motor off the SPI bus (D5/D6/D7) and onto TX/RX/D3, freeing the SPI bus for an ILI9341 display with XPT2046 touch. A backlight transistor on D4 gives the screen a sleep/wake feature. Serial debug is replaced by Telnet on port 23.

---

## 1. Complete Pin Map

| NodeMCU | GPIO | New Function               | Old Function         |
|---------|------|----------------------------|----------------------|
| **D0**  | 16   | Display **DC**             | —                    |
| **D1**  |  5   | Display **CS**             | WiFi reset button    |
| **D2**  |  4   | TMC2209 UART *(unchanged)* | TMC2209 UART         |
| **D3**  |  0   | Stepper **ENABLE**         | —                    |
| **D4**  |  2   | TFT **Backlight** (PNP)    | —                    |
| **D5**  | 14   | SPI **CLK** (shared)       | Stepper Enable       |
| **D6**  | 12   | SPI **MISO** (shared)      | Stepper Dir          |
| **D7**  | 13   | SPI **MOSI** (shared)      | Stepper Step         |
| **D8**  | 15   | Touch **CS** (XPT2046)     | —                    |
| **TX**  |  1   | Stepper **STEP**           | USB Serial TX        |
| **RX**  |  3   | Stepper **DIR**            | USB Serial RX        |

**Removed:** D1 as WiFi-reset button (replaced by `POST /wifi-reset` HTTP endpoint).
**Sacrificed:** USB Serial (replaced by Telnet debug on port 23).

---

## 2. Wiring — TFT Display Module to NodeMCU

Refer to the pin header on the left side of the display PCB (the side opposite the SD-card slot).

| Display Pin  | Connects To               | Notes                                    |
|--------------|---------------------------|------------------------------------------|
| **VCC**      | NodeMCU **3V3**           | Module has on-board 3.3 V regulator on some boards — check yours. If it has a **VIN/5V** label, use the NodeMCU **VIN** pin instead. |
| **GND**      | NodeMCU **GND**           |                                          |
| **CS**       | NodeMCU **D1** (GPIO 5)   | Display chip-select                      |
| **RESET**    | NodeMCU **3V3** *(or 10 KΩ to 3V3)* | No GPIO needed — always de-asserted |
| **DC**       | NodeMCU **D0** (GPIO 16)  | Data / command select                    |
| **SDI(MOSI)**| NodeMCU **D7** (GPIO 13)  | Shared SPI bus                           |
| **SCK**      | NodeMCU **D5** (GPIO 14)  | Shared SPI bus                           |
| **LED**      | See backlight circuit below | **Do NOT connect directly to a GPIO**   |
| **SDO(MISO)**| NodeMCU **D6** (GPIO 12)  | Shared SPI bus                           |
| **T_CLK**    | NodeMCU **D5** (GPIO 14)  | Same wire as SCK — shared SPI clock      |
| **T_CS**     | NodeMCU **D8** (GPIO 15)  | Touch chip-select (separate from display)|
| **T_DIN**    | NodeMCU **D7** (GPIO 13)  | Same wire as SDI — shared SPI MOSI       |
| **T_DO**     | NodeMCU **D6** (GPIO 12)  | Same wire as SDO — shared SPI MISO       |
| **T_IRQ**    | *Not connected*           | Touch is polled via SPI — IRQ not needed |

**SD-card pins** (right side of the module): leave unconnected.

### Shared SPI wiring tip

The six SPI signals (CLK, MISO, MOSI for both display and touch) are physically the **same three wires**. Many modules already bridge them internally on the PCB (check the traces). If they're already bridged, one wire per signal is enough. If the pins are separate on the header, jumper each pair:

```
SCK   ←→  T_CLK     (both to D5)
SDI   ←→  T_DIN     (both to D7)
SDO   ←→  T_DO      (both to D6)
```

---

## 3. Backlight Circuit (D4 → PNP Transistor → LED)

The display backlight draws 20–40 mA — too much for a bare GPIO. Use a small PNP transistor (BC557, BC327, 2N3906, or similar):

```
                       +3.3 V
                         │
                      Emitter (E)
                         │
  D4 (GPIO2) ──[1KΩ]──┤  Base (B)     PNP  (e.g. BC557)
                         │
                      Collector (C)
                         │
                    Display LED pin
                         │
                       [optional current-limiting resistor]
                         │
                        GND
```

- **D4 LOW**  → PNP turns ON  → backlight ON
- **D4 HIGH** → PNP turns OFF → backlight OFF
- During the ~100 ms ESP8266 boot window, GPIO2 is pulled HIGH (required for normal boot), so the PNP stays OFF and the backlight is dark — this is the safe boot state.

> **Some modules have an on-board transistor** and the LED pin only needs a logic signal. If your backlight works when you connect LED directly to 3.3 V through a 100 Ω resistor and the current draw is < 12 mA, you *may* skip the transistor and drive LED directly from D4 through a 100 Ω resistor. Measure first.

---

## 4. Wiring — TMC2209 Stepper Driver

The TMC2209 wiring is mostly unchanged. Only the **STEP**, **DIR**, and **ENABLE** wires move to new pins.

| TMC2209 Pin | Connects To                   | Notes                            |
|-------------|-------------------------------|----------------------------------|
| **DIR**     | NodeMCU **RX** (GPIO 3)       | ⚠ Was D6 — **must rewire**      |
| **STEP**    | NodeMCU **TX** (GPIO 1)       | ⚠ Was D7 — **must rewire**      |
| **EN**      | NodeMCU **D3** (GPIO 0)       | ⚠ Was D5 — **must rewire**      |
| **PDN/UART**| NodeMCU **D2** (GPIO 4) via 1 KΩ | Unchanged                    |
| **VM**      | Motor power supply (12/24 V)  | Unchanged                        |
| **GND**     | Common ground                 | Unchanged                        |
| **Motor A** | Stepper coil A                | Unchanged                        |
| **Motor B** | Stepper coil B                | Unchanged                        |

---

## 5. Software Setup

### 5a. Install Arduino Libraries

If you don't already have them, install via **Sketch → Include Library → Manage Libraries**:

| Library           | Author / Notes                              |
|-------------------|---------------------------------------------|
| **TFT_eSPI**      | Bodmer — **requires custom User_Setup.h**   |
| WiFiManager       | tzapu                                       |
| ArduinoJson       | Benoît Blanchon (v6+)                       |
| TMCStepper        | teemuatlut                                  |
| SimpleTimer       | —                                           |
| AH_EasyDriver     | —                                           |

### 5b. Install the Custom User_Setup.h

This is the most important step. The TFT_eSPI library reads pin assignments from a header file at **compile time**.

1. Locate the TFT_eSPI library folder. Typical paths:
   - **Windows:** `C:\Users\<you>\Documents\Arduino\libraries\TFT_eSPI\`
   - **macOS:** `~/Documents/Arduino/libraries/TFT_eSPI/`
   - **Linux:** `~/Arduino/libraries/TFT_eSPI/`
2. **Rename** the existing `User_Setup.h` → `User_Setup.h.bak`
3. **Copy** the provided `User_Setup.h` into that folder.
4. Restart the Arduino IDE.

### 5c. Board Settings

- **Board:** "NodeMCU 1.0 (ESP-12E Module)"
- **Flash Size:** 4 MB (FS:2MB OTA:~1019KB)  — needs SPIFFS space for config
- **Upload Speed:** 115200  *(you'll need to temporarily disconnect the STEP wire from TX to upload via USB — see section 6)*

---

## 6. Uploading Firmware

Because **TX and RX are now stepper pins**, the USB-serial bridge can't talk to the ESP8266 while they're connected.

### First upload (via USB)

1. **Disconnect** the wires from **TX** and **RX** on the NodeMCU.
2. Upload the sketch normally via USB.
3. **Reconnect** TX → STEP and RX → DIR.
4. Power-cycle the board.

### Subsequent uploads (via OTA)

Once the board is on WiFi, use **ArduinoOTA**:

1. In the Arduino IDE, go to **Tools → Port** and select the network port (it will show the device hostname, e.g. `bedroom-blinds`).
2. Upload as normal — no need to touch wires.

> **Tip:** If OTA ever fails and you need USB again, just unplug the two stepper wires from TX/RX, upload, and reconnect.

---

## 7. Telnet Debug

With Serial gone, all debug output is available over the network:

```bash
telnet <device-ip-address>
# or on macOS/Linux:
nc <device-ip-address> 23
```

You'll see motor events, touch events, position saves, and a status banner on connect.

---

## 8. Touch Calibration

The sketch includes default calibration values that work for most 2.4" ILI9341 modules. If your touches feel offset:

1. Open the TFT_eSPI example: **File → Examples → TFT_eSPI → Generic → Touch_calibrate**
2. **Temporarily** install the original `User_Setup.h.bak` (but keep the pin definitions from our custom one — just add the calibration example's code).
3. Run the sketch and follow the on-screen prompts (tap the corners).
4. It will print five calibration numbers to Serial. Since we don't have Serial, you can either:
   - Temporarily reconnect TX/RX for this one sketch, or
   - Read the values over Telnet if you add telnet output to the calibration sketch.
5. Replace the `touchCalData` array in the main `.ino` with your values.

---

## 9. WiFi Reset

The physical reset button (was on D1) has been removed. To reset WiFi credentials:

```bash
curl -X POST http://<device-ip>/wifi-reset
```

The device will erase stored credentials and reboot into the **BedroomBlinds_Setup** access-point configuration portal.

---

## 10. Quick Reference — HTTP Endpoints

| Method | Path          | Description                        |
|--------|---------------|------------------------------------|
| GET    | `/state`      | Returns JSON: `current_position`, `new_position`, `moving` |
| POST   | `/target`     | Set target — accepts JSON body with `state`, `value` (0-255), or `position` (absolute) |
| POST   | `/wifi-reset` | Erase WiFi credentials and reboot into config portal |

---

## Wiring Checklist

- [ ] Display VCC → 3V3 (or VIN if module is 5 V tolerant)
- [ ] Display GND → GND
- [ ] Display CS → D1
- [ ] Display RESET → 3V3
- [ ] Display DC → D0
- [ ] Display SDI/MOSI → D7
- [ ] Display SCK → D5
- [ ] Display SDO/MISO → D6
- [ ] Display LED → PNP transistor collector (base via 1 KΩ to D4, emitter to 3.3 V)
- [ ] Touch T_CS → D8
- [ ] Touch T_DIN → D7 (shared with MOSI)
- [ ] Touch T_DO → D6 (shared with MISO)
- [ ] Touch T_CLK → D5 (shared with CLK)
- [ ] Touch T_IRQ → not connected
- [ ] SD card pins → not connected
- [ ] TMC2209 STEP → TX
- [ ] TMC2209 DIR → RX
- [ ] TMC2209 EN → D3
- [ ] TMC2209 PDN/UART → D2 (via 1 KΩ) — unchanged
- [ ] Custom `User_Setup.h` installed in TFT_eSPI library folder
