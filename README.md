# ESP8266 Smart Blinds Controller with Alexa and TFT Touchscreen

ESP8266-based motorized blinds controller with a 2.4" ILI9341 touchscreen UI,
TMC2209 stepper driver, WiFi control via HTTP API, and OTA firmware updates.

> **Note:** This code was built largely for personal use and is not production
> ready. There may be hardcoded values, environment-specific naming, and other
> rough edges, so treat it with a grain of salt: read through it, experiment,
> and adapt it to your setup. We are sharing it because we believe the small
> hiccups you may encounter will take far less time to overcome than the time
> this repo is likely to save.

```
┌──────────────────────────────────┐
│             ▲  OPEN              │   Tap to fully open
│              100%                │
├──────────┬──────────┬────────────┤
│          │ 12 / 18  │            │
│    −     │   67%    │     +      │   Tap −/+ to step
│          │ ████░░░░ │            │
├──────────┴──────────┴────────────┤
│              CLOSE               │   Tap to fully close
│             ▼  0%                │
└──────────────────────────────────┘
```

## Inspiration

The hardware side of this project — stepper motors, 3D-printed adapters, buck
converter wiring — was inspired by
[thehookup/Motorized_MQTT_Blinds](https://github.com/thehookup/Motorized_MQTT_Blinds).
The `master_blinds` sketch largely follows that schematic:

![Master blinds schematic](images/master_blinds_schematic.png)

Our project diverges by replacing MQTT with an HTTP API, adding a TFT
touchscreen on the slave unit, using TMC2209 drivers for silent bedroom
operation, and controlling three blinds per NodeMCU.

## Blinds & Mechanical Parts

We used basic **Levolor** blinds with a 5 mm square tilt rod. The 3D-printed
parts come from the original repo linked above:

| Part | STL |
|------|-----|
| Rod adapter | [BlindsAdapter5mmSquare.stl](https://github.com/thehookup/Motorized_MQTT_Blinds/blob/master/BlindsAdapter5mmSquare.stl) |
| Motor housing | [BlindsBaseShort.stl](https://github.com/thehookup/Motorized_MQTT_Blinds/blob/master/BlindsBaseShort.stl) |

The adapter fits onto the stepper shaft and engages the square tilt rod. The
base slides into the blinds header where the rod lives, holding the motor in
place.

These parts should work for most blinds with a similar square rod, but measure
your rod first — 4 mm and 6 mm adapters are also available in the same repo.

### Motor Trace Modification (28BYJ-48)

The 28BYJ-48 ships as a **unipolar** motor. The stepper drivers used here
(DRV8825 / TMC2209) require a **bipolar** motor. To convert it, open the
blue plastic cover and **scratch off the center trace** on the small PCB
inside. This disconnects the common wire and turns the motor into a bipolar
4-wire stepper.

![Scratch off the center trace](images/motor_trace_cut.png)

*(Image from [thehookup's video](https://www.youtube.com/watch?v=1O_1gUFumQM))*

## Hardware

| Component | Part |
|-----------|------|
| Microcontroller | ESP8266 NodeMCU 1.0 (ESP-12E) — one per room |
| Display | ILI9341 2.4" 240x320 TFT with XPT2046 touch (slave only) |
| Stepper driver (slave) | TMC2209 (single-wire UART) — one per blind |
| Stepper driver (master) | DRV8825 — one per blind |
| Stepper motor | 28BYJ-48 (modified to bipolar, see above) |
| Backlight control | PNP transistor (BC557 / BC327 / 2N3906) |
| Power | 12 V supply → MP1584EN buck converter → 5 V for NodeMCU |
| Bypass capacitors | 100 µF–1000 µF electrolytic (see below) |

### Multi-Blind Wiring (3 Blinds per NodeMCU)

In both setups (master and slave) a single NodeMCU drives **three blinds** —
a large center blind flanked by two smaller side blinds. Each blind gets its
own stepper driver; all three share the same STEP, DIR, and ENABLE signals
from the NodeMCU.

**Star-ground the motor power returns.** All motor-ground wires from the
drivers must meet at a single point (star topology) rather than being daisy-
chained from one driver to the next. Daisy-chaining creates ground loops that
cause the motors to twitch, stutter, or stall instead of stepping cleanly.

**Bypass capacitors are required.** Place an electrolytic capacitor across
each driver's motor-power and motor-ground pins:

| Driver | Blind size | Capacitor |
|--------|-----------|-----------|
| DRV8825 | All blinds | 100 µF on VMOT / GND |
| TMC2209 | Side blinds (smaller) | 100 µF |
| TMC2209 | Center blind (~5 ft) | 1000 µF |

The larger capacitor on the big blind prevents stalls during the higher
current draw of a longer tilt rod. Start with 100 µF and increase if
you see missed steps on larger blinds.

## Pin Map

| NodeMCU | GPIO | Function |
|---------|------|----------|
| D0 | 16 | Display DC |
| D1 | 5 | Display CS |
| D2 | 4 | TMC2209 UART (via 1K resistor) |
| D3 | 0 | Stepper ENABLE |
| D4 | 2 | TFT backlight (PNP transistor) |
| D5 | 14 | SPI CLK (shared display + touch) |
| D6 | 12 | SPI MISO (shared display + touch) |
| D7 | 13 | SPI MOSI (shared display + touch) |
| D8 | 15 | Touch CS (XPT2046) |
| TX | 1 | Stepper STEP |
| RX | 3 | Stepper DIR |

TX and RX are repurposed for the stepper, so USB serial is unavailable.
Debug output goes to a **Telnet server on port 23**.

## Wiring & Setup

See **[WIRING_AND_SETUP_GUIDE.md](touch_blinds_slave/WIRING_AND_SETUP_GUIDE.md)** for complete
wiring diagrams, the backlight transistor circuit, TMC2209 connections,
software setup, and upload instructions.

Some pin mappings, hostnames, access-point names, and device names are tailored
to our setup. Expect to review and adjust those values for your own hardware,
network, and room naming.

## Quick Start

1. **Install libraries** via Arduino Library Manager:
   - TFT_eSPI (Bodmer)
   - WiFiManager (tzapu)
   - ArduinoJson (v6+)
   - TMCStepper (teemuatlut)
   - SimpleTimer
   - [AH_EasyDriver](https://github.com/ramonqu7/Icing-Food-printer/tree/master/AH_EasyDriver_20120512/AH_EasyDriver)

2. **Install the custom `User_Setup.h`** into your TFT_eSPI library folder
   (replaces the default — see the wiring guide for paths).

3. **Wire everything** per the wiring guide, including the PNP backlight
   transistor and the 1K resistor on the TMC2209 UART line.

4. **First upload:** Disconnect TX and RX from the stepper driver, upload via
   USB, then reconnect. Subsequent uploads use ArduinoOTA over WiFi.

5. **Configure WiFi:** On first boot the device creates a
   `BedroomBlinds_Setup` access point. Connect to it and enter your WiFi
   credentials, Alexa device ID, and number of rotations.

## HTTP API

The HTTP endpoints and Telnet debug interface are intended for a trusted home
LAN only. They are not hardened for exposure to the public internet or
untrusted networks.

| Method | Path | Description |
|--------|------|-------------|
| GET | `/state` | Returns JSON: `current_position`, `new_position`, `moving` |
| POST | `/target` | Set target position (JSON body: `state`, `value` 0-255, or `position`) |
| POST | `/wifi-reset` | Erase WiFi credentials and reboot into config portal |

### Examples

```bash
# Get current state
curl http://bedroom-blinds.local/state

# Open fully (value 255 = 100%)
curl -X POST http://bedroom-blinds.local/target \
  -H "Content-Type: application/json" \
  -d '{"state": true, "value": 255}'

# Close fully
curl -X POST http://bedroom-blinds.local/target \
  -H "Content-Type: application/json" \
  -d '{"state": false}'

# Move to specific step position
curl -X POST http://bedroom-blinds.local/target \
  -H "Content-Type: application/json" \
  -d '{"position": 9}'

# Reset WiFi credentials
curl -X POST http://bedroom-blinds.local/wifi-reset
```

## Telnet Debug

```bash
telnet <device-ip> 23
```

Shows motor events, touch events, position saves, and a status banner
on connect.

## Project Structure

```
touch_blinds_slave/
  touch_blinds_slave.ino     Touchscreen controller (bedroom blinds)
  User_Setup.h               TFT_eSPI pin configuration (copy into library)
  WIRING_AND_SETUP_GUIDE.md  Complete wiring and setup documentation
master_blinds/
  master_blinds.ino          Alexa controller with DRV8825 (main blinds)
```

### Two Controllers, Two Use Cases

This project controls blinds in two rooms from a single Alexa-enabled
setup. Each room has different constraints, so each gets a different
controller:

- **`master_blinds/master_blinds.ino`** — Drives its own set of blinds
  using a **DRV8825** stepper driver on a NodeMCU with no display. It sits
  near an Alexa device and provides voice control via [fauxmoESP](https://github.com/vintlabs/fauxmoESP).  
  Because all wiring is hidden (no user-facing panel needed), there is  
  no touchscreen. It also forwards Alexa commands to the bedroom blinds  
  slave over HTTP.

- **`touch_blinds_slave/touch_blinds_slave.ino`** — Drives the **bedroom
  blinds** using a **TMC2209** stepper driver and an ILI9341 touchscreen.
  There is no Alexa device in the bedroom, so the touchscreen provides
  local control. It registers on the network as `bedroom-blinds` via mDNS
  and exposes an HTTP API so the master (or anything else) can control it
  remotely.

Either sketch works independently. The master is not required for the
touchscreen controller to function — it has its own WiFi config portal and
HTTP API. The master just adds Alexa voice control and the ability to
operate both sets of blinds from one command.

## Board Settings (Arduino IDE)

- **Board:** NodeMCU 1.0 (ESP-12E Module)
- **Flash Size:** 4 MB (FS:2MB OTA:~1019KB)
- **Upload Speed:** 115200

## License

MIT
