/*******************************************************************************
 * AUTOMATED BLINDS CONTROLLER WITH TFT TOUCHSCREEN UI
 *
 * Hardware : ESP8266 NodeMCU  +  TMC2209 stepper driver
 *          + ILI9341 2.4" 240×320 TFT with XPT2046 touch
 *
 * ── UI & TOUCH LAYOUT (portrait 240 × 320) ────────────────────────────────
 *
 *        ← 240 px (display X) →
 *   ┌──────────────────────────────────┐  ─┐
 *   │             ▲  OPEN              │   │  y 0 – 119     TOUCH: OPEN
 *   │              100%                │   │
 *   ├──────────┬──────────┬────────────┤  ─┤
 *   │          │ 12 / 18  │            │   │  y 120 – 199   TOUCH: left half = −
 *   │    ─     │   67%    │     +      │   │                       right half = +
 *   │          │ ████░░░░ │            │   │
 *   ├──────────┴──────────┴────────────┤  ─┤
 *   │              CLOSE               │   │  y 200 – 319   TOUCH: CLOSE
 *   │             ▼  0%                │   │
 *   └──────────────────────────────────┘  ─┘
 *                                          320 px (display Y) ↓
 *
 *   Display sections:  5  (OPEN, −, status, +, CLOSE)
 *   Touch zones:       4  (OPEN, −, +, CLOSE)
 *   The centre status area has no distinct touch zone; the left half of the
 *   entire middle row triggers −, the right half triggers +.
 *
 *   TOUCH ROTATION: The XPT2046 touch panel is physically rotated 90° CW
 *   relative to the ILI9341 display.  Raw touch coordinates are corrected
 *   in handleDisplay() by rotating them 90° CCW with axis scaling before
 *   zone detection.  The y/x labels above refer to CORRECTED display
 *   coordinates, not raw touch values.
 *
 * ── PIN MAP ──────────────────────────────────────────────────────────────────
 *   NodeMCU   GPIO   Function
 *   -------   ----   ------------------------------------------
 *   D0        16     Display DC  (data / command)
 *   D1         5     Display CS
 *   D2         4     TMC2209 single-wire UART  (via 1 K resistor)
 *   D3         0     Stepper ENABLE  (LOW = on, HIGH = off)
 *   D4         2     TFT backlight control  (via PNP transistor)
 *   D5        14     SPI  CLK   (shared display + touch)
 *   D6        12     SPI  MISO  (shared display + touch)
 *   D7        13     SPI  MOSI  (shared display + touch)
 *   D8        15     Touch CS   (XPT2046)
 *   TX         1     Stepper STEP
 *   RX         3     Stepper DIR
 *
 *   Display RESET  → tied to 3.3 V  (or 10 K to 3.3 V)
 *   Display LED    → collector of PNP (emitter → 3.3 V, base → 1 K → D4)
 *   Touch T_IRQ    → not connected  (we poll via SPI)
 *   SD-card pins   → not connected
 *
 * ── NOTES ────────────────────────────────────────────────────────────────────
 *   • TX / RX are used for the stepper, so hardware Serial is unavailable.
 *     All debug output goes to a Telnet server on port 23.
 *     Connect with:  telnet <device-ip>
 *   • Boot-sensitive pins are matched to safe idle states:
 *       D3 (GPIO0)  must be HIGH at boot  →  ENABLE HIGH = motor off  ✓
 *       D4 (GPIO2)  must be HIGH at boot  →  PNP off = backlight off  ✓
 *       D8 (GPIO15) must be LOW  at boot  →  CS idle = HIGH, but the
 *         external pull-down wins only during the ~100 ms boot window;
 *         SPI is not active yet, so this is harmless.
 *   • Requires the TFT_eSPI library with a custom User_Setup.h.
 *     See the accompanying WIRING_AND_SETUP_GUIDE.md for full details.
 ******************************************************************************/

// ═══════════════════════════════════════════════════════════════════════════════
//  LIBRARIES
// ═══════════════════════════════════════════════════════════════════════════════
#include <SPI.h>
#include <FS.h>                    // MUST come before TFT_eSPI – it sets FS_NO_GLOBALS
#include <TFT_eSPI.h>              // ILI9341 + XPT2046 touch – configure via User_Setup.h
#include <SoftwareSerial.h>

#include <DNSServer.h>
#include <ESP8266WebServer.h>
#include <WiFiManager.h>           // https://github.com/tzapu/WiFiManager
#include <ArduinoJson.h>           // v6+

#include <AH_EasyDriver.h>
#include <TMCStepper.h>            // "TMCStepper" by teemuatlut

#include <SimpleTimer.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ArduinoOTA.h>

// ═══════════════════════════════════════════════════════════════════════════════
//  PIN DEFINITIONS
// ═══════════════════════════════════════════════════════════════════════════════
#define STEPPER_DIR_PIN       3          // RX
#define STEPPER_STEP_PIN      1          // TX
#define STEPPER_ENABLE_PIN    0          // D3 – HIGH at boot = motor disabled ✓
#define TMC_UART_PIN          4          // D2
#define TFT_BACKLIGHT_PIN     2          // D4 – HIGH at boot = PNP off = safe boot ✓
// Display CS (5/D1), DC (16/D0), Touch CS (15/D8), and SPI bus (14,12,13)
// are defined in the TFT_eSPI User_Setup.h

// ═══════════════════════════════════════════════════════════════════════════════
//  MOTOR SETTINGS
// ═══════════════════════════════════════════════════════════════════════════════
#define STEPPER_SPEED               15
#define TMC_MICROSTEPS              4
#define STEPS_PER_POSITION_UNIT     80
#define STEPPER_STEPS_PER_REV       (1028 * TMC_MICROSTEPS)
#define R_SENSE                     0.11f

// Set to true if the motor physically runs the wrong way (OPEN closes, CLOSE opens).
// This swaps the DIR pin output without changing any other logic.
#define MOTOR_DIR_INVERT            false

#define DIR_OPEN   (MOTOR_DIR_INVERT ? BACKWARD : FORWARD)
#define DIR_CLOSE  (MOTOR_DIR_INVERT ? FORWARD  : BACKWARD)

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY / TOUCH LAYOUT
// ═══════════════════════════════════════════════════════════════════════════════
//
//  The 240 × 320 portrait screen is divided into three horizontal bands:
//
//     OPEN   button :  y   0 – 119   (120 px)   touch → go to max
//     MIDDLE row    :  y 120 – 199   ( 80 px)   touch left half → step −1
//                                                touch right half → step +1
//     CLOSE  button :  y 200 – 319   (120 px)   touch → go to 0
//
//  The middle row is visually split into thirds:
//     "−" column :  x   0 –  79
//     status     :  x  80 – 159
//     "+" column :  x 160 – 239
//  but the touch boundary is simply x < 120 vs x >= 120.

#define ROW_OPEN_H        120           // height of OPEN button
#define ROW_MID_Y         120           // top of middle row
#define ROW_MID_H          80           // height of middle row
#define ROW_CLOSE_Y       200           // top of CLOSE button
#define ROW_CLOSE_H       120           // height of CLOSE button

#define MID_COL_W          80           // visual width of each of the 3 columns
#define TOUCH_MID_SPLIT   120           // x boundary for −/+ touch zones

// ── Timing ──
#define SCREEN_TIMEOUT_MS     30000     // 30 s before screen sleeps
#define WAKE_IGNORE_MS        500       // ignore touch location right after wake
#define TOUCH_DEBOUNCE_MS     300       // min time between accepted taps
#define UI_REFRESH_MS         250       // periodic repaint interval

// ── Colour palette (RGB-565) ────────────────────────────────────────────────
#define C_BG              0x0000        // black
#define C_OPEN_BG         0x1A73        // muted blue
#define C_OPEN_PRESS      0x3497        // lighter blue  (tap flash)
#define C_CLOSE_BG        0x9800        // muted red
#define C_CLOSE_PRESS     0xD180        // lighter red   (tap flash)
#define C_MINUS_BG        0x2945        // dark grey-blue
#define C_MINUS_PRESS     0x4A49        // lighter grey
#define C_PLUS_BG         0x2945        // dark grey-blue  (same as minus)
#define C_PLUS_PRESS      0x4A49        // lighter grey
#define C_STATUS_BG       0x0841        // very dark grey
#define C_BAR_BG          0x2104        // dark grey
#define C_BAR_FILL        0x2E8A        // teal
#define C_BAR_MOVING      0xFDA0        // amber  (while motor is running)
#define C_TEXT            0xFFFF        // white
#define C_TEXT_DIM        0x8410        // grey
#define C_DIVIDER         0x3186        // divider lines

// Touch calibration – defaults for a typical 2.4" ILI9341 in portrait rotation 0.
// Run the TFT_eSPI "Touch_calibrate" example if touches feel offset.
uint16_t touchCalData[5] = { 275, 3620, 264, 3532, 1 };

// ═══════════════════════════════════════════════════════════════════════════════
//  OBJECTS
// ═══════════════════════════════════════════════════════════════════════════════
TFT_eSPI tft = TFT_eSPI();

SoftwareSerial soft_serial(TMC_UART_PIN, TMC_UART_PIN);   // single-wire UART
TMC2209Stepper driver(&soft_serial, R_SENSE, 0);
AH_EasyDriver  shadeStepper(STEPPER_STEPS_PER_REV, STEPPER_DIR_PIN, STEPPER_STEP_PIN);

WiFiClient      espClient;
SimpleTimer     timer;
ESP8266WebServer httpServer(80);

// Telnet debug
WiFiServer telnetServer(23);
WiFiClient telnetClient;

// ═══════════════════════════════════════════════════════════════════════════════
//  CONFIGURATION VARIABLES  (persisted in SPIFFS)
// ═══════════════════════════════════════════════════════════════════════════════
char alexa_id[20];
char rotations[6]         = "18";
char current_position[6]  = "0";
bool shouldSaveConfig     = false;

// ═══════════════════════════════════════════════════════════════════════════════
//  RUNTIME STATE
// ═══════════════════════════════════════════════════════════════════════════════
bool boot             = true;
int  currentPosition  = 0;
int  newPosition      = 0;
bool moving           = false;
char positionPublish[50];
unsigned char lastTargetValue = 0;

const char* SLAVE_MDNS_NAME = "bedroom-blinds";

// Display state
bool           screenActive       = false;
unsigned long  lastTouchTime      = 0;
unsigned long  screenWakeTime     = 0;
unsigned long  lastUIRefresh      = 0;
int            lastDrawnTarget    = -1;
int            lastDrawnCurrent   = -1;
bool           needFullRedraw     = false;

// ═══════════════════════════════════════════════════════════════════════════════
//  TELNET DEBUG
// ═══════════════════════════════════════════════════════════════════════════════
void debugPrint(const String& msg) {
  if (telnetClient && telnetClient.connected()) {
    telnetClient.println(msg);
  }
}

void handleTelnet() {
  if (telnetServer.hasClient()) {
    if (telnetClient && telnetClient.connected()) telnetClient.stop();
    telnetClient = telnetServer.available();
    telnetClient.println(F("════════════════════════════════════════"));
    telnetClient.println(F("  Blinds Controller – Telnet Debug"));
    telnetClient.println(F("════════════════════════════════════════"));
    telnetClient.print(F("Device   : ")); telnetClient.println(alexa_id);
    telnetClient.print(F("Rotations: ")); telnetClient.println(rotations);
    telnetClient.print(F("Position : ")); telnetClient.print(currentPosition);
    telnetClient.print(F(" → "));         telnetClient.println(newPosition);
    telnetClient.print(F("IP       : ")); telnetClient.println(WiFi.localIP());
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – backlight helpers
// ═══════════════════════════════════════════════════════════════════════════════
// PNP transistor: LOW = on, HIGH = off
// (GPIO2 must be HIGH at boot — PNP OFF — so ESP8266 boots safely)
void backlightOn()  { digitalWrite(TFT_BACKLIGHT_PIN, LOW);  }
void backlightOff() { digitalWrite(TFT_BACKLIGHT_PIN, HIGH); }

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – drawing: OPEN button  (top band, y 0 – 119)
// ═══════════════════════════════════════════════════════════════════════════════
void drawOpenButton(uint16_t bg) {
  tft.fillRect(0, 0, 240, ROW_OPEN_H, bg);
  tft.setTextDatum(MC_DATUM);

  // Up-arrow triangle  (tip at top, base 30 px wide)
  tft.fillTriangle(120, 18, 105, 44, 135, 44, C_TEXT);

  // "OPEN" label
  tft.setTextColor(C_TEXT, bg);
  tft.setTextFont(4);
  tft.drawString("OPEN", 120, 66);

  // "100%" subtitle
  tft.setTextColor(0xBDF7, bg);           // light blue-white
  tft.setTextFont(2);
  tft.drawString("100%", 120, 98);

  // Bottom divider
  tft.drawFastHLine(0, ROW_OPEN_H - 1, 240, C_DIVIDER);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – drawing: CLOSE button  (bottom band, y 200 – 319)
// ═══════════════════════════════════════════════════════════════════════════════
void drawCloseButton(uint16_t bg) {
  tft.fillRect(0, ROW_CLOSE_Y, 240, ROW_CLOSE_H, bg);
  tft.setTextDatum(MC_DATUM);

  // "0%" subtitle
  tft.setTextColor(0xFBCF, bg);           // light pink-white
  tft.setTextFont(2);
  tft.drawString("0%", 120, ROW_CLOSE_Y + 22);

  // "CLOSE" label
  tft.setTextColor(C_TEXT, bg);
  tft.setTextFont(4);
  tft.drawString("CLOSE", 120, ROW_CLOSE_Y + 52);

  // Down-arrow triangle
  tft.fillTriangle(120, ROW_CLOSE_Y + 100, 105, ROW_CLOSE_Y + 74, 135, ROW_CLOSE_Y + 74, C_TEXT);

  // Top divider
  tft.drawFastHLine(0, ROW_CLOSE_Y, 240, C_DIVIDER);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – drawing: middle row  (−, status, +)
// ═══════════════════════════════════════════════════════════════════════════════
void drawMinusColumn(uint16_t bg) {
  // Left column: x 0–79,  y 120–199
  tft.fillRect(0, ROW_MID_Y, MID_COL_W, ROW_MID_H, bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_TEXT, bg);
  tft.setTextFont(4);
  tft.drawString("-", MID_COL_W / 2, ROW_MID_Y + ROW_MID_H / 2);
  // Vertical divider on the right edge
  tft.drawFastVLine(MID_COL_W - 1, ROW_MID_Y, ROW_MID_H, C_DIVIDER);
}

void drawPlusColumn(uint16_t bg) {
  // Right column: x 160–239,  y 120–199
  int x0 = MID_COL_W * 2;
  tft.fillRect(x0, ROW_MID_Y, MID_COL_W, ROW_MID_H, bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_TEXT, bg);
  tft.setTextFont(4);
  tft.drawString("+", x0 + MID_COL_W / 2, ROW_MID_Y + ROW_MID_H / 2);
  // Vertical divider on the left edge
  tft.drawFastVLine(x0, ROW_MID_Y, ROW_MID_H, C_DIVIDER);
}

void drawStatusColumn() {
  // Centre column: x 80–159,  y 120–199
  int x0 = MID_COL_W;
  int maxRots = atoi(rotations);
  if (maxRots < 1) maxRots = 1;

  int targetPct  = constrain(map(newPosition,      0, maxRots, 0, 100), 0, 100);
  int currentPct = constrain(map(currentPosition,  0, maxRots, 0, 100), 0, 100);
  bool isMoving  = (currentPosition != newPosition);

  // Clear
  tft.fillRect(x0, ROW_MID_Y, MID_COL_W, ROW_MID_H, C_STATUS_BG);

  tft.setTextDatum(MC_DATUM);

  // ── Step display:  "12 / 18" ──
  tft.setTextFont(2);
  tft.setTextColor(C_TEXT_DIM, C_STATUS_BG);
  String stepStr = String(newPosition) + " / " + String(maxRots);
  tft.drawString(stepStr, x0 + MID_COL_W / 2, ROW_MID_Y + 14);

  // ── Big percentage ──
  tft.setTextFont(4);
  tft.setTextColor(C_TEXT, C_STATUS_BG);
  String pctStr = String(targetPct) + "%";
  tft.drawString(pctStr, x0 + MID_COL_W / 2, ROW_MID_Y + 38);

  // ── "Moving…" or idle label ──
  if (isMoving) {
    tft.setTextFont(1);
    tft.setTextColor(C_BAR_MOVING, C_STATUS_BG);
    tft.drawString("Moving...", x0 + MID_COL_W / 2, ROW_MID_Y + 55);
  }

  // ── Thin progress bar ──
  const int barMargin = 8;
  const int barH = 6;
  int barX = x0 + barMargin;
  int barW = MID_COL_W - barMargin * 2;
  int barY = ROW_MID_Y + ROW_MID_H - 12;

  tft.fillRect(barX, barY, barW, barH, C_BAR_BG);
  int fillW = map(currentPct, 0, 100, 0, barW);
  uint16_t barCol = isMoving ? C_BAR_MOVING : C_BAR_FILL;
  if (fillW > 0) tft.fillRect(barX, barY, fillW, barH, barCol);
  tft.drawRect(barX, barY, barW, barH, C_DIVIDER);

  lastDrawnTarget  = newPosition;
  lastDrawnCurrent = currentPosition;
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – drawing: full screen repaint
// ═══════════════════════════════════════════════════════════════════════════════
void drawFullUI() {
  tft.fillScreen(C_BG);
  drawOpenButton(C_OPEN_BG);
  drawMinusColumn(C_MINUS_BG);
  drawStatusColumn();
  drawPlusColumn(C_PLUS_BG);
  drawCloseButton(C_CLOSE_BG);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – screen on / off
// ═══════════════════════════════════════════════════════════════════════════════
void setScreenActive(bool on) {
  screenActive = on;
  if (on) {
    screenWakeTime = millis();
    lastTouchTime  = millis();
    backlightOn();
    lastDrawnTarget  = -1;       // force status repaint
    lastDrawnCurrent = -1;
    drawFullUI();
    debugPrint(F("Screen ON"));
  } else {
    backlightOff();
    tft.fillScreen(C_BG);       // clear GRAM so no ghost image on wake
    debugPrint(F("Screen OFF"));
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – tap-flash helpers  (briefly lighten the pressed zone)
// ═══════════════════════════════════════════════════════════════════════════════
void flashOpen()  { drawOpenButton(C_OPEN_PRESS);   needFullRedraw = true; }
void flashClose() { drawCloseButton(C_CLOSE_PRESS); needFullRedraw = true; }
void flashMinus() { drawMinusColumn(C_MINUS_PRESS); needFullRedraw = true; }
void flashPlus()  { drawPlusColumn(C_PLUS_PRESS);   needFullRedraw = true; }

// ═══════════════════════════════════════════════════════════════════════════════
//  DISPLAY – main handler  (called every loop iteration)
// ═══════════════════════════════════════════════════════════════════════════════
void handleDisplay() {
  unsigned long now = millis();

  // ── Screen timeout ──
  if (screenActive && (now - lastTouchTime > SCREEN_TIMEOUT_MS)) {
    setScreenActive(false);
    return;
  }

  // ── Poll touch ──
  uint16_t tx = 0, ty = 0;
  bool touched = tft.getTouch(&tx, &ty);

  if (touched) {
    // ── Wake from sleep ──
    if (!screenActive) {
      setScreenActive(true);     // first touch only wakes — no command
      return;
    }

    lastTouchTime = now;

    // Grace period — ignore location right after wake
    if (now - screenWakeTime < WAKE_IGNORE_MS) return;

    // Debounce
    static unsigned long lastAccepted = 0;
    if (now - lastAccepted < TOUCH_DEBOUNCE_MS) return;
    lastAccepted = now;

    // ── Correct for 90° CW touch panel rotation ──
    // The XPT2046 touch panel is physically rotated 90° CW relative to
    // the ILI9341 display at rotation 0.  Raw touch coordinates don't
    // match display pixels, so we rotate them 90° CCW with scaling:
    //   display_x  ←  inverted touch_y,  scaled 320 → 240
    //   display_y  ←  inverted touch_x,  scaled 240 → 320
    uint16_t raw_tx = tx, raw_ty = ty;
    tx = map(raw_ty, 319, 0, 0, 239);
    ty = map(raw_tx, 239, 0, 0, 319);

    // ── Determine which zone was touched ──
    int maxRots = atoi(rotations);
    if (maxRots < 1) maxRots = 1;

    if (ty < ROW_MID_Y) {
      // ── OPEN zone  (top band, 240 × 120 px) ──
      newPosition = maxRots;
      flashOpen();
      debugPrint("Touch OPEN -> " + String(maxRots));

    } else if (ty >= ROW_CLOSE_Y) {
      // ── CLOSE zone  (bottom band, 240 × 120 px) ──
      newPosition = 0;
      flashClose();
      debugPrint("Touch CLOSE -> 0");

    } else {
      // ── Middle row: left half = −, right half = + ──
      if (tx < TOUCH_MID_SPLIT) {
        if (newPosition > 0) {
          newPosition--;
          flashMinus();
          debugPrint("Touch - -> " + String(newPosition));
        }
      } else {
        if (newPosition < maxRots) {
          newPosition++;
          flashPlus();
          debugPrint("Touch + -> " + String(newPosition));
        }
      }
    }

    // Immediately refresh the status column to show the new target
    drawStatusColumn();
  }

  // ── Periodic UI refresh while screen is on ──
  if (screenActive && (now - lastUIRefresh > UI_REFRESH_MS)) {
    lastUIRefresh = now;

    // Restore button colours after a flash
    if (needFullRedraw) {
      drawOpenButton(C_OPEN_BG);
      drawMinusColumn(C_MINUS_BG);
      drawPlusColumn(C_PLUS_BG);
      drawCloseButton(C_CLOSE_BG);
      needFullRedraw = false;
    }

    // Update status if position has changed (e.g. motor still moving)
    if (newPosition != lastDrawnTarget || currentPosition != lastDrawnCurrent) {
      drawStatusColumn();
    }
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  WIFI-MANAGER CONFIG PORTAL
// ═══════════════════════════════════════════════════════════════════════════════
void saveConfigCallback() {
  debugPrint(F("Should save config"));
  shouldSaveConfig = true;
}

void configPortal() {
  // ── Mount SPIFFS & load persisted position ──
  if (SPIFFS.begin()) {
    if (SPIFFS.exists("/storedPosition.json")) {
      File f = SPIFFS.open("/storedPosition.json", "r");
      if (f) {
        size_t sz = f.size();
        std::unique_ptr<char[]> buf(new char[sz]);
        f.readBytes(buf.get(), sz);
        DynamicJsonDocument doc(1024);
        if (!deserializeJson(doc, buf.get())) {
          JsonObject json = doc.as<JsonObject>();
          strcpy(current_position, json["current_position"]);
          String tempPos = String((char*)current_position);
          currentPosition = tempPos.toInt();
          newPosition     = tempPos.toInt();
          boot = false;
        }
        f.close();
      }
    }

    // ── Load config (alexa_id, rotations) ──
    if (SPIFFS.exists("/config.json")) {
      File f = SPIFFS.open("/config.json", "r");
      if (f) {
        size_t sz = f.size();
        std::unique_ptr<char[]> buf(new char[sz]);
        f.readBytes(buf.get(), sz);
        DynamicJsonDocument doc(1024);
        if (!deserializeJson(doc, buf.get())) {
          JsonObject json = doc.as<JsonObject>();
          strcpy(alexa_id,  json["alexa_id"]);
          strcpy(rotations, json["rotations"]);
        }
        f.close();
      }
    }
  }

  WiFiManagerParameter custom_alexa_id("ID", "Unique Alexa ID", alexa_id, 20);
  WiFiManagerParameter custom_rotations("rotations", "Rotations (12 recommended)", rotations, 6);

  WiFiManager wifiManager;
  wifiManager.setSaveConfigCallback(saveConfigCallback);
  wifiManager.addParameter(&custom_alexa_id);
  wifiManager.addParameter(&custom_rotations);

  // NOTE: physical D1 reset button removed (pin repurposed for Display CS).
  // Use the  POST /wifi-reset  HTTP endpoint instead.

  if (!wifiManager.autoConnect("BedroomBlinds_Setup")) {
    delay(3000);
    ESP.reset();
    delay(5000);
  }

  strcpy(alexa_id,  custom_alexa_id.getValue());
  strcpy(rotations, custom_rotations.getValue());

  if (shouldSaveConfig) {
    saveConfig(alexa_id, rotations);
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  PERSISTENCE HELPERS
// ═══════════════════════════════════════════════════════════════════════════════
void saveConfig(char alexaId[], char rots[]) {
  DynamicJsonDocument doc(1024);
  JsonObject json = doc.to<JsonObject>();
  json["alexa_id"]  = alexaId;
  json["rotations"] = rots;

  File f = SPIFFS.open("/config.json", "w");
  if (f) { serializeJson(json, f); f.close(); }
  debugPrint(F("Config saved"));
}

void savePosition(int pos) {
  String temp = String(pos);
  temp.toCharArray(positionPublish, temp.length() + 1);

  DynamicJsonDocument doc(1024);
  JsonObject json = doc.to<JsonObject>();
  json["current_position"] = positionPublish;

  File f = SPIFFS.open("/storedPosition.json", "w");
  if (f) { serializeJson(json, f); f.close(); }
  debugPrint("Position saved: " + temp);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  STEPPER MOTOR CONTROL  (unchanged logic)
// ═══════════════════════════════════════════════════════════════════════════════
void processStepper() {
  if (newPosition > currentPosition) {
    digitalWrite(STEPPER_ENABLE_PIN, LOW);              // enable driver
    shadeStepper.move(STEPS_PER_POSITION_UNIT * TMC_MICROSTEPS, DIR_OPEN);
    currentPosition++;
    moving = true;
  }
  else if (newPosition < currentPosition) {
    digitalWrite(STEPPER_ENABLE_PIN, LOW);
    shadeStepper.move(STEPS_PER_POSITION_UNIT * TMC_MICROSTEPS, DIR_CLOSE);
    currentPosition--;
    moving = true;
  }
  else if (newPosition == currentPosition && moving) {
    digitalWrite(STEPPER_ENABLE_PIN, HIGH);             // disable driver
    savePosition(currentPosition);
    moving = false;
    debugPrint(F("Target reached – motor disabled"));
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  HTTP API  (original endpoints preserved, plus /wifi-reset)
// ═══════════════════════════════════════════════════════════════════════════════
void setupHTTP() {
  // GET /state  –  current status as JSON
  httpServer.on("/state", HTTP_GET, []() {
    DynamicJsonDocument doc(256);
    doc["current_position"] = currentPosition;
    doc["new_position"]     = newPosition;
    doc["moving"]           = moving;
    String body; serializeJson(doc, body);
    httpServer.send(200, "application/json", body);
  });

  // POST /target  –  set new target
  httpServer.on("/target", HTTP_POST, []() {
    bool state           = true;
    bool hasValue        = false;
    unsigned char value  = 0;
    int positionOverride = -1;

    if (httpServer.hasArg("plain")) {
      DynamicJsonDocument doc(256);
      if (!deserializeJson(doc, httpServer.arg("plain"))) {
        if (doc.containsKey("state"))    state           = doc["state"];
        if (doc.containsKey("value"))  { value = doc["value"]; hasValue = true; }
        if (doc.containsKey("position")) positionOverride = doc["position"];
      }
    } else {
      if (httpServer.hasArg("state"))
        state = httpServer.arg("state") == "1" || httpServer.arg("state") == "true";
      if (httpServer.hasArg("value"))
        { value = (unsigned char)httpServer.arg("value").toInt(); hasValue = true; }
      if (httpServer.hasArg("position"))
        positionOverride = httpServer.arg("position").toInt();
    }

    if (!state) {
      newPosition     = 0;
      lastTargetValue = 0;
    } else if (positionOverride >= 0) {
      newPosition = positionOverride;
    } else if (hasValue) {
      int rots    = strtoul(rotations, NULL, 10);
      newPosition = map(value, 0, 255, 0, rots);
      lastTargetValue = value;
    }

    DynamicJsonDocument doc(256);
    doc["current_position"] = currentPosition;
    doc["new_position"]     = newPosition;
    doc["value"]            = lastTargetValue;
    String body; serializeJson(doc, body);
    httpServer.send(200, "application/json", body);
  });

  // POST /wifi-reset  –  erase WiFi creds and reboot into config portal
  httpServer.on("/wifi-reset", HTTP_POST, []() {
    httpServer.send(200, "text/plain", "Resetting WiFi credentials – rebooting...");
    delay(500);
    WiFiManager wm;
    wm.resetSettings();
    delay(500);
    ESP.restart();
  });

  httpServer.begin();
}

// ═══════════════════════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════════════════════
void setup() {
  // ── 1. Immediately claim TX/RX as GPIO so the UART peripheral doesn't drive them
  pinMode(STEPPER_STEP_PIN,   OUTPUT);
  pinMode(STEPPER_DIR_PIN,    OUTPUT);
  digitalWrite(STEPPER_STEP_PIN, LOW);
  digitalWrite(STEPPER_DIR_PIN,  LOW);

  // Stepper enable – start disabled (HIGH = off)
  pinMode(STEPPER_ENABLE_PIN, OUTPUT);
  digitalWrite(STEPPER_ENABLE_PIN, HIGH);

  // Backlight – start off
  pinMode(TFT_BACKLIGHT_PIN, OUTPUT);
  backlightOff();

  // ── 2. Initialise TFT ──
  tft.init();
  tft.setRotation(0);                    // portrait  240 × 320
  tft.fillScreen(C_BG);
  tft.setTouch(touchCalData);

  // Show a brief splash while connecting
  backlightOn();
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_TEXT_DIM, C_BG);
  tft.setTextFont(2);
  tft.drawString("Connecting to WiFi...", 120, 160);

  // ── 3. TMC2209 UART ──
  soft_serial.begin(115200);
  driver.begin();
  driver.toff(5);
  driver.rms_current(1800);
  driver.microsteps(TMC_MICROSTEPS);
  driver.en_spreadCycle(true);

  // ── 4. Stepper helper library ──
  shadeStepper.setMicrostepping(0);
  shadeStepper.setSpeedRPM(STEPPER_SPEED);

  // ── 5. WiFi ──
  WiFi.mode(WIFI_STA);
  delay(100);
  configPortal();

  // ── 6. OTA ──
  ArduinoOTA.setHostname(alexa_id);
  ArduinoOTA.begin();

  // ── 7. mDNS ──
  if (MDNS.begin(SLAVE_MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
  }

  // ── 8. HTTP endpoints ──
  setupHTTP();

  // ── 9. Telnet debug server ──
  telnetServer.begin();
  telnetServer.setNoDelay(true);

  // ── 10. Stepper timer ──
  timer.setInterval(5800 / STEPPER_SPEED, processStepper);

  // ── 11. Turn off splash, go to sleep state ──
  backlightOff();
  tft.fillScreen(C_BG);
  screenActive = false;

  debugPrint("Setup complete – device: " + String(alexa_id));
}

// ═══════════════════════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════════════════════
void loop() {
  ArduinoOTA.handle();
  timer.run();
  httpServer.handleClient();
  MDNS.update();
  handleTelnet();
  handleDisplay();
}
