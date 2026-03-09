// ─────────────────────────────────────────────────────────────────────────────
//  TFT_eSPI  User_Setup.h
//  Custom configuration for:  ESP8266 NodeMCU  +  ILI9341 2.4" TFT  +  XPT2046 touch
//
//  INSTALLATION:
//    1. In your Arduino libraries folder, find:
//         <libraries>/TFT_eSPI/User_Setup.h
//    2. RENAME the original to  User_Setup.h.bak  (keep as backup)
//    3. COPY this file in its place.
//    4. Restart the Arduino IDE.
// ─────────────────────────────────────────────────────────────────────────────

// ── Display driver ──
#define ILI9341_DRIVER

// ── ESP8266 SPI pins (fixed by hardware – do NOT change) ──
//    CLK  = GPIO14 (D5)
//    MISO = GPIO12 (D6)
//    MOSI = GPIO13 (D7)

// ── Display control pins ──
#define TFT_CS    5          // D1  (GPIO5)
#define TFT_DC   16          // D0  (GPIO16)
#define TFT_RST  -1          // Not connected – tied to 3.3 V via 10 K or directly

// ── Touch controller (XPT2046) ──
#define TOUCH_CS 15          // D8  (GPIO15)

// ── SPI frequencies ──
#define SPI_FREQUENCY        40000000    // 40 MHz – ILI9341 display
#define SPI_READ_FREQUENCY   20000000    // 20 MHz – display read-back
#define SPI_TOUCH_FREQUENCY   2500000    //  2.5 MHz – XPT2046 touch

// ── Fonts to load (comment out any you don't need to save flash) ──
#define LOAD_GLCD            // Font 1  –  8 px Adafruit
#define LOAD_FONT2           // Font 2  – 16 px
#define LOAD_FONT4           // Font 4  – 26 px
#define LOAD_FONT6           // Font 6  – 48 px  (digits only)
#define LOAD_FONT7           // Font 7  – 48 px  7-segment (digits only)
#define LOAD_FONT8           // Font 8  – 75 px  (digits only)
#define LOAD_GFXFF           // FreeFonts

#define SMOOTH_FONT
