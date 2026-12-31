#pragma once
// All wiring lives here (ESP32-S3-N16R8).
// GPIO35/36/37 belong to the octal PSRAM and are never touched.

// ---- TFT SPI LCD, 320x240 ----
#define TFT_CS        GFX_NOT_DEFINED   // CS tied to GND
#define TFT_MOSI      12
#define TFT_SCK       48                // via 51 ohm series resistor
#define TFT_DC        47
#define TFT_RST        3
#define TFT_BL        39
// With CS tied low the panel cannot resync after a glitched clock edge, and
// long video bursts at 80 MHz are prone to that. 40 MHz allows roughly 30 FPS
// full screen. If bands remain, try 20000000 (only about 15 FPS).
#define TFT_SPI_HZ    40000000
#define TFT_IS_ST7789 0                 // 0 = ILI9341, 1 = ST7789
#define TFT_ROTATION  1                 // 3 = upside-down landscape

// ---- SPI microSD ----
#define SD_CS     10
#define SD_MOSI   11
#define SD_MISO    9
// >>> CHECK YOUR BOARD: change only this line if SD SCK is on another pin.
// >>> Must not be 1, 2, 5 or 6.
#define SD_SCK    13
#define SD_SPI_HZ 25000000

// ---- MAX98357A I2S ----
#define I2S_BCLK  41
#define I2S_LRC   42
#define I2S_DOUT  40                    // amp DIN

// ---- PS/2 ----
// The mouse port is driven open-drain (Ps2Mouse.h); the other port stays
// listen-only for the keyboard (Ps2Kbd.h).
//   0 = mouse on port A (DATA 1, CLK 2), keyboard on port B (DATA 5, CLK 6)
//   1 = mouse on port B (DATA 5, CLK 6), keyboard on port A (DATA 1, CLK 2);
//       port B is shared with the Sega pad
//  -1 = no mouse, keyboard listens on both
#define PS2_MOUSE_PORT 0

// ---- Wired PS1 controller ----
#define PAD_DAT   15                    // DI
#define PAD_CMD   16                    // DO
#define PAD_ATT   17                    // CS1
#define PAD_CLK   18

// ---- USB-A host (fixed by silicon): D- = GPIO19, D+ = GPIO20 ----

#define BTN_BOOT   0                    // on-board BOOT button

#define PIN_TAKEN(p) ((p)==1||(p)==2||(p)==4||(p)==5||(p)==6||(p)==7||(p)==8|| \
  (p)==14||((p)>=15&&(p)<=20)||((p)>=35&&(p)<=37)||(p)==3||((p)>=9&&(p)<=12)|| \
  ((p)>=39&&(p)<=42)||(p)==47||(p)==48)
static_assert(!PIN_TAKEN(SD_SCK), "SD_SCK collides with another device");
