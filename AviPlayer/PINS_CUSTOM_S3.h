// Custom ESP32-S3-N16R8 wiring (matches Updated_GPIO_Wiring.txt).
#pragma once
#include <Arduino_GFX_Library.h>

// ---- TFT SPI LCD, 320x240 ----
#define TFT_CS    GFX_NOT_DEFINED   // CS tied to GND
#define TFT_MOSI  12
#define TFT_SCK   48                // via 51 ohm series resistor
#define TFT_DC    47
#define TFT_RST    3
#define TFT_BL    39
// 80 MHz is needed for comfortable 26+ FPS. If the picture is garbled,
// set 40000000 (tops out near 30 FPS).
#define TFT_SPI_HZ 80000000
// 0 = ILI9341 (red modules labelled SDI/SDO), 1 = ST7789
#define TFT_IS_ST7789 0
#define TFT_ROTATION  1             // 3 = upside-down landscape

#include "PinsStorage.h"      // microSD pins, including SD_SCK

// ---- MAX98357A I2S ----
#define I2S_BCLK  41
#define I2S_LRC   42
#define I2S_DOUT  40                // amp DIN

// ---- USB-A host (fixed by silicon): D- = GPIO19, D+ = GPIO20 ----
// GPIO35/36/37 belong to the octal PSRAM and are never touched.

#define BTN_BOOT   0                // on-board BOOT button, no wiring

#define PIN_TAKEN(p) ((p)==1||(p)==2||(p)==4||(p)==5||(p)==6||(p)==7||(p)==8|| \
  (p)==14||((p)>=15&&(p)<=20)||((p)>=35&&(p)<=37)||(p)==3||((p)>=9&&(p)<=12)|| \
  ((p)>=39&&(p)<=42)||(p)==47||(p)==48)
static_assert(!PIN_TAKEN(SD_SCK), "SD_SCK collides with another device");

static Arduino_DataBus *bus = new Arduino_ESP32SPIDMA(
    TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED /* MISO */);
#if TFT_IS_ST7789
static Arduino_GFX *gfx = new Arduino_ST7789(bus, TFT_RST, TFT_ROTATION, true /* IPS */);
#else
static Arduino_GFX *gfx = new Arduino_ILI9341(bus, TFT_RST, TFT_ROTATION, false /* IPS */);
#endif
