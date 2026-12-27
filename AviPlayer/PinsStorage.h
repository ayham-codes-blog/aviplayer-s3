#pragma once
// ---- SPI microSD ----
#define SD_CS     10
#define SD_MOSI   11
#define SD_MISO    9
// >>> CHECK YOUR BOARD: change only this line if SD SCK is on another pin.
// >>> Must not be 1, 2, 5 or 6.
#define SD_SCK    13
#define SD_SPI_HZ 25000000
