# aviplayer for ESP32-S3-N16R8

## Files
- `AviPlayer/` sketch. SD SCK is set in `AviPlayer/PinsStorage.h` (default GPIO 13).
- `.github/workflows/build.yml` builds `AviPlayer.ino.bin` and fails if it exceeds 1048576 bytes.
- `partitions.csv`, `flash/partitions_new.bin` = your table + snes9x + aviplayer.
- `flash/otadata_boot_*.bin` optional boot selectors.

## Build (no PC)
1. Fork moononournation/aviPlayer and add these files with the same paths.
2. Open the fork's Actions tab and enable workflows (forks start disabled).
3. Run "Build aviplayer", then download the `aviplayer-bin` artifact and unzip it.

## Flash from Android (Erase All Flash OFF), in this order
| # | File | Address |
|---|------|---------|
| 1 | partitions_new.bin | 0x008000 |
| 2 | your snes9x app .bin (max 0x200000) | 0xAB0000 |
| 3 | AviPlayer.ino.bin (max 0x100000) | 0xCB0000 |

Never write anything from this project to 0x0 or to another app's slot.
Never flash a *.merged.bin.

## Booting it
The boot slot stored in otadata is computed from the number of app slots,
which goes from 10 to 12. After step 1 a different app may start. Pick your
app again in your boot menu. If the menu does not list aviplayer, flash
`otadata_boot_aviplayer.bin` at 0x00D000 (it only changes which app boots;
`otadata_boot_snes9x.bin` does the same for snes9x).

## Controls
| | Browser | Playback |
|---|---|---|
| Up / Down (or left stick) | move | volume (0-150%) |
| Left / Right (or left stick) | | seek -10 s / +10 s |
| L1 / R1 | page up / down | previous / next file |
| L2 / R2 | brightness | brightness |
| Cross / Start | open / play | pause / resume |
| Circle | up one level | stop |
| Square | | stop |
| Triangle | up one level | ALL / REPEAT 1 / SHUFFLE |
| Select (tap) | | mute |
| L3 / R3 | | speed 1.0x / 1.25x / 1.5x (pitch rises) |

The stick needs the controller's Analog mode (red LED on a DualShock).
ALL loops the folder. Resume positions (last 16 files) are kept in RAM only.
Start+Select+L1+R1, or holding BOOT 1.5 s, returns to `boot-menu`.
Tapping BOOT during playback skips to the next file.

## Media
FAT32 with MBR. SD and USB can both be inserted; files are only ever read.
`.avi` (MJPEG up to 320x240, 16-bit PCM or no audio) and `.wav` (16-bit PCM,
mono or stereo). Each drive is checked in `/videos` first, then `/`.

## Convert (Termux)
    pkg install ffmpeg
    termux-setup-storage
    cd ~/storage/shared/Movies
    ffmpeg -i input.mp4 -map 0:v:0 -map "0:a:0?" -vf "fps=26,scale=320:240:force_original_aspect_ratio=increase:flags=lanczos,crop=320:240,format=yuvj420p" -c:v mjpeg -q:v 9 -af "volume=8dB,alimiter=limit=0.95" -c:a pcm_s16le -ar 22050 -ac 1 output.avi

This crops the sides of widescreen video. USB here is full speed (about
1 MB/s at best); if a USB drive stutters, use `-q:v 12`.

## If something is wrong
- White or wrong picture: set `TFT_IS_ST7789 1` in PinsStorage.h.
- Bands or garbled video: set `TFT_SPI_HZ 20000000` in PinsStorage.h.
- SD not found: check `SD_SCK` in PinsStorage.h.
