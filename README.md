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

In the player: tap BOOT = next video; hold BOOT 1.5 s = `boot-menu`.

## Media
FAT32 with MBR, videos in `/videos/*.avi`. SD is tried first; USB only if no
card mounts. Power-cycle after swapping media.

## Convert (Termux)
    pkg install ffmpeg
    termux-setup-storage
    cd ~/storage/shared/Movies
    ffmpeg -i input.mp4 -map 0:v:0 -map "0:a:0?" -vf "fps=26,scale=320:240:force_original_aspect_ratio=increase:flags=lanczos,crop=320:240,format=yuvj420p" -c:v mjpeg -q:v 9 -af loudnorm -c:a pcm_s16le -ar 22050 -ac 1 output.avi

This crops the sides of widescreen video. USB here is full speed (about
1 MB/s at best); if a USB drive stutters, use `-q:v 12`.

## If something is wrong
- White or wrong picture: set `TFT_IS_ST7789 1` in PINS_CUSTOM_S3.h.
- Garbled picture: set `TFT_SPI_HZ 40000000`.
- SD not found: check `SD_SCK` in PinsStorage.h.
