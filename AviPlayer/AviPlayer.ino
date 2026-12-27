// MJPEG + PCM AVI and WAV player, JPEG/BMP image viewer, text reader and file
// browser for ESP32-S3-N16R8.
// Based on the idea of moononournation/aviPlayer.
//
// Core 0: reader task (video), audio task, display task
// Core 1: loop() = browser, controller, JPEG decode + A/V sync, WAV reading,
//         image viewer, text reader
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <dirent.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <math.h>
#include <algorithm>
#include <vector>
#include <string>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_jpeg_dec.h"
#include "rom/tjpgd.h"              // streaming JPEG decoder in ROM (stills only)

#include "PinsStorage.h"
#include "AviStream.h"
#include "WavFile.h"
#include "Ps1Pad.h"
#include "Storage.h"
#include "Font6x12.h"

#define VIDEO_DIR     "/videos"
#define JPEG_SLOTS    24
#define JPEG_SLOT_SZ  (64 * 1024)
#define FB_BYTES      (320 * 240 * 2)
#define AUDIO_BUF_SZ  (64 * 1024)
#define IO_BUF_SZ     (32 * 1024)
#define WAV_CHUNK     4096
#define OUT_RATE      44100          // I2S boot rate; follows each file afterwards
#define OUT_FRAMES    256
#define DMA_FRAMES    3072           // 6 descriptors x 512 frames
#define HUD_MS        3000
#define SCR_W         320
#define SCR_H         240
#define OV_TOP        24             // playback overlay: top strip height
#define OV_BOT        24             // playback overlay: bottom strip height
#define OV_H          24             // strip buffer height (>= both of the above)
#define INFO_H        16             // image viewer info strip height
#define RESUME_SLOTS  48
#define ROWS          11
#define ROW_H         18
#define LIST_Y        28
#define MAX_ENTRIES   500
#define VOL_MAX       200
#define VOL_DEFAULT   120
#define IMG_MAX_W      1600
#define IMG_MAX_H      1200
#define IMG_MAX_PIXELS ((uint32_t)IMG_MAX_W * IMG_MAX_H)   // 3.84 MB of RGB565
#define IMG_FILE_MAX   (8UL * 1024 * 1024)     // largest JPEG file we open
#define JPG_POOL       4096                    // ROM decoder work area
#define TXT_SEG        1000                    // longer lines are split here
#define TXT_MAX_LINES  (512UL * 1024)          // line index: at most 2 MB PSRAM
#define TXT_WIN        8192                    // file window used for drawing
#define TXT_XL         4200                    // one line with tabs expanded
#define TXT_COLS       53                      // 6 px font on 320 px
#define TXT_MARKS      16                      // remembered reading positions

#define C_BLACK  0x0000
#define C_WHITE  0xFFFF
#define C_GRAY   0x8410
#define C_YELLOW 0xFFE0
#define C_NAVY   0x0010
#define C_GREEN  0x07E0
#define C_DKGRN  0x0320
#define C_CYAN   0x07FF
#define C_PINK   0xFC9F                        // text files in the browser

static Arduino_DataBus *bus = new Arduino_ESP32SPIDMA(
    TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED /* MISO */);
#if TFT_IS_ST7789
static Arduino_GFX *gfx = new Arduino_ST7789(bus, TFT_RST, TFT_ROTATION, true /* IPS */);
#else
// The library's default register table loads no gamma curve and uses a low
// panel drive voltage. "type2" is the widely used table with both set.
static Arduino_GFX *gfx = new Arduino_ILI9341(
    bus, TFT_RST, TFT_ROTATION, false /* IPS */, ILI9341_TFTWIDTH, ILI9341_TFTHEIGHT,
    0, 0, 0, 0, ili9341_type2_init_operations, sizeof(ili9341_type2_init_operations));
static bool oldPanelSetup = false;   // A/B switch on the viewer's test card
#endif

enum PlayResult { PLAY_CONTINUE, PLAY_STOP, PLAY_NEXT, PLAY_PREV, PLAY_DONE, PLAY_BAD };

// ONCE: a finished file returns to the browser. REPEAT 1: it starts again.
enum PlayMode { MODE_ONCE, MODE_REPEAT };

enum FileKind { K_NONE, K_AV, K_IMG, K_TXT };

enum EntryType { E_UP, E_DIR, E_FILE, E_DRIVE };     // order = sort grouping
enum SortKey { S_NAME, S_DATE, S_TYPE };

// All struct/enum types live up here so Arduino's generated prototypes see them.
struct Frame { int slot; uint32_t len; uint32_t index; };   // slot -1 = end
struct Hud {
  bool on;
  char l1[54];                       // top strip, line 1: name + source
  char l2[54];                       // top strip, line 2: volume, brightness, ...
  char t1[54];                       // bottom strip: elapsed, remaining, total
  uint16_t fill;                     // progress, 0..312
};
struct Shot {
  int fb;                            // -1 = redraw the HUD text only
  int16_t x, y;
  uint16_t w, h;
  bool fresh;                        // screen was just cleared
  Hud hud;
};
struct Resume { std::string path; uint32_t ms; uint32_t durMs; };
struct ImgView { float cx, cy; int zoom; };
// A block of RGB565 pixels that sits at screen position (x, y).
struct Canvas { uint16_t *px; int x, y, w, h; };
struct JpegSrc { int fd; size_t have, pos; uint32_t polled; bool cancel; };
struct Entry { std::string name; uint8_t type; uint32_t mtime; };
struct Repeat { int last; uint32_t next; };          // auto-repeat for held keys
struct TextDoc {
  int fd;
  uint32_t bytes;                    // real file size
  uint32_t size;                     // readable size (less if capped or failing)
  uint32_t scanned;                  // indexed up to here
  uint32_t *off;                     // start of every line (PSRAM)
  uint32_t n, cap, seg;
  bool brk, done, full, bad;
  uint32_t winPos, winLen;
};
struct TextPos { uint32_t line; int sub; };          // sub = wrapped row
struct Bookmark { std::string path; uint32_t line; };
static uint8_t *jpegSlot[JPEG_SLOTS];
static uint16_t *fb[2];
static uint8_t *ioBuf, *audioStore;
static StaticStreamBuffer_t audioCtl;
static StreamBufferHandle_t audioSB;
static QueueHandle_t freeQ, readyQ, fbFreeQ, showQ;
static jpeg_dec_handle_t jpeg;
static AviStream avi;
// display task only: clean video pixels under the two strips, and a work buffer
static uint16_t *underTop, *underBot, *stripBuf;

static volatile bool abortFile;
static volatile bool audioRun, audioPaused, audioStarved, audioIdle = true;
static volatile uint32_t audioConsumed;    // input sample frames played
static volatile uint32_t shotsSent, shotsDone;
static volatile uint32_t silentWrites;     // zero buffers written while stopped
static volatile uint32_t audioRate = 22050;
static volatile uint32_t curRate = OUT_RATE;    // I2S clock right now
static volatile uint32_t wantRate = OUT_RATE;   // I2S clock the next file needs
static volatile int audioCh = 1;
static volatile int volumePct = VOL_DEFAULT;    // 0..200
static volatile int speedPct = 100;        // 100, 125, 150
static volatile bool muted = false;
static int backlight = 208;                // 16..255
static uint32_t hudRate = 0;               // file sample rate, 0 = no sound
static PlayMode playMode = MODE_ONCE;

// playback requests, set by the controller
static bool stopRequested, paused;
static int skipDelta;
static int32_t seekDeltaMs;
static uint32_t hudUntil;
static bool hudPersist = false;            // L3 toggles the overlay

static i2s_chan_handle_t tx;

static bool hudWanted() {
  return hudPersist || (int32_t)(hudUntil - millis()) > 0;
}

// Media time. With sound it follows the samples actually played.
struct MediaClock {
  bool sound;
  int64_t base, last, at;

  void start(bool withSound, int64_t us) {
    sound = withSound;
    base = last = us;
    at = esp_timer_get_time();
  }
  int64_t now() {
    int64_t t = esp_timer_get_time();
    if (!sound) {
      if (!paused) base += (t - at) * speedPct / 100;
      at = t;
      return base;
    }
    int64_t played = base + (int64_t)((uint64_t)audioConsumed * 1000000ULL / audioRate);
    if (paused || played != last) { last = played; at = t; }
    int64_t idle = t - at;
    // smooth between audio blocks; if the track runs dry, carry on after 300 ms
    int64_t ahead = idle < 6000 ? idle : idle < 300000 ? 6000 : idle - 294000;
    int64_t dma = (int64_t)((uint64_t)DMA_FRAMES * 1000000ULL / curRate);
    int64_t us = played + (ahead - dma) * speedPct / 100;     // minus DMA delay
    return us > base ? us : base;
  }
};

// ------------------------------------------------------------- file kinds
static bool hasExt(const char *n, const char *ext) {
  size_t len = strlen(n), el = strlen(ext);
  return len > el && strcasecmp(n + len - el, ext) == 0;
}

static FileKind kindOf(const char *n) {
  if (hasExt(n, ".avi") || hasExt(n, ".wav")) return K_AV;
  if (hasExt(n, ".jpg") || hasExt(n, ".jpeg") || hasExt(n, ".bmp")) return K_IMG;
  for (const char *e : {".txt", ".md", ".csv", ".ini", ".log", ".json", ".xml"})
    if (hasExt(n, e)) return K_TXT;
  return K_NONE;
}

// ------------------------------------------------------------------- input
static void backToMenu() {
  const esp_partition_t *p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "boot-menu");
  if (!p) p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (p && esp_ota_set_boot_partition(p) == ESP_OK) {
    esp_restart();                   // no drawing: display task may be busy
  }
}

// Newly pressed buttons. Also handles the boot-menu combo and the BOOT button
// (short press = next file, hold 1.5 s = boot menu). Works everywhere:
// browser, video, audio and image viewer all poll through here.
static uint16_t pollInput() {
  static uint16_t prev = 0;
  static uint32_t lastRead = 0, downAt = 0;
  if (millis() - lastRead < 12) return 0;
  lastRead = millis();

  uint16_t tap = 0;
  if (digitalRead(BTN_BOOT) == LOW) {
    if (!downAt) downAt = millis() | 1;
    else if (millis() - downAt > 1500) { backToMenu(); downAt = millis() | 1; }
  } else {
    if (downAt && millis() - downAt > 30 && millis() - downAt < 1500) tap = PAD_R1;
    downAt = 0;
  }

  uint16_t held = padRead();
  const uint16_t combo = PAD_START | PAD_SELECT | PAD_L1 | PAD_R1;
  if ((held & combo) == combo) backToMenu();
  uint16_t pressed = held & ~prev;
  uint16_t released = prev & ~held;
  prev = held;

  // Select counts as a tap on release, and only if nothing joined it.
  static bool selectClean = false;
  if (pressed & PAD_SELECT) selectClean = true;
  if ((held & PAD_SELECT) && (held & ~PAD_SELECT)) selectClean = false;
  if (held & PAD_SELECT) return tap;
  pressed &= ~PAD_SELECT;
  if ((released & PAD_SELECT) && selectClean) pressed |= PAD_SELECT;
  return pressed | tap;
}

// delay() that keeps the controller alive; returns what was pressed.
static uint16_t waitMs(uint32_t ms) {
  uint16_t k = 0;
  uint32_t t = millis();
  while (millis() - t < ms) { k |= pollInput(); delay(5); }
  return k;
}

// Held direction from the D-pad or the left stick (dominant axis only).
static int heldVertical(int dead) {
  if (padDpad & PAD_UP) return -1;
  if (padDpad & PAD_DOWN) return 1;
  if (abs((int)padSY) > dead && abs((int)padSY) >= abs((int)padSX)) return padSY < 0 ? -1 : 1;
  return 0;
}

static int heldHorizontal(int dead) {
  if (padDpad & PAD_LEFT) return -1;
  if (padDpad & PAD_RIGHT) return 1;
  if (abs((int)padSX) > dead && abs((int)padSX) > abs((int)padSY)) return padSX < 0 ? -1 : 1;
  return 0;
}

// Returns dir when a step is due: at once, after `first` ms, then every `every`.
static int repeatStep(Repeat &r, int dir, uint32_t first, uint32_t every) {
  if (dir != r.last) {
    r.last = dir;
    r.next = millis() + first;
    return dir;
  }
  if (dir && (int32_t)(millis() - r.next) >= 0) {
    r.next = millis() + every;
    return dir;
  }
  return 0;
}

static int brightShown() { return backlight * 100 / 255; }

static void volumeText(char *out, size_t cap) {
  if (muted) snprintf(out, cap, "MUTE   ");
  else snprintf(out, cap, "VOL%3d%%", volumePct);
}

static void adjustBrightness(uint16_t k) {
  backlight = constrain(backlight + ((k & PAD_R2) ? 24 : -24), 16, 255);
  ledcWrite(TFT_BL, backlight);
}

static void playbackKeys(uint16_t k) {
  if (!k) return;
  bool flash = false;                // brief overlay after a setting changed
  if (k & (PAD_CIRCLE | PAD_SQUARE)) stopRequested = true;
  if (k & PAD_R1) skipDelta = 1;
  if (k & PAD_L1) skipDelta = -1;
  if (k & (PAD_CROSS | PAD_START)) { paused = !paused; audioPaused = paused; flash = true; }
  if (k & PAD_RIGHT) { seekDeltaMs += 10000; flash = true; }
  if (k & PAD_LEFT)  { seekDeltaMs -= 10000; flash = true; }
  if (k & PAD_UP)   { muted = false; volumePct = min(VOL_MAX, volumePct + 10); flash = true; }
  if (k & PAD_DOWN) { muted = false; volumePct = max(0, volumePct - 10); flash = true; }
  if (k & PAD_SELECT) { muted = !muted; flash = true; }
  if (k & (PAD_R2 | PAD_L2)) { adjustBrightness(k); flash = true; }
  if (k & PAD_TRIANGLE) { playMode = playMode == MODE_ONCE ? MODE_REPEAT : MODE_ONCE; flash = true; }
  if (k & PAD_R3) { speedPct = speedPct >= 150 ? 100 : speedPct + 25; flash = true; }
  if (k & PAD_L3) { hudPersist = !hudPersist; hudUntil = millis(); }
  if (flash && !hudPersist) hudUntil = millis() + HUD_MS;
}

// ------------------------------------------------------------------ screen
static void message(const char *a, const char *b = "") {
  gfx->fillScreen(C_BLACK);
  gfx->setTextColor(C_WHITE);
  gfx->setTextSize(2);
  gfx->setCursor(10, 90);  gfx->print(a);
  gfx->setCursor(10, 130); gfx->print(b);
}

static void fatal(const char *why) {
  message("Stopped:", why);
  for (;;) waitMs(1000);
}

static void clockText(char *out, size_t cap, uint32_t ms) {
  uint32_t s = ms / 1000;
  if (s >= 3600)
    snprintf(out, cap, "%lu:%02lu:%02lu", (unsigned long)(s / 3600),
             (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
  else
    snprintf(out, cap, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

// I2S clock for a file rate. The MAX98357A datasheet rules out 11.025, 12,
// 22.05 and 24 kHz, so those are resampled to a rate it does support.
static uint32_t pickOutRate(uint32_t r) {
  switch (r) {
    case 8000: case 16000: case 32000: case 44100: case 48000: return r;
    case 12000: case 24000: return 48000;
    default: return OUT_RATE;        // 11025, 22050 and anything unusual
  }
}

static Hud makeHud(const char *name, uint32_t posMs, uint32_t durMs, bool on,
                   const char *src) {
  Hud h = {};
  h.on = on;
  if (!on) return h;
  static const char *const modes[] = {"ONCE", "REPEAT 1"};
  const char *speed = speedPct == 150 ? "1.5x" : speedPct == 125 ? "1.25x" : "1.0x";
  char vol[10], a[12], b[12], r[12];
  volumeText(vol, sizeof(vol));
  snprintf(h.l1, sizeof(h.l1), "%-44.44s %-3s", name, src);
  char rate[20] = "";
  if (hudRate && pickOutRate(hudRate) != hudRate)
    snprintf(rate, sizeof(rate), "%lu>%luHz", (unsigned long)hudRate,
             (unsigned long)pickOutRate(hudRate));
  else if (hudRate)
    snprintf(rate, sizeof(rate), "%luHz", (unsigned long)hudRate);
  snprintf(h.l2, sizeof(h.l2), "%s  BL%3d%%  %-5s  %-8s  %s", vol, brightShown(), speed,
           modes[playMode], rate);
  if (durMs && posMs > durMs) posMs = durMs;
  clockText(a, sizeof(a), posMs);
  clockText(b, sizeof(b), durMs);
  clockText(r, sizeof(r), durMs > posMs ? durMs - posMs : 0);
  snprintf(h.t1, sizeof(h.t1), "%s %s  -%s  / %s", paused ? "||" : "> ", a, r, b);
  h.fill = durMs ? (uint16_t)((uint64_t)posMs * 312 / durMs) : 0;
  return h;
}

static bool sameHud(const Hud &a, const Hud &b) {
  return a.on == b.on && a.fill == b.fill && !strcmp(a.l1, b.l1) &&
         !strcmp(a.l2, b.l2) && !strcmp(a.t1, b.t1);
}

// ----------------------------------------------------------------- overlay
// Everything is drawn into RAM first and reaches the panel in one transfer, so
// there is never a moment with video but no text (that was the flicker).
static void cvFill(const Canvas &c, int x, int y, int w, int h, uint16_t color) {
  const int x0 = max(x, c.x), x1 = min(x + w, c.x + c.w);
  const int y0 = max(y, c.y), y1 = min(y + h, c.y + c.h);
  for (int yy = y0; yy < y1; yy++) {
    uint16_t *p = c.px + (size_t)(yy - c.y) * c.w;
    for (int xx = x0; xx < x1; xx++) p[xx - c.x] = color;
  }
}

// 50% checkerboard: black out every second pixel of the screen rows [y0, y1).
static void cvStipple(const Canvas &c, int y0, int y1) {
  const int a = max(y0, c.y), b = min(y1, c.y + c.h);
  for (int y = a; y < b; y++) {
    uint16_t *p = c.px + (size_t)(y - c.y) * c.w;
    for (int x = (y + c.x) & 1; x < c.w; x += 2) p[x] = 0;
  }
}

static void cvGlyphs(const Canvas &c, int x, int y, const char *s, uint16_t color) {
  if (y >= c.y + c.h || y + FONT_H <= c.y) return;
  for (; *s && x < SCR_W; s++, x += FONT_W) {
    uint8_t ch = (uint8_t)*s;
    if (ch < 32 || ch > 126) ch = '?';
    const uint8_t *g = FONT6X12[ch - 32];
    for (int row = 0; row < FONT_H; row++) {
      const int yy = y + row - c.y;
      if (!g[row] || yy < 0 || yy >= c.h) continue;
      uint16_t *p = c.px + (size_t)yy * c.w;
      for (int col = 0; col < FONT_W; col++) {
        const int xx = x + col - c.x;
        if ((g[row] & (0x80 >> col)) && xx >= 0 && xx < c.w) p[xx] = color;
      }
    }
  }
}

static void cvText(const Canvas &c, int x, int y, const char *s) {
  cvGlyphs(c, x + 1, y + 1, s, C_BLACK);             // drop shadow
  cvGlyphs(c, x, y, s, C_WHITE);
}

// Draws whatever part of the playback overlay falls inside the canvas.
static void hudCompose(const Canvas &c, const Hud &h) {
  const int by = SCR_H - OV_BOT;
  cvStipple(c, 0, OV_TOP);
  cvStipple(c, by, SCR_H);
  cvText(c, 4, 0, h.l1);
  cvText(c, 4, 11, h.l2);
  cvText(c, 4, by + 2, h.t1);
  cvFill(c, 4, by + 18, h.fill, 3, C_GREEN);         // thin 3 px progress bar
  cvFill(c, 4 + h.fill, by + 18, 312 - h.fill, 3, C_GRAY);
}

// Remember the video pixels under both strips (black where there is no video),
// so the overlay can be redrawn or removed while paused without decoding.
static void saveUnder(const uint16_t *px, const Shot &s) {
  for (int i = 0; i < 2; i++) {
    uint16_t *dst = i ? underBot : underTop;
    const int y0 = i ? SCR_H - OV_H : 0;
    memset(dst, 0, SCR_W * OV_H * 2);
    for (int y = max(y0, (int)s.y); y < min(y0 + OV_H, (int)s.y + (int)s.h); y++)
      memcpy(dst + (size_t)(y - y0) * SCR_W + s.x, px + (size_t)(y - s.y) * s.w, s.w * 2);
  }
}

// Builds one strip in stripBuf; returns its first screen row.
static int stripRender(int i, const Hud &h) {
  const int y0 = i ? SCR_H - OV_H : 0;
  memcpy(stripBuf, i ? underBot : underTop, SCR_W * OV_H * 2);
  const Canvas c = {stripBuf, 0, y0, SCR_W, OV_H};
  if (h.on) hudCompose(c, h);
  return y0;
}

// Sends only the parts of the strip that the video frame does not cover.
static void stripOutside(int y0, const Shot &s) {
  const int right = s.x + s.w;
  for (int r = 0; r < OV_H; r++) {
    const int y = y0 + r;
    uint16_t *row = stripBuf + (size_t)r * SCR_W;
    if (y < s.y || y >= s.y + (int)s.h) {
      gfx->draw16bitRGBBitmap(0, y, row, SCR_W, 1);
    } else {
      if (s.x > 0) gfx->draw16bitRGBBitmap(0, y, row, s.x, 1);
      if (right < SCR_W) gfx->draw16bitRGBBitmap(right, y, row + right, SCR_W - right, 1);
    }
  }
}

// ------------------------------------------------------------------- audio
// The channel is enabled once at boot and is never disabled while a file plays
// or stops. The only exception: a file whose sample rate differs from the
// current I2S clock re-clocks the channel once, inside the audio task, while
// nothing is being played.
static bool audioOpen() {
  i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  ch.dma_desc_num = 6;
  ch.dma_frame_num = 512;            // DMA_FRAMES in total
  ch.auto_clear = true;              // silence on underrun
  if (i2s_new_channel(&ch, &tx, nullptr) != ESP_OK) return false;

  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(OUT_RATE);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                     I2S_SLOT_MODE_STEREO);
  sc.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;     // L and R both carry the sample
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
  sc.gpio_cfg.ws = (gpio_num_t)I2S_LRC;
  sc.gpio_cfg.dout = (gpio_num_t)I2S_DOUT;
  sc.gpio_cfg.din = I2S_GPIO_UNUSED;
  return i2s_channel_init_std_mode(tx, &sc) == ESP_OK &&
         i2s_channel_enable(tx) == ESP_OK;
}

// Audio task only. The clock can only be reconfigured with the channel stopped,
// so it is paused for a few ms and restarted; the task is the sole writer.
static void audioSetRate(uint32_t hz) {
  if (hz == curRate) return;
  i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(hz);
  i2s_channel_disable(tx);
  esp_err_t e = i2s_channel_reconfig_std_clock(tx, &clk);
  i2s_channel_enable(tx);
  if (e == ESP_OK) curRate = hz;
  else wantRate = curRate;           // keep going at the old rate
}

// Linear-interpolation resampler: handles the file rate and playback speed.
static void audioTask(void *) {
  static uint8_t in[1024];
  static int16_t out[OUT_FRAMES * 2];
  size_t len = 0, pos = 0;
  int32_t s0 = 0, s1 = 0;
  uint32_t phase = 0x10000;          // 16.16 position between s0 and s1

  for (;;) {
    if (wantRate != curRate) audioSetRate(wantRate);
    int n = 0;
    if (!audioRun) {
      len = pos = 0;
      s0 = s1 = 0;
      phase = 0x10000;
      audioStarved = false;
      audioIdle = true;              // stream buffer is now free to reset
    } else if (!audioPaused) {
      audioIdle = false;
      const int ch = audioCh;
      const size_t frameBytes = 2 * ch;
      const uint32_t step =
          (uint32_t)((uint64_t)audioRate * speedPct * 65536 / 100 / curRate);
      const int vol = muted ? 0 : volumePct;
      bool dry = false;
      while (n < OUT_FRAMES && !dry) {
        while (phase >= 0x10000) {
          if (len - pos < frameBytes) {
            memmove(in, in + pos, len - pos);
            len -= pos;
            pos = 0;
            len += xStreamBufferReceive(audioSB, in + len, sizeof(in) - len, 0);
            if (len < frameBytes) { dry = true; break; }
          }
          const int16_t *p = (const int16_t *)(in + pos);
          pos += frameBytes;
          s0 = s1;
          s1 = ch == 2 ? (p[0] + p[1]) >> 1 : p[0];
          phase -= 0x10000;
          audioConsumed = audioConsumed + 1;
        }
        if (dry) break;
        int32_t v = s0 + (((s1 - s0) * (int32_t)(phase >> 1)) >> 15);
        v = (v * vol) / 100;           // plain linear gain, clamp only
        if (v > 32767) v = 32767;
        else if (v < -32768) v = -32768;
        out[2 * n] = out[2 * n + 1] = (int16_t)v;       // same in L and R
        n++;
        phase += step;
      }
      audioStarved = dry;
    }
    if (n < OUT_FRAMES) memset(out + 2 * n, 0, (OUT_FRAMES - n) * 4);
    // Send the whole block: at 8 kHz one DMA buffer lasts 64 ms, and a short
    // timeout silently threw away the samples that did not fit yet.
    const uint8_t *src = (const uint8_t *)out;
    for (size_t left = sizeof(out); left;) {
      size_t written = 0;
      esp_err_t e = i2s_channel_write(tx, src, left, &written, 200);
      src += written;
      left -= written;
      if (e != ESP_OK && !written) break;
    }
    if (!audioRun) silentWrites = silentWrites + 1;
  }
}

// Something did not stop in time: say what, and leave the boot combo working.
static void stuck(const char *stage) {
  Serial.printf("stuck: %s\n", stage);
  message("Stuck while stopping:", stage);
  for (;;) waitMs(1000);
}

// Switch the output to silence and release the stream buffer.
static void audioStop() {
  audioIdle = false;                 // wait for a fresh acknowledgement
  audioRun = false;
  uint32_t t = millis();
  while (!audioIdle) {
    if (millis() - t > 1000) stuck("audio");
    delay(2);
  }
}

// After audioStop(): wait until the audio task has pushed a few buffers of
// zeros into I2S, so the amp is fed silence before the file is closed.
static void audioSilence() {
  uint32_t s = silentWrites, t = millis();
  while (silentWrites - s < 3 && millis() - t < 300) delay(2);
}

// Only after audioStop(), with no writer running. Set audioRun to start.
static void audioPrepare(uint32_t rate, int channels) {
  audioRate = hudRate = rate;
  audioCh = channels;
  wantRate = pickOutRate(rate);      // audio task re-clocks I2S if needed
  xStreamBufferReset(audioSB);
  audioConsumed = 0;
}

// ----------------------------------------------------------------- display
static void displayTask(void *) {
  static Hud drawn = {};
  Shot s;
  for (;;) {
    xQueueReceive(showQ, &s, portMAX_DELAY);
    if (s.fresh) {
      drawn.on = false;
      if (s.fb < 0) {                // audio only: plain black behind the text
        memset(underTop, 0, SCR_W * OV_H * 2);
        memset(underBot, 0, SCR_W * OV_H * 2);
      }
    }
    const bool changed = s.fresh || !sameHud(s.hud, drawn);
    if (s.fb >= 0) {
      uint16_t *px = fb[s.fb];
      saveUnder(px, s);
      if (s.hud.on) hudCompose({px, s.x, s.y, s.w, s.h}, s.hud);
      // RGB565 little-endian, row stride = decoded width * 2
      gfx->draw16bitRGBBitmap(s.x, s.y, px, s.w, s.h);
      xQueueSend(fbFreeQ, &s.fb, portMAX_DELAY);
      // letterbox / pillarbox parts of the strips: only when the text changes
      if ((s.w < SCR_W || s.h < SCR_H) && changed && (s.hud.on || drawn.on))
        for (int i = 0; i < 2; i++) stripOutside(stripRender(i, s.hud), s);
    } else if (changed && (s.hud.on || drawn.on)) {   // paused or audio only
      for (int i = 0; i < 2; i++) {
        const int y0 = stripRender(i, s.hud);
        gfx->draw16bitRGBBitmap(0, y0, stripBuf, SCR_W, OV_H);
      }
    }
    drawn = s.hud;
    shotsDone = shotsDone + 1;
  }
}

static void show(const Shot &s) {
  shotsSent = shotsSent + 1;
  xQueueSend(showQ, &s, portMAX_DELAY);
}

static void displayWaitIdle() {
  uint32_t t = millis();
  while (shotsDone != shotsSent) {
    if (millis() - t > 3000) stuck("display");
    delay(2);
  }
}

// ------------------------------------------------------------------ reader
static void readerTask(void *) {
  uint32_t size;
  AviStream::Type type;
  static uint8_t chunk[4096];
  const bool wantAudio = avi.hasAudio;

  while (!abortFile && (type = avi.next(size)) != AviStream::END) {
    if (type == AviStream::VIDEO) {
      uint32_t i = avi.index;
      if (!size || size > JPEG_SLOT_SZ) continue;   // dropped/oversize frame
      int slot = -1;
      while (!abortFile && xQueueReceive(freeQ, &slot, pdMS_TO_TICKS(20)) != pdTRUE) {}
      if (abortFile) break;
      if (avi.read(jpegSlot[slot], size) != size) { xQueueSend(freeQ, &slot, 0); break; }
      Frame f = {slot, size, i};
      xQueueSend(readyQ, &f, portMAX_DELAY);
    } else if (wantAudio) {
      size_t n;
      while (!abortFile && (n = avi.read(chunk, sizeof(chunk))) > 0) {
        size_t sent = 0;
        while (!abortFile && sent < n)
          sent += xStreamBufferSend(audioSB, chunk + sent, n - sent, pdMS_TO_TICKS(20));
      }
    }                                // no audio stream: chunks are skipped
  }
  Frame end = {-1, 0, 0};            // last thing this task touches
  xQueueSend(readyQ, &end, portMAX_DELAY);
  vTaskDelete(nullptr);
}

// ------------------------------------------------------------------ resume
// RAM only: forgotten on reboot, nothing is ever written to flash or FAT32.
// Also feeds the "-MM:SS left" badges in the browser.
static std::vector<Resume> resumes;

static const Resume *resumeFind(const std::string &path) {
  for (const auto &r : resumes)
    if (r.path == path) return &r;
  return nullptr;
}

static uint32_t resumeGet(const std::string &path) {
  const Resume *r = resumeFind(path);
  return r ? r->ms : 0;
}

static void resumePut(const std::string &path, uint32_t ms, uint32_t durMs) {
  for (size_t i = 0; i < resumes.size(); i++)
    if (resumes[i].path == path) { resumes.erase(resumes.begin() + i); break; }
  if (!ms || (durMs && ms + 5000 >= durMs)) return;     // finished: forget it
  resumes.push_back({path, ms, durMs});
  if (resumes.size() > RESUME_SLOTS) resumes.erase(resumes.begin());
}

static bool usbLost(const std::string &path) {
  return path.rfind("/usb", 0) == 0 && storageUsbRemoved();
}

static const char *sourceOf(const std::string &path) {
  return path.rfind("/sd", 0) == 0 ? "SD" : "USB";
}

static void startRequests() {
  hudRate = 0;                       // audioPrepare() sets it
  stopRequested = paused = false;
  audioPaused = false;
  skipDelta = 0;
  seekDeltaMs = 0;
  hudUntil = millis() + HUD_MS;
}

static PlayResult requested(bool finished) {
  if (skipDelta) return skipDelta > 0 ? PLAY_NEXT : PLAY_PREV;
  return !stopRequested && finished ? PLAY_DONE : PLAY_STOP;
}

// ------------------------------------------------------------------- video
static bool decode(const Frame &f, int target, Shot &s) {
  jpeg_dec_io_t io = {};
  jpeg_dec_header_info_t info = {};
  io.inbuf = jpegSlot[f.slot];
  io.inbuf_len = f.len;
  if (jpeg_dec_parse_header(jpeg, &io, &info) != JPEG_ERR_OK) return false;
  if (info.width > gfx->width() || info.height > gfx->height()) return false;
  int need = 0;
  if (jpeg_dec_get_outbuf_len(jpeg, &need) != JPEG_ERR_OK || need > FB_BYTES) return false;
  io.outbuf = (uint8_t *)fb[target];
  if (jpeg_dec_process(jpeg, &io) != JPEG_ERR_OK) return false;
  s.fb = target;
  s.w = info.width;
  s.h = info.height;
  s.x = (gfx->width() - s.w) / 2;
  s.y = (gfx->height() - s.h) / 2;
  return true;
}

static bool readerActive = false;

static void startPipeline(struct MediaClock &clock) {
  xQueueReset(freeQ);
  xQueueReset(readyQ);
  for (int i = 0; i < JPEG_SLOTS; i++) xQueueSend(freeQ, &i, 0);
  const bool sound = avi.hasAudio;
  int64_t startUs = (int64_t)avi.index * avi.usPerFrame;
  if (sound) {
    audioPrepare(avi.sampleRate, avi.channels);
    startUs = (int64_t)((uint64_t)avi.audioBytes * 1000000ULL /
                        (avi.sampleRate * avi.channels * 2));
  } else {
    xStreamBufferReset(audioSB);
  }
  abortFile = false;
  readerActive = true;
  xTaskCreatePinnedToCore(readerTask, "reader", 6144, nullptr, 3, nullptr, 0);

  // prebuffer
  uint32_t t = millis();
  while (uxQueueMessagesWaiting(readyQ) < 8 &&
         xStreamBufferSpacesAvailable(audioSB) > 8192 && millis() - t < 500)
    delay(2);
  clock.start(sound, startUs);
  audioRun = sound;
}

// Silence first, then let the reader leave the file. The file stays open.
static void stopPipeline() {
  audioStop();
  abortFile = true;
  uint32_t t = millis();
  while (readerActive) {
    Frame f;
    if (xQueueReceive(readyQ, &f, pdMS_TO_TICKS(20)) == pdTRUE) {
      if (f.slot < 0) readerActive = false;
      else xQueueSend(freeQ, &f.slot, 0);
    }
    pollInput();                     // boot combo stays live
    if (millis() - t > 8000) stuck("file reader");
  }
}

static PlayResult playAvi(const std::string &path, const char *name) {
  if (!avi.open(path.c_str(), ioBuf, IO_BUF_SZ) || !avi.isMjpeg ||
      avi.width > 320 || avi.height > 240) {
    avi.close();
    message("Unsupported file", "Need MJPEG <=320x240");
    return PLAY_BAD;
  }
  if (avi.hasAudio && (avi.audioFormat != 1 || avi.channels < 1 || avi.channels > 2 ||
                       avi.bits != 16 || avi.sampleRate < 8000 || avi.sampleRate > 48000)) {
    avi.close();
    message("Unsupported audio", "Need pcm_s16le");
    return PLAY_BAD;
  }
  const uint32_t durMs = (uint32_t)((uint64_t)avi.totalFrames * avi.usPerFrame / 1000);
  const char *src = sourceOf(path);
  startRequests();
  gfx->fillScreen(C_BLACK);

  uint32_t posMs = resumeGet(path);
  if (posMs) {
    uint32_t frame = (uint32_t)((uint64_t)posMs * 1000 / avi.usPerFrame);
    if (!avi.seekFrame(frame)) { avi.seekFrame(0); posMs = 0; frame = 0; }
    avi.index = frame;
  }
  MediaClock clock;
  startPipeline(clock);

  bool fresh = true, needFrame = true, finished = false;
  Hud lastHud = {};

  while (!stopRequested && !skipDelta) {
    playbackKeys(pollInput());
    if (usbLost(path)) stopRequested = true;
    if (stopRequested || skipDelta) break;

    const bool wantHud = hudWanted();
    if (seekDeltaMs) {
      int64_t target = (int64_t)posMs + seekDeltaMs;
      seekDeltaMs = 0;
      if (durMs && target > (int64_t)durMs - 1000) target = (int64_t)durMs - 1000;
      if (target < 0) target = 0;
      stopPipeline();
      displayWaitIdle();
      uint32_t frame = (uint32_t)(target * 1000 / avi.usPerFrame);
      if (!avi.seekFrame(frame)) { avi.seekFrame(0); frame = 0; }
      avi.index = frame;
      posMs = (uint32_t)((uint64_t)frame * avi.usPerFrame / 1000);
      startPipeline(clock);
      needFrame = true;
      continue;
    }

    Hud hud = makeHud(name, posMs, durMs, wantHud, src);
    if (paused && !needFrame) {
      clock.now();
      if (!sameHud(hud, lastHud)) {   // also removes it, no re-decode
        Shot s = {};
        s.fb = -1;
        s.hud = hud;
        show(s);
        lastHud = hud;
      }
      delay(10);
      continue;
    }

    Frame f;
    if (xQueueReceive(readyQ, &f, pdMS_TO_TICKS(15)) != pdTRUE) continue;
    if (f.slot < 0) { readerActive = false; finished = true; break; }
    int64_t due = (int64_t)f.index * avi.usPerFrame;

    // too late and another frame is waiting: skip to catch up
    if (!needFrame && clock.now() > due + 2 * (int64_t)avi.usPerFrame &&
        uxQueueMessagesWaiting(readyQ)) {
      xQueueSend(freeQ, &f.slot, 0);
      continue;
    }
    int target;
    if (xQueueReceive(fbFreeQ, &target, pdMS_TO_TICKS(3000)) != pdTRUE) stuck("display");
    Shot s = {};
    bool ok = decode(f, target, s);
    xQueueSend(freeQ, &f.slot, 0);
    if (!ok) { xQueueSend(fbFreeQ, &target, 0); continue; }

    uint32_t waitStart = millis();
    while (!needFrame && clock.now() < due &&
           millis() - waitStart < 500 + avi.usPerFrame / 1000)
      vTaskDelay(1);
    posMs = (uint32_t)(due / 1000);
    s.hud = makeHud(name, posMs, durMs, wantHud, src);
    s.fresh = fresh;
    fresh = needFrame = false;
    lastHud = s.hud;
    show(s);
  }

  if (finished && !stopRequested && !skipDelta && avi.hasAudio && !paused) {
    uint32_t t = millis();             // let the tail of the audio play
    while (!(xStreamBufferIsEmpty(audioSB) && audioStarved) && millis() - t < 3000) delay(5);
    delay(80);
  }
  stopPipeline();
  displayWaitIdle();
  audioSilence();                      // zeros into I2S before the file goes away
  avi.close();                         // the only close, after decoding ended
  PlayResult result = requested(finished);
  resumePut(path, result == PLAY_DONE ? 0 : posMs, durMs);   // DONE clears it
  return result;
}

// --------------------------------------------------------------------- wav
// Offset of the first sample. WavFile has already validated the file.
static off_t wavDataStart(int fd) {
  uint8_t h[8];
  off_t at = 12;
  while (lseek(fd, at, SEEK_SET) >= 0 && ::read(fd, h, 8) == 8) {
    if (!memcmp(h, "data", 4)) return at + 8;
    uint32_t size = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
    at += 8 + size + (size & 1);
  }
  return -1;
}

static PlayResult playWav(const std::string &path, const char *name) {
  WavFile info;
  bool ok = info.open(path.c_str());
  info.close();
  int fd = ok ? ::open(path.c_str(), O_RDONLY) : -1;
  off_t data = fd >= 0 ? wavDataStart(fd) : -1;
  if (data < 0) {
    if (fd >= 0) ::close(fd);
    message("Unsupported WAV", "Need 16-bit PCM");
    return PLAY_BAD;
  }
  const uint32_t frameBytes = info.channels * 2;
  const uint32_t bytesPerSec = info.rate * frameBytes;
  const uint32_t durMs = (uint32_t)((uint64_t)info.dataBytes * 1000 / bytesPerSec);
  const char *src = sourceOf(path);
  startRequests();

  gfx->fillScreen(C_BLACK);
  gfx->setTextSize(2);
  gfx->setTextColor(C_GREEN);
  gfx->setCursor(10, 60);
  gfx->print("Now playing");
  gfx->setTextColor(C_WHITE);
  size_t len = strlen(name);
  for (size_t i = 0, row = 0; i < len && row < 4; i += 25, row++) {
    gfx->setCursor(10, 90 + row * 20);
    gfx->printf("%.25s", name + i);
  }

  uint32_t offset = 0, from = 0;       // bytes read / position playback began
  size_t have = 0, sent = 0;
  auto jump = [&](uint32_t ms) {
    audioStop();
    audioPrepare(info.rate, info.channels);
    uint64_t at = (uint64_t)ms * bytesPerSec / 1000;
    if (at > info.dataBytes) at = info.dataBytes;
    offset = from = (uint32_t)(at - at % frameBytes);
    lseek(fd, data + offset, SEEK_SET);
    have = sent = 0;
    audioRun = true;
  };
  jump(resumeGet(path));

  uint32_t posMs = 0, emptyAt = 0;
  bool finished = false, fresh = true;
  Hud lastHud = {};

  while (!stopRequested && !skipDelta && !finished) {
    posMs = (uint32_t)((uint64_t)from * 1000 / bytesPerSec +
                       (uint64_t)audioConsumed * 1000 / info.rate);
    playbackKeys(pollInput());
    if (usbLost(path)) stopRequested = true;
    if (stopRequested || skipDelta) break;
    if (seekDeltaMs) {
      int64_t target = (int64_t)posMs + seekDeltaMs;
      seekDeltaMs = 0;
      if (target > (int64_t)durMs - 1000) target = (int64_t)durMs - 1000;
      jump(target > 0 ? (uint32_t)target : 0);
      emptyAt = 0;
      continue;
    }

    Hud hud = makeHud(name, posMs, durMs, true, src);   // always visible for audio
    if (!sameHud(hud, lastHud)) {
      Shot s = {};
      s.fb = -1;
      s.hud = hud;
      s.fresh = fresh;
      fresh = false;
      show(s);
      lastHud = hud;
    }

    if (sent == have && offset < info.dataBytes) {
      size_t want = min((uint32_t)WAV_CHUNK, info.dataBytes - offset);
      ssize_t r = ::read(fd, ioBuf, want);
      have = r > 0 ? r : 0;
      sent = 0;
      offset = r > 0 ? offset + r : info.dataBytes;
    }
    if (sent < have) {
      sent += xStreamBufferSend(audioSB, ioBuf + sent, have - sent, pdMS_TO_TICKS(10));
    } else {
      if (offset >= info.dataBytes && !paused && xStreamBufferIsEmpty(audioSB) && audioStarved) {
        if (!emptyAt) emptyAt = millis() | 1;
        else if (millis() - emptyAt > 80) finished = true;
      }
      delay(5);
    }
  }
  audioStop();
  displayWaitIdle();
  audioSilence();
  ::close(fd);
  PlayResult result = requested(finished);
  resumePut(path, result == PLAY_DONE ? 0 : posMs, durMs);
  return result;
}

// ------------------------------------------------------------ image viewer
static uint16_t *imgBuf = nullptr;     // decoded RGB565, OPI PSRAM
static int imgW = 0, imgH = 0;         // decoded size
static int imgFullW = 0, imgFullH = 0; // size stored in the file

static void imgFree() {
  heap_caps_free(imgBuf);              // NULL is fine
  imgBuf = nullptr;
}

static uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t rd32(const uint8_t *p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Reads through the DMA-capable ioBuf, so PSRAM targets work on SD and USB.
static bool readFull(int fd, uint8_t *dst, size_t n) {
  while (n) {
    size_t c = n < IO_BUF_SZ ? n : IO_BUF_SZ;
    ssize_t r = ::read(fd, ioBuf, c);
    if (r <= 0) return false;
    memcpy(dst, ioBuf, r);
    dst += r;
    n -= r;
  }
  return true;
}

static bool imgAlloc(size_t bytes) {
  if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < bytes + 65536) return false;
  imgBuf = (uint16_t *)heap_caps_aligned_alloc(16, (bytes + 15) & ~(size_t)15, MALLOC_CAP_SPIRAM);
  return imgBuf != nullptr;
}

static void maskInfo(uint32_t m, int &sh, uint32_t &mx) {
  sh = 0;
  mx = 0;
  if (!m) return;
  while (!((m >> sh) & 1)) sh++;
  mx = m >> sh;
}

static inline uint8_t maskComp(uint32_t v, uint32_t m, int sh, uint32_t mx) {
  return mx ? (uint8_t)((((v & m) >> sh) * 255 + mx / 2) / mx) : 0;
}

static inline uint16_t pack565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

static inline uint32_t div255(uint32_t x) { return (x + 1 + (x >> 8)) >> 8; }

// 8-bit RGB to RGB565 with 4x4 ordered dithering. Plain truncation darkens the
// picture slightly and tints smooth highlights green or magenta, because green
// has one bit more than red and blue. 0 and 255 still map to 0x0000 / 0xFFFF.
static inline uint16_t dither565(uint32_t r, uint32_t g, uint32_t b, int x, int y) {
  static const uint8_t bayer[4][4] = {
      {0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  const uint32_t t = bayer[y & 3][x & 3] * 16 + 8;
  return (div255(r * 31 + t) << 11) | (div255(g * 63 + t) << 5) | div255(b * 31 + t);
}

// JPEG stills go through the ROM's TJpgDec: it reads the file in small pieces
// (no 8 MB input buffer), saturates every colour channel, and can shrink by
// 1/2, 1/4 or 1/8 while decoding.
static UINT jpgIn(JDEC *jd, BYTE *buf, UINT n) {
  JpegSrc *s = (JpegSrc *)jd->device;
  UINT done = 0;
  while (done < n) {
    if (s->pos == s->have) {
      ssize_t r = ::read(s->fd, ioBuf, IO_BUF_SZ);
      if (r <= 0) break;
      s->have = r;
      s->pos = 0;
    }
    const size_t c = min((size_t)(n - done), s->have - s->pos);
    if (buf) memcpy(buf + done, ioBuf + s->pos, c);      // null = skip
    s->pos += c;
    done += c;
  }
  return done;
}

static UINT jpgOut(JDEC *jd, void *bitmap, JRECT *r) {
  JpegSrc *s = (JpegSrc *)jd->device;
  const uint8_t *p = (const uint8_t *)bitmap;            // R, G, B bytes
  for (int y = r->top; y <= r->bottom; y++)
    for (int x = r->left; x <= r->right; x++, p += 3)
      if (x < imgW && y < imgH) imgBuf[(size_t)y * imgW + x] = dither565(p[0], p[1], p[2], x, y);
  if (millis() - s->polled > 50) {                       // keep the pad alive
    s->polled = millis();
    if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) s->cancel = true;
    vTaskDelay(1);
  }
  return s->cancel ? 0 : 1;
}

// Fallback for what the ROM decoder rejects (greyscale, unusual sampling):
// esp_new_jpeg with the whole file in PSRAM, up to 1600x1200.
static bool loadJpegSimd(int fd, size_t sz, const char **err) {
  if (lseek(fd, 0, SEEK_SET) < 0) { *err = "Read error"; return false; }
  uint8_t *in = (uint8_t *)heap_caps_aligned_alloc(16, (sz + 15) & ~(size_t)15, MALLOC_CAP_SPIRAM);
  bool ok = false;
  if (!in) *err = "Out of PSRAM";
  else if (!readFull(fd, in, sz)) *err = "Read error";
  else {
    jpeg_dec_io_t io = {};
    jpeg_dec_header_info_t info = {};
    io.inbuf = in;
    io.inbuf_len = sz;
    int need = 0;
    if (jpeg_dec_parse_header(jpeg, &io, &info) != JPEG_ERR_OK) *err = "Progressive/unsupported";
    else if ((uint32_t)info.width * info.height > IMG_MAX_PIXELS) *err = "Too big for this type";
    else if (jpeg_dec_get_outbuf_len(jpeg, &need) != JPEG_ERR_OK) *err = "JPEG header error";
    else if (!imgAlloc(max((size_t)need, (size_t)info.width * info.height * 2))) *err = "Out of PSRAM";
    else {
      io.outbuf = (uint8_t *)imgBuf;
      if (jpeg_dec_process(jpeg, &io) != JPEG_ERR_OK) *err = "JPEG decode failed";
      else {
        imgW = imgFullW = info.width;
        imgH = imgFullH = info.height;
        ok = true;
      }
    }
  }
  heap_caps_free(in);
  return ok;
}

// On failure *err says why; *err == nullptr means the user cancelled.
static bool loadJpeg(const std::string &path, const char **err) {
  int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) { *err = "Cannot open file"; return false; }
  off_t sz = lseek(fd, 0, SEEK_END);
  lseek(fd, 0, SEEK_SET);
  if (sz <= 0 || (uint32_t)sz > IMG_FILE_MAX) {
    ::close(fd);
    *err = "JPEG over 8 MB";
    return false;
  }
  void *pool = heap_caps_malloc(JPG_POOL, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!pool) { ::close(fd); *err = "Out of RAM"; return false; }

  JpegSrc src = {fd, 0, 0, millis(), false};
  JDEC jd;
  bool ok = false;
  if (jd_prepare(&jd, jpgIn, pool, JPG_POOL, &src) != JDR_OK) {      // header only
    ok = loadJpegSimd(fd, sz, err);
  } else {
    int scale = 0;                   // smallest shrink that fits 1600x1200
    while (scale < 3 && ((jd.width >> scale) > IMG_MAX_W || (jd.height >> scale) > IMG_MAX_H))
      scale++;
    imgFullW = jd.width;
    imgFullH = jd.height;
    imgW = jd.width >> scale;
    imgH = jd.height >> scale;
    if (imgW < 1 || imgH < 1 || imgW > IMG_MAX_W || imgH > IMG_MAX_H) *err = "Image too large";
    else if (!imgAlloc((size_t)imgW * imgH * 2)) *err = "Out of PSRAM";
    else {
      memset(imgBuf, 0, (size_t)imgW * imgH * 2);
      const JRESULT r = jd_decomp(&jd, jpgOut, scale);
      if (src.cancel) *err = nullptr;
      else if (r != JDR_OK) *err = "JPEG decode failed";
      else ok = true;
    }
  }
  heap_caps_free(pool);
  ::close(fd);
  if (!ok) imgFree();
  return ok;
}

// Uncompressed 24-bit, 32-bit and 16-bit (555 or 565 bit-fields) BMP. Huge
// images are decimated by an integer factor so the result fits IMG_MAX_PIXELS.
static bool loadBmp(const std::string &path, const char **err) {
  int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) { *err = "Cannot open file"; return false; }
  uint8_t h[66];
  uint8_t *row = nullptr;
  bool ok = false;
  do {
    if (!readFull(fd, h, sizeof(h)) || h[0] != 'B' || h[1] != 'M') { *err = "Not a BMP"; break; }
    const uint32_t dataOff = rd32(h + 10), dib = rd32(h + 14);
    const int32_t w = (int32_t)rd32(h + 18), hh = (int32_t)rd32(h + 22);
    const uint16_t bpp = rd16(h + 28);
    const uint32_t comp = rd32(h + 30);
    const bool topDown = hh < 0;
    const uint32_t ah = topDown ? (uint32_t)(-hh) : (uint32_t)hh;
    if (dib < 40 || w <= 0 || w > 16384 || ah == 0 || ah > 16384) { *err = "Unsupported BMP"; break; }
    if (!(bpp == 24 || bpp == 32 || bpp == 16) ||
        !(comp == 0 || (comp == 3 && bpp == 16))) { *err = "Need 16/24-bit BMP"; break; }

    uint32_t rm = 0x7C00, gm = 0x03E0, bm = 0x001F;       // 16-bit default: 555
    if (comp == 3) { rm = rd32(h + 54); gm = rd32(h + 58); bm = rd32(h + 62); }
    int rs, gs, bs;
    uint32_t rx, gx, bx;
    maskInfo(rm, rs, rx); maskInfo(gm, gs, gx); maskInfo(bm, bs, bx);

    uint32_t f = 1;
    while ((uint64_t)(w / f) * (ah / f) > IMG_MAX_PIXELS) f++;
    const uint32_t ow = w / f, oh = ah / f;
    if (!ow || !oh) { *err = "Unsupported BMP"; break; }
    const uint32_t stride = (((uint32_t)w * bpp + 31) / 32) * 4;
    if (!imgAlloc((size_t)ow * oh * 2)) { *err = "Out of PSRAM"; break; }
    row = (uint8_t *)heap_caps_malloc(stride, MALLOC_CAP_SPIRAM);
    if (!row) { *err = "Out of PSRAM"; break; }
    if (lseek(fd, dataOff, SEEK_SET) < 0) { *err = "Bad BMP"; break; }

    bool good = true;
    for (uint32_t fr = 0; fr < ah && good; fr++) {           // file order, forward only
      const uint32_t sy = topDown ? fr : ah - 1 - fr;        // picture row
      if (sy % f != 0 || sy / f >= oh) {
        good = lseek(fd, stride, SEEK_CUR) >= 0;
        continue;
      }
      if (!readFull(fd, row, stride)) { good = false; break; }
      uint16_t *o = imgBuf + (size_t)(sy / f) * ow;
      for (uint32_t ox = 0; ox < ow; ox++) {
        const uint8_t *p = row + (size_t)ox * f * (bpp / 8);
        if (bpp == 16) {
          uint32_t v = rd16(p);
          o[ox] = pack565(maskComp(v, rm, rs, rx), maskComp(v, gm, gs, gx), maskComp(v, bm, bs, bx));
        } else {
          o[ox] = dither565(p[2], p[1], p[0], ox, sy / f);    // BGR(A)
        }
      }
    }
    if (!good) { *err = "Truncated BMP"; break; }
    imgW = ow;
    imgH = oh;
    imgFullW = w;
    imgFullH = ah;
    ok = true;
  } while (false);
  heap_caps_free(row);
  ::close(fd);
  if (!ok) imgFree();
  return ok;
}

static float imgFit() {
  return fminf(320.0f / imgW, 240.0f / imgH);
}

// Keep the view inside the image; a side that fits the screen is centred.
static void clampView(ImgView &v) {
  const float S = imgFit() * v.zoom;
  const float hw = 160.0f / S, hh = 120.0f / S;
  v.cx = imgW <= 2 * hw ? imgW / 2.0f : fminf(fmaxf(v.cx, hw), imgW - hw);
  v.cy = imgH <= 2 * hh ? imgH / 2.0f : fminf(fmaxf(v.cy, hh), imgH - hh);
}

// Source columns or rows [from, to) behind one screen pixel; from < 0 = outside.
static void imgSpan(float start, float inv, int limit, int &from, int &to) {
  const float mid = start + 0.5f * inv;
  if (mid < 0 || mid >= limit) { from = to = -1; return; }
  if (inv <= 1.0f) { from = (int)mid; to = from + 1; return; }   // magnifying
  from = start > 0 ? (int)start : 0;
  to = min((int)(start + inv), limit);
  if (to <= from) to = from + 1;
}

// Renders the view into fb[0] (idle while no video plays) and shows it.
static void imgRender(const ImgView &v, bool info, const char *name, const char *src) {
  uint16_t *o = fb[0];
  const float S = imgFit() * v.zoom, inv = 1.0f / S;
  const float x0 = v.cx - 160.0f * inv, y0 = v.cy - 120.0f * inv;
  static int left[SCR_W], right[SCR_W];
  for (int sx = 0; sx < SCR_W; sx++) imgSpan(x0 + sx * inv, inv, imgW, left[sx], right[sx]);
  for (int sy = 0; sy < SCR_H; sy++) {
    uint16_t *line = o + sy * SCR_W;
    int top, bottom;
    imgSpan(y0 + sy * inv, inv, imgH, top, bottom);
    if (top < 0) { memset(line, 0, SCR_W * 2); continue; }
    for (int sx = 0; sx < SCR_W; sx++) {
      const int a = left[sx], b = right[sx];
      if (a < 0) { line[sx] = 0; continue; }
      const uint32_t n = (uint32_t)(b - a) * (bottom - top);
      if (n == 1) { line[sx] = imgBuf[(size_t)top * imgW + a]; continue; }   // as is
      uint32_t r = 0, g = 0, bl = 0;               // every covered pixel counts
      for (int y = top; y < bottom; y++) {
        const uint16_t *p = imgBuf + (size_t)y * imgW + a;
        for (int x = a; x < b; x++, p++) {
          r += *p >> 11;
          g += (*p >> 5) & 63;
          bl += *p & 31;
        }
      }
      line[sx] = dither565((r * 255 + n * 31 / 2) / (n * 31), (g * 255 + n * 63 / 2) / (n * 63),
                           (bl * 255 + n * 31 / 2) / (n * 31), sx, sy);
    }
  }
  if (info) {                                      // composed before the blit
    char size[24], line[54];
    if (imgW != imgFullW || imgH != imgFullH)
      snprintf(size, sizeof(size), "%dx%d>%dx%d", imgFullW, imgFullH, imgW, imgH);
    else
      snprintf(size, sizeof(size), "%dx%d", imgW, imgH);
    snprintf(line, sizeof(line), "%-20.20s %s %dx %s", name, size, v.zoom, src);
    const Canvas c = {o, 0, 0, SCR_W, SCR_H};
    cvStipple(c, SCR_H - INFO_H, SCR_H);
    cvText(c, 4, SCR_H - INFO_H + 1, line);
  }
  gfx->draw16bitRGBBitmap(0, 0, o, 320, 240);
}

// Hand-written RGB565 values sent the same way as video. If this looks wrong,
// the cause is the panel or wiring, not a photo or a decoder.
static void testCard() {
  uint16_t *o = fb[0];
  const Canvas c = {o, 0, 0, SCR_W, SCR_H};
  cvFill(c, 0, 0, SCR_W, SCR_H, C_BLACK);
  cvFill(c, 0, 0, 160, 60, C_WHITE);
  cvFill(c, 160, 0, 160, 60, C_YELLOW);
  for (int i = 0; i < 8; i++) {                    // highlight steps, neutral
    const int v = 31 - i;
    cvFill(c, i * 40, 62, 40, 40, (v << 11) | ((v * 2 + 1) << 5) | v);
  }
  for (int i = 0; i < 32; i++) {                   // full ramps
    cvFill(c, i * 10, 106, 10, 24, (i << 11) | ((i * 63 / 31) << 5) | i);
    cvFill(c, i * 10, 132, 10, 24, i << 11);
    cvFill(c, i * 10, 158, 10, 24, (i * 63 / 31) << 5);
    cvFill(c, i * 10, 184, 10, 24, i);
  }
#if TFT_IS_ST7789
  cvText(c, 4, 214, "TRIANGLE: back to photo");
#else
  cvText(c, 4, 214, oldPanelSetup ? "Panel setup: OLD (library default)"
                                  : "Panel setup: NEW (gamma table)");
  cvText(c, 4, 226, "CROSS: old/new   TRIANGLE: back to photo");
#endif
  gfx->draw16bitRGBBitmap(0, 0, o, SCR_W, SCR_H);
}

static void switchPanelSetup() {
#if !TFT_IS_ST7789
  oldPanelSetup = !oldPanelSetup;
  bus->sendCommand(ILI9341_SWRESET);    // start both tables from the same state
  delay(ILI9341_RST_DELAY);
  if (oldPanelSetup)
    bus->batchOperation(ili9341_type1_init_operations, sizeof(ili9341_type1_init_operations));
  else
    bus->batchOperation(ili9341_type2_init_operations, sizeof(ili9341_type2_init_operations));
  delay(ILI9341_SLPOUT_DELAY);
  gfx->invertDisplay(false);
  gfx->setRotation(TFT_ROTATION);
  gfx->drawPixel(1, 1, C_BLACK);        // makes the library resend its window
#endif
}

// PLAY_STOP = back to the browser; PLAY_NEXT / PLAY_PREV = neighbouring image.
static PlayResult viewImage(const std::string &path, const char *name) {
  const char *err = "";
  message("Loading image...");
  bool ok = hasExt(name, ".bmp") ? loadBmp(path, &err) : loadJpeg(path, &err);
  if (!ok) {
    if (!err) return PLAY_STOP;        // cancelled while loading
    message("Cannot show image", err);
    return PLAY_BAD;
  }
  ImgView v = {imgW / 2.0f, imgH / 2.0f, 1};
  bool info = false, dirty = true, card = false;
  uint32_t lastPan = 0;
  PlayResult result = PLAY_STOP;

  for (;;) {
    uint16_t k = pollInput();
    if (usbLost(path) || (k & (PAD_CIRCLE | PAD_SQUARE))) break;
    if (k & PAD_R1) { result = PLAY_NEXT; break; }
    if (k & PAD_L1) { result = PLAY_PREV; break; }
    if (k & PAD_TRIANGLE) { card = !card; dirty = true; }
    if (card) {
      if (k & PAD_CROSS) { switchPanelSetup(); dirty = true; }
      if (dirty) { testCard(); dirty = false; }
      delay(10);
      continue;
    }
    if (k & PAD_L3) { info = !info; dirty = true; }
    if ((k & (PAD_CROSS | PAD_R2)) && v.zoom < 4) { v.zoom++; dirty = true; }
    if ((k & PAD_L2) && v.zoom > 1) { v.zoom--; dirty = true; }

    if (v.zoom > 1 && millis() - lastPan >= 16) {
      lastPan = millis();
      float dx = 0, dy = 0;
      if (padDpad & PAD_LEFT)  dx -= 1;
      if (padDpad & PAD_RIGHT) dx += 1;
      if (padDpad & PAD_UP)    dy -= 1;
      if (padDpad & PAD_DOWN)  dy += 1;
      if (abs((int)padSX) > 28) dx += padSX / 110.0f;
      if (abs((int)padSY) > 28) dy += padSY / 110.0f;
      if (dx != 0 || dy != 0) {
        const ImgView before = v;
        const float step = 14.0f / (imgFit() * v.zoom);    // 14 screen px per frame
        v.cx += dx * step;
        v.cy += dy * step;
        clampView(v);
        if (v.cx != before.cx || v.cy != before.cy) dirty = true;
      }
    }
    if (dirty) {
      clampView(v);
      imgRender(v, info, name, sourceOf(path));
      dirty = false;
    } else {
      delay(5);
    }
  }
  imgFree();                           // PSRAM is released on every way out
  return result;
}

// ------------------------------------------------------------- text reader
// The file stays on the drive. Only an index of line starts (4 bytes per line)
// is kept in PSRAM, built 32 KB at a time while the first page is already shown.
static uint8_t txtWin[TXT_WIN] __attribute__((aligned(4)));
static char txtXl[TXT_XL];
static bool txtWrapPref = true, txtWrap = true, txtBars = true;
static int txtTheme = 0;
static std::vector<Bookmark> bookmarks;          // RAM only, like resume

static uint32_t txtAvail(const TextDoc &d) {     // lines that are complete
  return d.done ? d.n : (d.n ? d.n - 1 : 0);
}

static void txtIndexStep(TextDoc &d) {
  if (d.done) return;
  const size_t want = min((uint32_t)IO_BUF_SZ, d.size - d.scanned);
  ssize_t r = -1;
  if (lseek(d.fd, d.scanned, SEEK_SET) >= 0) r = ::read(d.fd, ioBuf, want);
  if (r <= 0) {
    d.bad = d.done = true;
    d.size = d.scanned;
    return;
  }
  for (ssize_t i = 0; i < r; i++) {
    const uint8_t c = ioBuf[i];
    // new line after '\n', or forced (not inside a UTF-8 character)
    if (d.brk || (d.seg >= TXT_SEG && (c & 0xC0) != 0x80) || d.seg >= TXT_SEG + 3) {
      if (d.n == d.cap) {
        d.full = d.done = true;
        d.size = d.scanned + i;
        return;
      }
      d.off[d.n++] = d.scanned + i;
      d.seg = 0;
      d.brk = false;
    }
    d.seg++;
    if (c == '\n') d.brk = true;
  }
  d.scanned += r;
  if (d.scanned >= d.size) d.done = true;
}

// Index until `line` is available. false = cancelled with Circle / Square.
static bool txtEnsure(TextDoc &d, uint32_t line) {
  uint32_t shown = millis();
  while (!d.done && txtAvail(d) <= line) {
    txtIndexStep(d);
    if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) return false;
    if (millis() - shown > 300) {
      shown = millis();
      char pct[24];
      snprintf(pct, sizeof(pct), "%u%%   O: cancel",
               (unsigned)((uint64_t)d.scanned * 100 / d.size));
      message("Indexing...", pct);
    }
    delay(1);
  }
  return true;
}

static const uint8_t *txtBytes(TextDoc &d, uint32_t off, uint32_t len) {
  if (off < d.winPos || off + len > d.winPos + d.winLen) {
    d.winPos = off > TXT_WIN / 2 ? (off - TXT_WIN / 2) & ~511u : 0;
    d.winLen = 0;
    if (lseek(d.fd, d.winPos, SEEK_SET) < 0) return nullptr;
    while (d.winLen < TXT_WIN) {
      ssize_t r = ::read(d.fd, txtWin + d.winLen, TXT_WIN - d.winLen);
      if (r <= 0) break;
      d.winLen += r;
    }
    if (off + len > d.winPos + d.winLen) return nullptr;
  }
  return txtWin + (off - d.winPos);
}

// Line i as printable ASCII in txtXl; returns its length. Tabs are expanded,
// common UTF-8 punctuation is converted, other non-ASCII shows as '?'.
static int txtExpand(TextDoc &d, uint32_t i) {
  if (i >= d.n) return 0;
  const uint32_t from = d.off[i], to = i + 1 < d.n ? d.off[i + 1] : d.size;
  const uint32_t len = min(to - from, (uint32_t)(TXT_SEG + 3));
  const uint8_t *p = txtBytes(d, from, len);
  if (!p) { d.bad = true; return 0; }
  int o = 0;
  for (uint32_t k = 0; k < len && o < TXT_XL - 5;) {
    const uint8_t c = p[k++];
    if (c == '\t') {
      do txtXl[o++] = ' '; while (o & 3);
    } else if (c == '\r' || c == '\n') {
      continue;
    } else if (c < 32 || c == 127) {
      txtXl[o++] = '.';
    } else if (c < 128) {
      txtXl[o++] = c;
    } else {
      int more = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : 0;
      uint32_t cp = c & (0x3F >> more);
      for (; more && k < len && (p[k] & 0xC0) == 0x80; more--) cp = (cp << 6) | (p[k++] & 0x3F);
      if (cp == 0x2018 || cp == 0x2019) txtXl[o++] = '\'';
      else if (cp == 0x201C || cp == 0x201D) txtXl[o++] = '"';
      else if (cp == 0x2013 || cp == 0x2014 || cp == 0x2212) txtXl[o++] = '-';
      else if (cp == 0x2022 || cp == 0x00B7) txtXl[o++] = '*';
      else if (cp == 0x00A0) txtXl[o++] = ' ';
      else if (cp == 0x2026) { memcpy(txtXl + o, "...", 3); o += 3; }
      else txtXl[o++] = '?';
    }
  }
  txtXl[o] = 0;
  return o;
}

// One wrapped row of txtXl: returns where it ends, `next` = start of the next.
static int txtBreak(int len, int start, int &next) {
  if (len - start <= TXT_COLS) return next = len;
  for (int i = start + TXT_COLS; i > start + TXT_COLS / 2; i--)
    if (txtXl[i] == ' ') { next = i + 1; return i; }
  return next = start + TXT_COLS;
}

static int txtRows(TextDoc &d, uint32_t line) {
  if (!txtWrap) return 1;
  const int len = txtExpand(d, line);
  int rows = 0, at = 0;
  do { txtBreak(len, at, at); rows++; } while (at < len);
  return rows;
}

static bool txtUp(TextDoc &d, TextPos &p) {
  if (p.sub > 0) p.sub--;
  else if (p.line > 0) { p.line--; p.sub = txtRows(d, p.line) - 1; }
  else return false;
  return true;
}

// Display rows from p to the end of the file, counted no further than limit.
static int txtBelow(TextDoc &d, const TextPos &p, int limit) {
  int total = txtRows(d, p.line) - p.sub;
  for (uint32_t l = p.line + 1; total < limit && l < txtAvail(d); l++) total += txtRows(d, l);
  return total;
}

static void txtScroll(TextDoc &d, TextPos &p, int delta, int vis) {
  for (; delta < 0 && txtUp(d, p); delta++) {}
  for (; delta > 0 && txtBelow(d, p, vis + 1) > vis; delta--) {
    if (p.sub + 1 < txtRows(d, p.line)) p.sub++;
    else { p.line++; p.sub = 0; }
  }
}

static void txtSizeText(char *out, size_t cap, uint32_t b) {
  if (b < 1024) snprintf(out, cap, "%luB", (unsigned long)b);
  else if (b < 1024 * 1024) snprintf(out, cap, "%.1fK", b / 1024.0f);
  else snprintf(out, cap, "%.1fM", b / 1048576.0f);
}

// Draws one page into fb[0] and sends it in one transfer (no flicker).
// Returns the longest visible line, the limit for horizontal scrolling.
static int txtRender(TextDoc &d, const TextPos &top, int hcol, const char *name) {
  //                                   dark     green    paper
  static const uint16_t bgs[]   = {C_BLACK, C_BLACK, 0xF79B};
  static const uint16_t fgs[]   = {0xDEFB,  0x47E8,  0x2104};
  static const uint16_t heads[] = {C_CYAN,  C_WHITE, 0x0015};
  static const uint16_t errs[]  = {0xFA8A,  0xFA8A,  0xB000};
  static const uint16_t warns[] = {C_YELLOW, C_YELLOW, 0x9A60};
  const Canvas c = {fb[0], 0, 0, SCR_W, SCR_H};
  cvFill(c, 0, 0, SCR_W, SCR_H, bgs[txtTheme]);

  const int vis = txtBars ? 17 : 20;
  const bool md = hasExt(name, ".md"), log = hasExt(name, ".log");
  uint32_t line = top.line, lastEnd = 0;
  int y = txtBars ? 15 : 0, row = 0, sub = top.sub, longest = 0;
  while (row < vis && line < txtAvail(d)) {
    const int len = txtExpand(d, line);
    longest = max(longest, len);
    uint16_t color = fgs[txtTheme];
    if (md && txtXl[0] == '#') color = heads[txtTheme];
    if (log) {
      if (strstr(txtXl, "ERR") || strstr(txtXl, "FAIL") || strstr(txtXl, "E ("))
        color = errs[txtTheme];
      else if (strstr(txtXl, "WARN") || strstr(txtXl, "W ("))
        color = warns[txtTheme];
    }
    int at = 0, skip = sub;
    do {
      char out[TXT_COLS + 1];
      int from = at, end;
      if (txtWrap) {
        end = txtBreak(len, at, at);
      } else {
        from = min(hcol, len);
        end = min(from + TXT_COLS, len);
        at = len;
      }
      if (skip > 0) { skip--; continue; }
      memcpy(out, txtXl + from, end - from);
      out[end - from] = 0;
      cvGlyphs(c, 1, y, out, color);
      y += FONT_H;
      row++;
    } while (at < len && row < vis);
    lastEnd = line + 1 < d.n ? d.off[line + 1] : d.size;
    line++;
    sub = 0;
  }
  if (!d.n) cvGlyphs(c, 1, y, "(empty file)", fgs[txtTheme]);

  if (txtBars) {
    char size[12], info[TXT_COLS + 1], total[16];
    txtSizeText(size, sizeof(size), d.bytes);
    cvFill(c, 0, 0, SCR_W, 14, C_NAVY);
    snprintf(info, sizeof(info), "%-44.44s %8s", name, size);
    cvGlyphs(c, 1, 1, info, C_WHITE);
    snprintf(total, sizeof(total), "%lu%s", (unsigned long)txtAvail(d),
             d.full ? " max" : d.done ? "" : "+");
    const unsigned pct = d.size ? (unsigned)((uint64_t)lastEnd * 100 / d.size) : 100;
    snprintf(info, sizeof(info), "L%lu/%s %u%% %s%s",
             (unsigned long)(d.n ? top.line + 1 : 0), total, pct,
             txtWrap ? "WRAP" : "H-SCROLL", d.bad ? " READ ERR" : "");
    cvFill(c, 0, SCR_H - 14, SCR_W, 14, C_NAVY);
    cvGlyphs(c, 1, SCR_H - 13, info, C_WHITE);
    const char *keys = "X:wrap L2/R2:ends O:exit";
    if (strlen(info) + strlen(keys) < TXT_COLS)
      cvGlyphs(c, SCR_W - 1 - (int)strlen(keys) * FONT_W, SCR_H - 13, keys, C_GRAY);
  }
  gfx->draw16bitRGBBitmap(0, 0, fb[0], SCR_W, SCR_H);
  return longest;
}

static void viewText(const std::string &path, const char *name) {
  message("Opening...");
  TextDoc d = {};
  d.fd = ::open(path.c_str(), O_RDONLY);
  const off_t sz = d.fd >= 0 ? lseek(d.fd, 0, SEEK_END) : -1;
  const char *err = nullptr;
  uint32_t start = 0;
  if (sz < 0) err = "Cannot open file";
  else {
    d.bytes = d.size = sz;
    uint8_t bom[3] = {};
    lseek(d.fd, 0, SEEK_SET);
    const ssize_t got = ::read(d.fd, bom, 3);
    if (got == 3 && bom[0] == 0xEF && bom[1] == 0xBB && bom[2] == 0xBF) start = 3;
    if (got >= 2 && ((bom[0] == 0xFF && bom[1] == 0xFE) || (bom[0] == 0xFE && bom[1] == 0xFF)))
      err = "UTF-16 not supported";
    d.cap = min((uint32_t)sz + 1, (uint32_t)TXT_MAX_LINES);
    if (!err && !(d.off = (uint32_t *)heap_caps_malloc((size_t)d.cap * 4, MALLOC_CAP_SPIRAM)))
      err = "Out of PSRAM";
  }
  if (err) {
    if (d.fd >= 0) ::close(d.fd);
    message("Cannot read file", err);
    waitMs(2000);
    return;
  }
  d.scanned = start;
  if (start < d.size) d.off[d.n++] = start;
  else d.done = true;

  txtWrap = hasExt(name, ".csv") ? false : txtWrapPref;    // tables: no wrap
  int vis = txtBars ? 17 : 20;
  TextPos pos = {0, 0};
  uint32_t mark = 0;
  for (const auto &b : bookmarks)
    if (b.path == path) mark = b.line;

  bool open = txtEnsure(d, mark + 40), dirty = true;
  if (open && txtAvail(d)) pos.line = min(mark, txtAvail(d) - 1);
  int hcol = 0, longest = 0;
  Repeat rv = {0, 0}, rh = {0, 0};
  uint32_t drawnAt = 0;

  while (open) {
    const uint16_t k = pollInput();
    if (usbLost(path) || (k & (PAD_CIRCLE | PAD_SQUARE))) break;
    const TextPos before = pos;
    const int vd = heldVertical(40);
    // the further the stick is pushed, the faster it scrolls
    const uint32_t every = (padDpad & (PAD_UP | PAD_DOWN))
                               ? 45 : 170 - min(abs((int)padSY), 127);
    const int step = repeatStep(rv, vd, 300, every);
    const int page = k & PAD_R1 ? vis - 1 : k & PAD_L1 ? 1 - vis : 0;
    if ((step || page) && txtAvail(d)) {
      if (step + page > 0) txtEnsure(d, pos.line + 2 * vis + 2);
      txtScroll(d, pos, step + page, vis);
    }
    if ((k & PAD_L2) && txtAvail(d)) { pos = {0, 0}; hcol = 0; }
    if ((k & PAD_R2) && txtAvail(d)) {
      if (txtEnsure(d, UINT32_MAX)) {
        pos.line = txtAvail(d) - 1;
        pos.sub = txtRows(d, pos.line) - 1;
        for (int i = 1; i < vis && txtUp(d, pos); i++) {}
      }
      dirty = true;
    }
    if (k & PAD_CROSS) {
      txtWrap = !txtWrap;
      if (!hasExt(name, ".csv")) txtWrapPref = txtWrap;
      pos.sub = 0;
      hcol = 0;
      dirty = true;
    }
    if (k & PAD_L3) { txtBars = !txtBars; vis = txtBars ? 17 : 20; dirty = true; }
    if (k & PAD_TRIANGLE) { txtTheme = (txtTheme + 1) % 3; dirty = true; }
    const int side = repeatStep(rh, txtWrap ? 0 : heldHorizontal(48), 250, 80);
    if (side) {
      const int old = hcol;
      if (side < 0) hcol = max(0, hcol - 8);
      else hcol = max(hcol, min(hcol + 8, longest - TXT_COLS));
      if (hcol != old) dirty = true;
    }
    if (pos.line != before.line || pos.sub != before.sub) dirty = true;

    if (dirty) {
      txtEnsure(d, pos.line + vis + 2);
      // after a mode change do not leave empty rows below the last line
      if (txtAvail(d))
        while (txtBelow(d, pos, vis) < vis && txtUp(d, pos)) {}
      longest = txtRender(d, pos, hcol, name);
      dirty = false;
      drawnAt = millis();
    } else if (!d.done && !vd) {
      txtIndexStep(d);                                // finish the index while idle
      if (d.done || millis() - drawnAt > 700) dirty = true;
      delay(1);
    } else {
      delay(5);
    }
  }

  if (open) {                        // cancelled while opening: keep the old mark
    for (size_t i = 0; i < bookmarks.size(); i++)
      if (bookmarks[i].path == path) { bookmarks.erase(bookmarks.begin() + i); break; }
    if (pos.line) {
      bookmarks.push_back({path, pos.line});
      if (bookmarks.size() > TXT_MARKS) bookmarks.erase(bookmarks.begin());
    }
  }
  heap_caps_free(d.off);
  ::close(d.fd);
}

// ----------------------------------------------------------------- browser

static std::string cwd;              // "" = virtual ROOT
static std::vector<Entry> entries;
static int sel = 0;
static SortKey sortKey = S_NAME;
static bool sortDesc = false;
static bool timesLoaded = false;     // mtime read for the current folder
static bool listCut = false;         // folder holds more than MAX_ENTRIES
static const char *footNote = nullptr;

// Media only: decides where the player opens at boot.
static bool playable(const char *n) {
  const FileKind k = kindOf(n);
  return k == K_AV || k == K_IMG;
}

static bool hasPlayable(const std::string &dir) {
  DIR *d = opendir(dir.c_str());
  if (!d) return false;
  bool found = false;
  while (!found) {
    dirent *e = readdir(d);
    if (!e) break;
    found = e->d_type != DT_DIR && e->d_name[0] != '.' && playable(e->d_name);
  }
  closedir(d);
  return found;
}

// Where playback would start on a drive: /videos first, then /. "" = nothing.
static std::string playableDir(Drive d) {
  if (!storageMounted(d)) return "";
  std::string root = d == DRIVE_SD ? "/sd" : "/usb";
  if (hasPlayable(root + VIDEO_DIR)) return root + VIDEO_DIR;
  if (hasPlayable(root)) return root;
  return "";
}

static void loadRoot() {
  cwd = "";
  entries = {{"[SD]", E_DRIVE, 0}, {"[USB]", E_DRIVE, 0}};
  sel = 0;
}

// stat() searches the folder for each name, so this is done only for date sort.
static void loadTimes() {
  if (timesLoaded) return;
  if (entries.size() > 60) message("Reading dates...");
  for (size_t i = 0; i < entries.size(); i++) {
    Entry &e = entries[i];
    struct stat st;
    if (e.type != E_UP && stat((cwd + "/" + e.name).c_str(), &st) == 0)
      e.mtime = (uint32_t)st.st_mtime;
    if (i % 8 == 7) { pollInput(); delay(1); }       // boot combo stays live
  }
  timesLoaded = true;
}

static const char *extOf(const Entry &e) {
  const char *dot = e.type == E_FILE ? strrchr(e.name.c_str(), '.') : nullptr;
  return dot ? dot + 1 : "";
}

// Folders stay above files and ".." stays first in every mode.
static void sortEntries() {
  if (cwd.empty() || entries.size() < 3) return;
  if (sortKey == S_DATE) loadTimes();
  std::sort(entries.begin() + 1, entries.end(), [](const Entry &a, const Entry &b) {
    if (a.type != b.type) return a.type < b.type;
    int c = 0;
    if (sortKey == S_DATE) c = a.mtime < b.mtime ? -1 : a.mtime > b.mtime;
    else if (sortKey == S_TYPE) c = strcasecmp(extOf(a), extOf(b));
    if (c) return sortDesc ? c > 0 : c < 0;
    c = strcasecmp(a.name.c_str(), b.name.c_str());
    return sortKey == S_NAME && sortDesc ? c > 0 : c < 0;    // ties: A to Z
  });
}

static void resort() {
  if (cwd.empty() || entries.empty()) return;
  const std::string keep = entries[sel].name;
  sortEntries();
  for (size_t i = 0; i < entries.size(); i++)
    if (entries[i].name == keep) sel = i;
}

static bool loadDir(const std::string &dir) {
  DIR *d = opendir(dir.c_str());
  if (!d) return false;
  cwd = dir;
  entries.clear();
  timesLoaded = listCut = false;
  entries.push_back({"..", E_UP, 0});
  for (;;) {
    dirent *e = readdir(d);
    if (!e) break;
    const char *n = e->d_name;
    if (n[0] == '.' || !strcasecmp(n, "System Volume Information")) continue;
    const bool isDir = e->d_type == DT_DIR;
    if (!isDir && kindOf(n) == K_NONE) continue;
    if (entries.size() >= MAX_ENTRIES) { listCut = true; break; }
    entries.push_back({n, (uint8_t)(isDir ? E_DIR : E_FILE), 0});
  }
  closedir(d);
  sortEntries();
  sel = entries.size() > 1 ? 1 : 0;
  return true;
}

static void drawHeader() {
  const char *src = cwd.empty() ? "ROOT" : cwd.rfind("/sd", 0) == 0 ? "SD" : "USB";
  std::string path = "/";
  if (!cwd.empty()) {
    size_t slash = cwd.find('/', 1);
    if (slash != std::string::npos) path = cwd.substr(slash);
  }
  if (path.size() > 26) path = "~" + path.substr(path.size() - 25);
  char line[54], vol[10];
  volumeText(vol, sizeof(vol));
  char sort[8] = "";
  if (!cwd.empty()) {
    static const char *const keys[] = {"NAME", "DATE", "TYPE"};
    snprintf(sort, sizeof(sort), "%s%c", keys[sortKey], sortDesc ? 'v' : '^');
  }
  snprintf(line, sizeof(line), "%-4s %-26s %-5s %s BL%3d%%", src, path.c_str(), sort, vol,
           brightShown());
  gfx->fillRect(0, 0, 320, 24, C_NAVY);
  gfx->setTextSize(1);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(2, 8);
  gfx->print(line);
}

static void drawRow(int i) {
  int row = i - (sel / ROWS) * ROWS;
  if (row < 0 || row >= ROWS || i >= (int)entries.size()) return;
  const Entry &e = entries[i];
  std::string label = e.name;
  if (e.type == E_DIR) label += "/";
  if (e.type == E_DRIVE) {
    label += i == 0 ? "   " : "  ";
    label += storageMounted((Drive)i) ? "mounted" : "not mounted";
  }

  // Unfinished video/audio: how much is left, from the RAM resume table.
  char badge[14] = "";
  if (e.type == E_FILE && kindOf(e.name.c_str()) == K_AV) {
    const Resume *r = resumeFind(cwd + "/" + e.name);
    if (r && r->durMs > r->ms) {
      char t[12];
      clockText(t, sizeof(t), r->durMs - r->ms);
      snprintf(badge, sizeof(badge), "-%s", t);
    }
  }
  const int badgeW = strlen(badge) * 6;                 // text size 1: 6 px/char
  const size_t maxChars = badgeW ? (320 - 4 - badgeW - 8) / 12 : 26;
  if (label.size() > maxChars) label = label.substr(0, maxChars - 1) + "~";

  int y = LIST_Y + row * ROW_H;
  uint16_t fg = e.type == E_DIR || e.type == E_UP ? C_YELLOW : C_WHITE;
  if (e.type == E_FILE && kindOf(e.name.c_str()) == K_IMG) fg = C_CYAN;
  if (e.type == E_FILE && kindOf(e.name.c_str()) == K_TXT) fg = C_PINK;
  uint16_t bg = C_BLACK;
  uint16_t badgeFg = C_GREEN;
  if (i == sel) { bg = C_WHITE; fg = C_BLACK; badgeFg = C_DKGRN; }
  gfx->fillRect(0, y, 320, ROW_H, bg);
  gfx->setTextSize(2);
  gfx->setTextColor(fg);
  gfx->setCursor(4, y + 1);
  gfx->print(label.c_str());
  if (badgeW) {
    gfx->setTextSize(1);
    gfx->setTextColor(badgeFg);
    gfx->setCursor(316 - badgeW, y + 5);
    gfx->print(badge);
  }
}

static void drawFooter() {
  gfx->fillRect(0, 227, 320, 13, C_BLACK);
  gfx->setTextSize(1);
  gfx->setTextColor(footNote ? C_YELLOW : C_GRAY);
  gfx->setCursor(4, 230);
  gfx->print(footNote ? footNote : cwd.empty() ? "X open   L2/R2 light"
                                              : "X open  O up  TRI sort  SEL order");
  if (!cwd.empty()) {
    char at[16];
    snprintf(at, sizeof(at), "%d/%d%s", sel, (int)entries.size() - 1, listCut ? "+" : "");
    gfx->setTextColor(C_GRAY);
    gfx->setCursor(316 - (int)strlen(at) * 6, 230);
    gfx->print(at);
  }
}

static void drawBrowser() {
  gfx->fillScreen(C_BLACK);
  drawHeader();
  int first = (sel / ROWS) * ROWS;
  for (int i = first; i < first + ROWS; i++) drawRow(i);
  footNote = nullptr;
  if (cwd.empty()) {
    if (!storageMounted(DRIVE_SD) && !storageMounted(DRIVE_USB))
      footNote = "No SD or USB drive found";
    else if (playableDir(DRIVE_SD).empty() && playableDir(DRIVE_USB).empty())
      footNote = "No media in /videos or /";
  } else if (entries.size() <= 1) {
    footNote = "No folders or files here";
  }
  drawFooter();
}

// Open straight into the only drive that has something to play.
static void startScreen() {
  std::string sd = playableDir(DRIVE_SD), usb = playableDir(DRIVE_USB);
  if (sd.empty() != usb.empty() && loadDir(sd.empty() ? usb : sd)) return;
  loadRoot();
}

static void goUp() {
  if (cwd.empty()) return;
  size_t slash = cwd.rfind('/');
  if (slash == 0) {                              // at /sd or /usb
    int drive = cwd == "/sd" ? 0 : 1;
    loadRoot();
    sel = drive;
  } else {
    std::string child = cwd.substr(slash + 1), parent = cwd.substr(0, slash);
    if (!loadDir(parent)) loadRoot();
    else for (size_t i = 0; i < entries.size(); i++)
      if (entries[i].name == child) sel = i;
  }
  drawBrowser();
}

// Next file row of the given kind in direction dir, or -1.
static int nextFile(int from, int dir, bool wrap, FileKind kind) {
  int n = entries.size(), i = from;
  for (int steps = 0; steps < n; steps++) {
    i += dir;
    if (i < 0 || i >= n) {
      if (!wrap) return -1;
      i = (i + n) % n;
    }
    if (entries[i].type == E_FILE && kindOf(entries[i].name.c_str()) == kind) return i;
  }
  return -1;
}

// Plays/shows row, then follows R1/L1 to neighbours of the same kind. A video
// that ends on its own goes back to the browser on the same row, unless
// REPEAT 1 is on.
static void playFrom(int row) {
  int dir = 1, bad = 0;

  while (row >= 0) {
    sel = row;
    if (cwd.rfind("/usb", 0) == 0 && storageUsbRemoved()) break;
    const std::string name = entries[row].name;
    const std::string path = cwd + "/" + name;
    const FileKind kind = kindOf(name.c_str());
    int files = 0;
    for (const auto &e : entries)
      files += e.type == E_FILE && kindOf(e.name.c_str()) == kind;

    PlayResult r = kind == K_IMG ? viewImage(path, name.c_str())
                 : hasExt(name.c_str(), ".wav") ? playWav(path, name.c_str())
                                                : playAvi(path, name.c_str());
    if (r == PLAY_BAD) {
      uint16_t k = waitMs(2500);
      if ((k & (PAD_CIRCLE | PAD_SQUARE)) || ++bad >= files) break;
      if (k & PAD_R1) dir = 1;
      if (k & PAD_L1) dir = -1;
      row = nextFile(row, dir, true, kind);
      continue;
    }
    bad = 0;
    if (r == PLAY_NEXT || r == PLAY_PREV) {
      dir = r == PLAY_NEXT ? 1 : -1;
      row = nextFile(row, dir, true, kind);
    } else if (r == PLAY_DONE && playMode == MODE_REPEAT) {
      // REPEAT 1: same row again
    } else {
      break;                         // stopped, or finished: back to the browser
    }
  }
  drawBrowser();
}

static void openSelected() {
  if (entries.empty()) return;
  const Entry e = entries[sel];
  if (e.type == E_UP) { goUp(); return; }
  if (e.type == E_FILE) {
    if (kindOf(e.name.c_str()) == K_TXT) {
      viewText(cwd + "/" + e.name, e.name.c_str());
      drawBrowser();                   // same folder, same row
    } else {
      playFrom(sel);
    }
    return;
  }

  std::string dir;
  if (e.type == E_DRIVE) {
    if (sel == DRIVE_SD && !storageRetrySD()) {
      message("No SD card", "Insert FAT32 media");
      waitMs(1500);
      drawBrowser();
      return;
    }
    if (sel == DRIVE_USB && !storageMounted(DRIVE_USB)) {
      message("No USB drive", "Insert FAT32 media");
      waitMs(1500);
      drawBrowser();
      return;
    }
    dir = sel == DRIVE_SD ? "/sd" : "/usb";
  } else {
    dir = cwd + "/" + e.name;
  }
  if (!loadDir(dir)) { message("Cannot read folder"); waitMs(1500); }
  drawBrowser();
}

// -------------------------------------------------------------------- main
static bool autoPick = true;         // until the first button press

void setup() {
  Serial.begin(115200);
  pinMode(BTN_BOOT, INPUT_PULLUP);
  padBegin();
  if (!gfx->begin(TFT_SPI_HZ)) Serial.println("gfx begin failed");
  gfx->fillScreen(C_BLACK);
  gfx->setTextWrap(false);
  ledcAttach(TFT_BL, 5000, 8);
  ledcWrite(TFT_BL, backlight);
  disableCore0WDT();                 // core 0 runs busy SPI transfers

  if (!psramFound()) fatal("No PSRAM (PSRAM=opi)");
  for (int i = 0; i < JPEG_SLOTS; i++)
    if (!(jpegSlot[i] = (uint8_t *)heap_caps_aligned_alloc(16, JPEG_SLOT_SZ, MALLOC_CAP_SPIRAM)))
      fatal("PSRAM alloc");
  for (int i = 0; i < 2; i++)
    if (!(fb[i] = (uint16_t *)heap_caps_aligned_alloc(16, FB_BYTES, MALLOC_CAP_SPIRAM)))
      fatal("Frame buffer alloc");
  underTop = (uint16_t *)heap_caps_malloc(SCR_W * OV_H * 2, MALLOC_CAP_SPIRAM);
  underBot = (uint16_t *)heap_caps_malloc(SCR_W * OV_H * 2, MALLOC_CAP_SPIRAM);
  stripBuf = (uint16_t *)heap_caps_malloc(SCR_W * OV_H * 2, MALLOC_CAP_SPIRAM);
  if (!underTop || !underBot || !stripBuf) fatal("Overlay alloc");
  ioBuf = (uint8_t *)heap_caps_aligned_alloc(16, IO_BUF_SZ, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  audioStore = (uint8_t *)heap_caps_malloc(AUDIO_BUF_SZ + 1, MALLOC_CAP_SPIRAM);
  if (!ioBuf || !audioStore) fatal("Buffer alloc");

  audioSB = xStreamBufferCreateStatic(AUDIO_BUF_SZ, 1, audioStore, &audioCtl);
  freeQ = xQueueCreate(JPEG_SLOTS, sizeof(int));
  readyQ = xQueueCreate(JPEG_SLOTS + 1, sizeof(Frame));
  fbFreeQ = xQueueCreate(2, sizeof(int));
  showQ = xQueueCreate(2, sizeof(Shot));
  for (int i = 0; i < 2; i++) xQueueSend(fbFreeQ, &i, 0);

  jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
  cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
  if (jpeg_dec_open(&cfg, &jpeg) != JPEG_ERR_OK) fatal("JPEG decoder");
  if (!audioOpen()) fatal("I2S");

  xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(displayTask, "display", 6144, nullptr, 2, nullptr, 0);

  message("Checking SD card", "and USB drive...");
  storageBegin(3000);
  startScreen();
  drawBrowser();
}

void loop() {
  if (storagePoll()) {
    if (autoPick) startScreen();
    else if ((cwd.rfind("/usb", 0) == 0 && !storageMounted(DRIVE_USB)) ||
             (cwd.rfind("/sd", 0) == 0 && !storageMounted(DRIVE_SD))) loadRoot();
    drawBrowser();
  }

  static Repeat scroll = {0, 0};
  uint16_t k = pollInput() & ~(PAD_UP | PAD_DOWN);
  const int step = repeatStep(scroll, heldVertical(64), 350, 80);   // hold to scroll
  if (step) k |= step < 0 ? PAD_UP : PAD_DOWN;
  if (!k) { delay(5); return; }
  autoPick = false;

  const int n = entries.size(), old = sel;
  if (k & (PAD_CROSS | PAD_START)) { openSelected(); return; }
  if (k & (PAD_CIRCLE | PAD_SQUARE)) { goUp(); return; }
  if ((k & (PAD_TRIANGLE | PAD_SELECT)) && !cwd.empty()) {
    if (k & PAD_TRIANGLE) sortKey = (SortKey)((sortKey + 1) % 3);
    else sortDesc = !sortDesc;
    resort();
    drawBrowser();
    return;
  }
  if (n) {
    if (k & PAD_UP)   sel = (sel + n - 1) % n;
    if (k & PAD_DOWN) sel = (sel + 1) % n;
    if (k & PAD_L1)   sel = max(0, sel - ROWS);
    if (k & PAD_R1)   sel = min(n - 1, sel + ROWS);
  }
  if (k & (PAD_R2 | PAD_L2)) { adjustBrightness(k); drawHeader(); }
  if (sel != old) {
    if (sel / ROWS != old / ROWS) drawBrowser();
    else { drawRow(old); drawRow(sel); drawFooter(); }
  }
}
