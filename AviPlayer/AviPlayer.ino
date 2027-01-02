// MJPEG + PCM AVI and WAV player, JPEG/PNG/BMP image viewer, CBZ comic reader,
// text/HTML book reader (English and Arabic) and file browser for ESP32-S3-N16R8.
// Based on the idea of moononournation/aviPlayer.
//
// Core 0: reader task (video), audio task, display task
// Core 1: loop() = browser, controller, JPEG decode + A/V sync, WAV reading,
//         image viewer, comics, text reader
//
// Players and readers only ever read the drives. Copy, move, delete and new
// folder run only from the browser menu (see Storage.cpp). Reading positions
// are kept in the "aviresume" namespace of the on-flash "nvs_apps" partition.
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
#include "nvs.h"
#include "nvs_flash.h"
// DEFLATE for CBZ pages: tinfl lives in ROM, so it costs no flash.
#define MINIZ_NO_ZLIB_COMPATIBLE_NAMES
#if __has_include("rom/miniz.h")
#include "rom/miniz.h"
#define HAS_TINFL 1
#elif __has_include("miniz.h")
#include "miniz.h"
#define HAS_TINFL 1
#else
#define HAS_TINFL 0
#endif

#include "PinsStorage.h"
#include "AviStream.h"
#include "WavFile.h"
#include "Ps1Pad.h"
#include "Storage.h"
#include "Font6x12.h"
#include "FontArabic.h"
#include "Ps2Kbd.h"
#include "Ps2Mouse.h"
#include "WebpDec.h"              // VP8 / VP8L still pictures
#include "Extras.h"               // theme, backup, subtitles, screen off
#include "Tools.h"                // tool and document logic (screens further down)
#include "minimp3.h"              // Layer III decoder (own, not lieff/minimp3)
#include "AviMp3.h"               // MP3 audio inside .avi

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
#define OV_TOP        30             // playback overlay: top strip height
#define OV_BOT        24             // playback overlay: bottom strip height
#define OV_H          30             // strip buffer height (>= both of the above)
#define INFO_H        16             // image viewer info strip height
#define RESUME_SLOTS  32             // entries in the NVS resume ring
#define RESUME_PART   "nvs_apps"
#define RESUME_NS     "aviresume"
#define RESUME_MAGIC  0x31525641UL   // "AVR1"
#define ROWS          11
#define ROW_H         18
#define LIST_Y        24
#define DRIVE_H       48             // drive card on the ROOT screen
#define MAX_ENTRIES   500
#define VOL_MAX       200
#define VOL_DEFAULT   120
#define VOL_STEP      5
#define AB_MIN_MS     500            // shortest A-B loop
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
#define TXT_COLS_AR    39                      // 8 px font, rows with Arabic
#define HTML_MAX       (3UL * 1024 * 1024)     // stripped book text kept in PSRAM
#define HTML_HEADING   0x01                    // marks an <h1>..<h3> line
#define HTML_CHAPTER   0x02                    // start of an EPUB spine item
#define HTML_IMAGE     0x03                    // EPUB picture line: marker + index
#define THUMB_W        280                     // inline EPUB pictures
#define THUMB_H        168
#define THUMB_SLOTS    12                      // at most 1.1 MB of PSRAM
#define EPUB_ITEM_MAX  (2UL * 1024 * 1024)     // largest chapter / OPF inflated
#define EPUB_FILES_MAX 4000
#define CBZ_MAX_PAGES  1000
#define CBZ_DIR_MAX    (512UL * 1024)          // ZIP central directory
#define MARK_MAX       16                      // bookmarks per file
#define MARK_MAGIC     0x314B4D42UL            // "BMK1"
#define GRID_PER       6                       // browser grid: 3 x 2 cells
#define GRID_H         99
#define ART_W          96                      // grid thumbnail box
#define ART_H          72
#define ART_SLOTS      12                      // two pages, about 170 KB of PSRAM
#define LIST_MAX       500                     // playlist entries
#define FFT_N          256
#define VIZ_BARS       28
#define VIZ_Y          162
#define VIZ_H          46
#define CUR_HIDE_MS    3000
#define HUD_BTN_X      232                     // "Bookmarks" button in the overlay
#define HUD_BTN_W      58
#define FIND_DEPTH     8                       // folder levels a search walks

#define C_BLACK  0x0000
#define C_WHITE  0xFFFF
#define C_GRAY   0x8410
#define C_YELLOW 0xFFE0
#define RGB16(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
#define C_NAVY   RGB16(30, 40, 62)            // slate: bars, keys, popups
// browser theme: dark slate
#define T_BG     RGB16(16, 20, 30)
#define T_BAR    RGB16(26, 33, 48)
#define T_SEL    RGB16(46, 60, 88)
#define T_LINE   RGB16(52, 64, 88)
#define T_ACC    RGB16(88, 170, 255)
#define T_TEXT   RGB16(232, 236, 244)
#define T_MUTED  RGB16(142, 154, 176)
#define T_DIR    RGB16(240, 204, 120)
#define T_IMG    RGB16(128, 208, 232)
#define T_TXT    RGB16(232, 164, 204)
#define T_CBZ    RGB16(244, 162, 96)
#define T_OK     RGB16(118, 220, 156)
#define C_GREEN  0x07E0
#define C_DKGRN  0x0320
#define C_CYAN   0x07FF
#define C_PINK   0xFC9F                        // text files in the browser
#define C_ORANGE 0xFD20                        // comics in the browser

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

enum PlayResult { PLAY_CONTINUE, PLAY_STOP, PLAY_NEXT, PLAY_PREV, PLAY_DONE, PLAY_BAD, PLAY_JUMP };

// ONCE: a finished file returns to the browser. REPEAT 1: it starts again.
enum PlayMode { MODE_ONCE, MODE_REPEAT };

enum FileKind { K_NONE, K_AV, K_IMG, K_TXT, K_CBZ, K_PL };
enum LiveKind { L_NONE, L_AV, L_TXT, L_CBZ };

enum EntryType { E_UP, E_DIR, E_FILE, E_DRIVE };     // order = sort grouping
enum SortKey { S_NAME, S_DATE, S_TYPE };

// All struct/enum types live up here so Arduino's generated prototypes see them.
struct Frame { int slot; uint32_t len; uint32_t index; };   // slot -1 = end
struct Hud {
  bool on;
  char l1[128];                      // top strip, line 1: name (UTF-8)
  char src[4];                       // "SD" or "USB"
  char l2[54];                       // top strip, line 2: volume, brightness, ...
  char t1[54];                       // bottom strip: elapsed, remaining, total
  uint16_t fill;                     // progress, 0..312
  bool scrub;                        // bottom strip is the seek bar
  uint16_t mark;                     // seek target, 0..312
  bool btn;                          // mouse around: show the Bookmarks button
  bool bare;                         // only the subtitle is to be drawn
  char sub[2][160];                  // subtitle lines (UTF-8)
};
struct Shot {
  int fb;                            // -1 = redraw the HUD text only
  int16_t x, y;
  uint16_t w, h;
  bool fresh;                        // screen was just cleared
  Hud hud;
};
// One remembered position. Unused fields are zero.
struct ResumeEntry {
  uint64_t key;                      // hash of drive + path + file size
  uint32_t elapsedSec, totalSec;     // .avi / .wav / .mp3
  uint32_t lineIndex;                // text and HTML books
  uint32_t pageIndex;                // .cbz comics
};
struct ResumeRing { uint32_t magic, count; ResumeEntry e[RESUME_SLOTS]; };   // newest first
// What is open right now, so leaving for the boot menu can save it too.
struct Live { LiveKind kind; uint64_t key; uint32_t a, b; bool done; };
// Bytes of a picture: part of an open file, or a block of PSRAM.
struct ByteSrc { int fd; const uint8_t *mem; uint32_t base, len, pos; };
enum PicType { PT_UNKNOWN, PT_JPEG, PT_PNG, PT_BMP, PT_GIF, PT_WEBP };
// What the header bytes of a picture say, read before any decoding.
struct PicInfo {
  uint8_t type, sof, comps, prec, interlace;
  int8_t adobe;                      // APP14 colour transform, -1 = no APP14
  bool rgbIds;                       // components are named 'R','G','B'
  uint32_t w, h, bytes;
};
struct JxHuff { uint16_t fast[512]; int32_t maxcode[17], delta[17]; uint8_t val[256]; bool ok; };
struct JxComp {
  uint8_t id, h, v, tq, td, ta;
  int pred;
  uint32_t bw, bh;                   // blocks including MCU padding
  uint32_t sw, sh;                   // blocks in a scan of this component alone
  uint64_t *nz;                      // per block: which coefficients are not zero
  int16_t *coef;                     // the band being kept, N*N per block
  uint8_t *plane;                    // one MCU row of samples
};
// State of the full JPEG decoder (progressive, grey, CMYK, multi-scan).
struct JxDec {
  ByteSrc *src;
  size_t have, at;
  uint32_t bits, polled;
  int nbits, marker;
  bool progressive, eof, bad, cancel;
  int ncomp, hmax, vmax, restart, eobrun, adobe;
  int shift, N;                      // output scale 1 / (1 << shift), N = 8 >> shift
  uint32_t w, h, mcux, mcuy, row0, row1;
  uint16_t q[4][64];                 // natural order
  int8_t keep[64];                   // zigzag index -> place in an N*N block
  float idct[8][8];
  JxComp comp[4];
  JxHuff huff[2][4];
};
struct PngState {
  uint32_t w, h, ow, oh, f, y, rowBytes, got;
  uint8_t depth, ctype, chans, bpp;
  uint8_t *cur, *prev;
  uint8_t pal[256 * 4];              // R, G, B, A
};
struct ZipPage { std::string name; uint32_t lho, csize, usize; uint16_t method, flags; };
struct HtmlStrip {
  uint8_t state, nameLen, entLen, match, newlines, dashes;
  char name[12], ent[12], quote, last;
  const char *raw;                   // element whose content is skipped
  bool space, glue, pre;
  // EPUB only: all false / unused for plain .html files
  bool epub, chapter;
  uint8_t svg;                       // inside <svg>: its text is not shown
  uint16_t attrLen;
  char attr[600];                    // attributes of the <img> / <image> tag
};
struct EpubImage { int file; std::string alt; uint16_t w, h; bool bad; };
struct EpubBook {
  std::vector<ZipPage> files;
  std::vector<int> spine;
  std::vector<EpubImage> images;     // in reading order, as they are met
  std::string base;                  // folder of the chapter being stripped
};
struct Thumb { int image; uint16_t *px; uint32_t used; };
struct Pic { uint16_t *px; int w, h, fullW, fullH; };       // a decoded picture
struct SpaceMem { uint64_t total, freeBytes; };     // ROOT bars, kept in NVS
struct ImgView { float cx, cy; int zoom; };
// A block of RGB565 pixels that sits at screen position (x, y).
struct Canvas { uint16_t *px; int x, y, w, h; bool raw; };   // raw: never re-themed
struct Cell { uint16_t ch; bool ar; };               // one laid-out character
struct JpegSrc { ByteSrc *src; size_t have, pos; uint32_t polled; bool cancel; };
struct Entry { std::string name; uint8_t type; uint32_t mtime; uint32_t size; bool sized; uint8_t twin; };
struct Repeat { int last; uint32_t next, seen; };    // auto-repeat for held keys
struct Hold { int id; uint32_t next; };              // a button or key held down
#define REPEAT_FIRST   380                     // ms before a held key repeats
#define REPEAT_EVERY   75                      // ms between repeats
struct TextDoc {
  int fd;
  uint32_t bytes;                    // real file size
  uint32_t size;                     // readable size (less if capped or failing)
  uint32_t scanned;                  // indexed up to here
  uint32_t *off;                     // start of every line (PSRAM)
  uint32_t n, cap, seg;
  bool brk, done, full, bad;
  uint32_t winPos, winLen;
  // HTML only: the tags are stripped into `mem`, and lines index into that
  uint8_t *mem;
  uint32_t memCap, outLen, srcPos, srcLen;
  bool srcDone, cut;
  HtmlStrip html;
  EpubBook *book;                    // non-null: .epub, stripped spine by spine
};
struct TextPos { uint32_t line; int sub; };          // sub = wrapped row
struct Clip { std::vector<std::string> paths; bool move; Drive drive; uint32_t gen; };
struct Space { bool valid; uint32_t gen; uint64_t total, freeBytes; };
// Bookmarks of one file, stored as their own NVS blob. pos: ms, or a text line.
struct Mark { uint32_t pos; char note[60]; };
struct MarkSet { uint32_t magic, n; Mark m[MARK_MAX]; };
struct Art { std::string path; uint16_t *px; int w, h; uint32_t used; };  // grid thumbnail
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
static volatile int speedPct = 100;        // 50, 75, 100, 125, 150
static volatile bool muted = false;
static int backlight = 208;                // 16..255
// Video picture mode: per-channel tone tables applied to decoded frames.
// 32 + 64 + 32 entries, already shifted into place = 256 bytes.
enum { PIC_STD, PIC_SOFT, PIC_VIVID, PIC_MODES };
static uint8_t picMode = PIC_STD;
static uint16_t lutR[32], lutG[64], lutB[32];
static bool picAsked = false;              // Select+Triangle or the V key
static bool videoActive = false;
static uint32_t hudRate = 0;               // file sample rate, 0 = no sound
static PlayMode playMode = MODE_ONCE;

// playback requests, set by the controller
static bool stopRequested, paused;
static int skipDelta;
static int32_t seekDeltaMs;
static uint32_t hudUntil;
static bool hudPersist = false;            // L3 toggles the overlay
// seek bar and A-B loop, reset for every file
static bool scrubAsked = false;            // G key or Select+Left/Right
static bool scrubOn = false;
static uint32_t scrubMs = 0;               // target shown on the bar
static int32_t scrubTo = -1;               // one absolute seek, -1 = none
static uint8_t abKey = 0;                  // '[', ']' or '\\' from the keyboard
static int32_t loopA = -1, loopB = -1;     // ms, -1 = not set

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

// ------------------------------------------------------------ picture modes
static float toneCurve(float x) {
  if (picMode == PIC_SOFT) {         // lift shadows, hold back highlights
    x += 0.08f * x * (1.0f - x);
    return (16.0f + 219.0f * x) / 255.0f;
  }
  if (picMode == PIC_VIVID) return x + 0.5f * (x * x * (3.0f - 2.0f * x) - x);
  return x;
}

static void buildPicLut() {
  for (int i = 0; i < 64; i++) lutG[i] = (uint16_t)(toneCurve(i / 63.0f) * 63.0f + 0.5f) << 5;
  for (int i = 0; i < 32; i++) {
    const uint16_t v = (uint16_t)(toneCurve(i / 31.0f) * 31.0f + 0.5f);
    lutR[i] = v << 11;
    lutB[i] = v;
  }
}

static void __attribute__((optimize("O2"))) applyPicLut(uint16_t *px, size_t n) {
  for (uint16_t *end = px + n; px < end; px++) {
    const uint32_t c = *px;
    *px = lutR[c >> 11] | lutG[(c >> 5) & 63] | lutB[c & 31];
  }
}

// ------------------------------------------------------------- file kinds
static bool hasExt(const char *n, const char *ext) {
  size_t len = strlen(n), el = strlen(ext);
  return len > el && strcasecmp(n + len - el, ext) == 0;
}

static FileKind kindOf(const char *n) {
  if (hasExt(n, ".avi") || hasExt(n, ".wav") || hasExt(n, ".mp3")) return K_AV;
  if (hasExt(n, ".jpg") || hasExt(n, ".jpeg") || hasExt(n, ".bmp") || hasExt(n, ".png") ||
      hasExt(n, ".gif") || hasExt(n, ".webp")) return K_IMG;
  if (hasExt(n, ".cbz")) return K_CBZ;
  if (hasExt(n, ".m3u") || hasExt(n, ".m3u8")) return K_PL;
  if (isDocName(n)) return K_TXT;
  for (const char *e : {".txt", ".md", ".csv", ".ini", ".log", ".json", ".xml",
                        ".htm", ".html", ".xhtml", ".epub"})
    if (hasExt(n, e)) return K_TXT;
  return K_NONE;
}

// ------------------------------------------------------------------ resume
// The last 32 positions, newest first, mirrored in RAM. Flash is written only
// when something is closed, skipped or finished, never during playback. The
// blob is replaced atomically by NVS, so a power cut keeps old or new data.
static ResumeRing ring;
static nvs_handle_t ringNvs;
static bool ringStored = false;      // false: positions last until power-off
static Live live;

static uint64_t fnv1a(uint64_t h, const void *data, size_t n) {
  const uint8_t *p = (const uint8_t *)data;
  while (n--) { h ^= *p++; h *= 1099511628211ULL; }
  return h;
}

static uint32_t fileSizeOf(const std::string &path) {
  struct stat st;
  return stat(path.c_str(), &st) == 0 ? (uint32_t)st.st_size : 0;
}

// path is "/sd/..." or "/usb/..."
static uint64_t resumeKey(const std::string &path, uint32_t size) {
  const bool usb = path.rfind("/usb", 0) == 0;
  const uint8_t drive = usb ? 1 : 0;
  const char *rest = path.c_str() + (usb ? 4 : 3);
  uint64_t h = fnv1a(1469598103934665603ULL, &drive, 1);
  h = fnv1a(h, rest, strlen(rest) + 1);
  return fnv1a(h, &size, sizeof(size));
}

static void ringLoad() {
  // Initialises only this partition and never erases: other apps keep their data.
  if (nvs_flash_init_partition(RESUME_PART) == ESP_OK &&
      nvs_open_from_partition(RESUME_PART, RESUME_NS, NVS_READWRITE, &ringNvs) == ESP_OK)
    ringStored = true;
  size_t len = sizeof(ring);
  if (!ringStored || nvs_get_blob(ringNvs, "ring", &ring, &len) != ESP_OK ||
      len != sizeof(ring) || ring.magic != RESUME_MAGIC || ring.count > RESUME_SLOTS) {
    memset(&ring, 0, sizeof(ring));
    ring.magic = RESUME_MAGIC;
  }
}

static const ResumeEntry *ringFind(uint64_t key) {
  for (uint32_t i = 0; i < ring.count; i++)
    if (ring.e[i].key == key) return &ring.e[i];
  return nullptr;
}

static bool ringDirty = false;       // changed by a file action, not yet saved

static void ringSave() {
  ringDirty = false;
  if (ringStored && nvs_set_blob(ringNvs, "ring", &ring, sizeof(ring)) == ESP_OK)
    nvs_commit(ringNvs);
}

// ---------------------------------------------------------------- bookmarks
// One blob per file, "b" + 14 hex digits of the resume key. "ring" is untouched.
static void markName(char *out, uint64_t key) {      // out: 16 bytes
  snprintf(out, 16, "b%06lx%08lx", (unsigned long)((key >> 32) & 0xFFFFFF), (unsigned long)(uint32_t)key);
}

static void marksLoad(uint64_t key, MarkSet &s) {
  char name[16];
  markName(name, key);
  size_t len = sizeof(s);
  if (!ringStored || nvs_get_blob(ringNvs, name, &s, &len) != ESP_OK || len < 8 ||
      s.magic != MARK_MAGIC || s.n > MARK_MAX || len != 8 + s.n * sizeof(Mark)) {
    memset(&s, 0, sizeof(s));
    s.magic = MARK_MAGIC;
  }
  for (uint32_t i = 0; i < s.n; i++) s.m[i].note[sizeof(s.m[i].note) - 1] = 0;
}

static bool marksSave(uint64_t key, const MarkSet &s) {
  char name[16];
  markName(name, key);
  if (!ringStored) return false;
  if (!s.n) {
    nvs_erase_key(ringNvs, name);
  } else {
    nvs_stats_t st;                  // always leave room for the resume ring
    if (nvs_get_stats(RESUME_PART, &st) == ESP_OK && st.free_entries < 200) return false;
    if (nvs_set_blob(ringNvs, name, &s, 8 + s.n * sizeof(Mark)) != ESP_OK) return false;
  }
  return nvs_commit(ringNvs) == ESP_OK;
}

// Bookmarks follow a moved file (to = its new key) or go with a deleted one (0).
static void marksMoved(uint64_t from, uint64_t to) {
  MarkSet s;
  marksLoad(from, s);
  if (!s.n || (to && !marksSave(to, s))) return;
  s.n = 0;
  marksSave(from, s);
}

// A file was moved (the position follows it) or removed (`to` is null).
static void ringMoved(const char *from, const char *to, uint32_t size) {
  const uint64_t key = resumeKey(from, size);
  marksMoved(key, to ? resumeKey(to, size) : 0);
  for (uint32_t i = 0; i < ring.count; i++) {
    if (ring.e[i].key != key) continue;
    if (to) {
      ring.e[i].key = resumeKey(to, size);
    } else {
      memmove(&ring.e[i], &ring.e[i + 1], (ring.count - i - 1) * sizeof(ResumeEntry));
      memset(&ring.e[--ring.count], 0, sizeof(ResumeEntry));
    }
    ringDirty = true;
    return;
  }
}

// An entry with no position is removed. Otherwise it moves to the front.
static void ringPut(const ResumeEntry &n) {
  const bool keep = n.elapsedSec || n.lineIndex || n.pageIndex;
  uint32_t i = 0;
  while (i < ring.count && ring.e[i].key != n.key) i++;
  const bool found = i < ring.count;
  if (!found && !keep) return;
  if (found && keep && i == 0 && !memcmp(&ring.e[0], &n, sizeof(n))) return;   // unchanged
  if (found) {
    memmove(&ring.e[i], &ring.e[i + 1], (ring.count - i - 1) * sizeof(ResumeEntry));
    ring.count--;
  }
  if (keep) {
    const uint32_t move = ring.count < RESUME_SLOTS ? ring.count : RESUME_SLOTS - 1;
    memmove(&ring.e[1], &ring.e[0], move * sizeof(ResumeEntry));
    ring.e[0] = n;
    ring.count = move + 1;
  }
  memset(&ring.e[ring.count], 0, (RESUME_SLOTS - ring.count) * sizeof(ResumeEntry));
  ringSave();
}

// Saves what is open. Safe to call twice.
static void saveLive() {
  if (live.kind == L_NONE) return;
  ResumeEntry n;
  memset(&n, 0, sizeof(n));
  n.key = live.key;
  if (live.kind == L_AV) {           // a = position ms, b = duration ms
    if (!live.done && !(live.b && (uint64_t)live.a + 5000 >= live.b)) {
      n.elapsedSec = live.a / 1000;
      n.totalSec = live.b / 1000;
    }
  } else if (live.kind == L_TXT) {
    n.lineIndex = live.a;
  } else {
    n.pageIndex = live.a;
  }
  live.kind = L_NONE;
  ringPut(n);
}

// --------------------------------------------------------------- user settings
static bool lightTheme = false;      // interface colours; pictures are untouched
static bool showSizes = false;       // file size on every list row
static uint8_t ptrSpeed = 2;         // 1..4 = 0.5x .. 2x
static SleepGate screenGate;         // screen off
static uint16_t themed(uint16_t c) { return lightTheme ? lightColor(c) : c; }

// ------------------------------------------------------------ mouse, cursor
// Source buffers are never written to. `shadow` mirrors the panel without the
// arrow; the pixels under the arrow are copied from it into `curPatch`.
static int mouseHX = SCR_W, mouseHY = SCR_H;         // half pixels
static bool curShown = false;                        // wanted
static bool curOn = false;                           // on the panel now, at curAt
static CurRect curAt = {0, 0, 0, 0};
static uint16_t curPatch[CUR_W * CUR_H], curArrow[CUR_W * CUR_H];
static uint32_t curMovedAt = 0;
static uint8_t curTopRun = 0;                        // motion packets in the top strip
static uint16_t *shadow = nullptr;
static bool shadowOk = false;
static bool mMoved = false, mLeft = false, mRight = false, mMiddle = false, mHeld = false;
static int mWheel = 0, mDragX = 0, mDragY = 0;

static int mouseX() { return mouseHX / 2; }
static int mouseY() { return mouseHY / 2; }
static bool topArmed() { return curShown && curTopRun >= 3; }

// X outline, o fill, . see-through
static const char *const CUR_SHAPE[CUR_H] = {
    "X.........", "XX........", "XoX.......", "XooX......", "XoooX.....", "XooooX....",
    "XoooooX...", "XooooooX..", "XooooXXXXX", "XoXXoX....", "XX..XoX...", ".....XX..."};

// Draws the arrow at (cx, cy) into panel row y, held in line[0..w) from x.
static void curRow(uint16_t *line, int x, int y, int w, int cx, int cy) {
  const int r = y - cy;
  if (r < 0 || r >= CUR_H) return;
  for (int c = 0; c < CUR_W; c++) {
    const int at = cx + c - x;
    if (at >= 0 && at < w && CUR_SHAPE[r][c] != '.') line[at] = CUR_SHAPE[r][c] == 'X' ? 0x0000 : 0xFFFF;
  }
}

static void curErase() {
  if (!curOn) return;
  gfx->draw16bitRGBBitmap(curAt.x, curAt.y, curPatch, curAt.w, curAt.h);
  curOn = false;
}

// curAt and curPatch must be current.
static void curPaint() {
  memcpy(curArrow, curPatch, curAt.w * curAt.h * 2);
  for (int r = 0; r < curAt.h; r++)
    curRow(curArrow + r * curAt.w, curAt.x, curAt.y + r, curAt.w, curAt.x, curAt.y);
  gfx->draw16bitRGBBitmap(curAt.x, curAt.y, curArrow, curAt.w, curAt.h);
  curOn = true;
}

// Call before drawing on the panel with gfx-> directly. The arrow stays off
// until the next full-screen push.
static void curDirect() {
  curErase();
  shadowOk = false;
}

static void panelPush(int x, int y, uint16_t *px, int w, int h) {
  if (PS2_MOUSE_PORT < 0 || !shadow) {
    gfx->draw16bitRGBBitmap(x, y, px, w, h);
    return;
  }
  const CurRect at = curRectAt(mouseX(), mouseY(), SCR_W, SCR_H);
  if (curOn && (!curShown || !shadowOk || at.x != curAt.x || at.y != curAt.y)) curErase();
  const bool same = curOn;
  for (int r = 0; r < h; r++)        // also with no mouse yet: it may be plugged in
    memcpy(shadow + (size_t)(y + r) * SCR_W + x, px + (size_t)r * w, w * 2);
  if (w == SCR_W && h == SCR_H) shadowOk = true;
  const bool want = curShown && shadowOk;
  const int top = max(at.y, y), end = min(at.y + at.h, y + h);
  if (!want || top >= end || at.x >= x + w || at.x + at.w <= x) {
    gfx->draw16bitRGBBitmap(x, y, px, w, h);
  } else {                           // the arrow's rows go through a line buffer
    if (top > y) gfx->draw16bitRGBBitmap(x, y, px, w, top - y);
    uint16_t line[SCR_W];
    for (int row = top; row < end; row++) {
      memcpy(line, px + (size_t)(row - y) * w, w * 2);
      curRow(line, x, row, w, at.x, at.y);
      gfx->draw16bitRGBBitmap(x, row, line, w, 1);
    }
    if (end < y + h) gfx->draw16bitRGBBitmap(x, end, px + (size_t)(end - y) * w, w, y + h - end);
  }
  if (!want) return;
  curAt = at;
  curGrab(curPatch, shadow, SCR_W, at);
  if (!same) curPaint();             // the parts this push did not cover
}

static void screenFill(uint16_t color) {
  gfx->fillScreen(color);
  curOn = false;
  if (PS2_MOUSE_PORT < 0 || !shadow) return;
  std::fill_n(shadow, (size_t)SCR_W * SCR_H, color);
  shadowOk = true;
}

// Moves or removes the arrow over an unchanged screen. Only while the display
// task is idle: both use the panel.
static void curRefresh() {
  if (!shadow || shotsDone != shotsSent) return;
  const CurRect at = curRectAt(mouseX(), mouseY(), SCR_W, SCR_H);
  const bool want = curShown && shadowOk;
  if (curOn && want && at.x == curAt.x && at.y == curAt.y) return;
  curErase();
  if (!want) return;
  curAt = at;
  curGrab(curPatch, shadow, SCR_W, at);
  curPaint();
}

static void mouseUpdate() {
  static uint8_t buttons = 0;
  MouseEvent e;
  for (int n = 0; n < 32 && ps2mPoll(e); n++) {
    const int x = mouseX(), y = mouseY();
    static int remX = 0, remY = 0;
    ps2mMove(mouseHX, pointerScale(e.dx, ptrSpeed, remX), SCR_W);
    ps2mMove(mouseHY, pointerScale(e.dy, ptrSpeed, remY), SCR_H);
    const uint8_t pressed = e.buttons & ~buttons;
    if (mouseX() != x || mouseY() != y) {
      mMoved = true;
      if (buttons & e.buttons & 1) { mDragX += mouseX() - x; mDragY += mouseY() - y; }
    }
    if (pressed & 1) mLeft = true;
    if (pressed & 2) mRight = true;
    if (pressed & 4) mMiddle = true;
    mWheel = constrain(mWheel + e.wheel, -4, 4);      // no leaps after a stall
    if (mouseY() >= OV_TOP) curTopRun = 0;
    else if ((e.dx || e.dy) && curTopRun < 3) curTopRun++;
    if (e.dx || e.dy || e.wheel || pressed) {
      curShown = true;
      curMovedAt = millis();
    }
    buttons = e.buttons;
    mHeld = buttons & 1;
  }
  if (msFoundKeyboard) {             // a keyboard is on the mouse port: give it back
    msFoundKeyboard = false;
    ps2Listen(PS2_MOUSE_PORT);
  }
  if (!ps2mAlive()) { curShown = false; mHeld = false; buttons = 0; }
  if (curShown && !mHeld && millis() - curMovedAt > CUR_HIDE_MS) {
    curShown = false;
  }
  if (!curShown) curTopRun = 0;
  curRefresh();
}

// Each of these hands an event over once.
static bool mouseMoved() { const bool v = mMoved; mMoved = false; return v; }
static bool mouseClick() { const bool v = mLeft; mLeft = false; return v; }
static int mouseWheel() { const int v = mWheel; mWheel = 0; return v; }
static bool mouseDrag(int &dx, int &dy) {
  dx = mDragX; dy = mDragY;
  mDragX = mDragY = 0;
  return dx || dy;
}
static void mouseFlush() { mMoved = mLeft = false; mWheel = mDragX = mDragY = 0; }
static void mouseHide() { curShown = false; }
static void mouseKeep() {
  if (!ps2mAlive()) return;
  curShown = true;
  curMovedAt = millis();
}

// Keeps the pointer alive while the loop task is stuck in one long storage call.
// The caller must not draw or read the mouse until mousePumpStop() returns.
static volatile bool pumpRun = false, pumpDone = true;
static void mousePumpTask(void *) {
  while (pumpRun) {
    mouseUpdate();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  pumpDone = true;
  vTaskDelete(nullptr);
}
static void mousePumpStart() {
  if (PS2_MOUSE_PORT < 0) return;
  pumpRun = true;
  pumpDone = false;                  // same core: the pin interrupt stays there
  if (xTaskCreatePinnedToCore(mousePumpTask, "mpump", 4096, nullptr, 2, nullptr,
                              xPortGetCoreID()) != pdPASS) {
    pumpRun = false;
    pumpDone = true;
  }
}
static void mousePumpStop() {
  pumpRun = false;
  while (!pumpDone) delay(1);
}

// ----------------------------------------------------------------- hit tests
// Row of a paged list under the pointer, or -1.
static int listHit(int x, int y, int first, int n) {
  if (x < 1 || x >= SCR_W - 1 || y < LIST_Y || y >= LIST_Y + ROWS * ROW_H) return -1;
  const int i = first + (y - LIST_Y) / ROW_H;
  return i < n ? i : -1;
}

// Entry under the pointer on the browser screen, or -1.
static int browserHit(int x, int y, int n, bool root, bool grid, int sel) {
  int i = -1;
  if (root) {
    const int at = y - (LIST_Y + 4);
    if (x >= 2 && x < 318 && at >= 0 && at % (DRIVE_H + 6) < DRIVE_H) i = at / (DRIVE_H + 6);
  } else if (grid) {
    if (x >= 2 && x < 317 && y >= LIST_Y && y < LIST_Y + 2 * GRID_H)
      i = sel / GRID_PER * GRID_PER + (y - LIST_Y) / GRID_H * 3 + (x - 2) / 105;
  } else if (x < 317) {
    return listHit(x, y, sel / ROWS * ROWS, n);
  }
  return i < n ? i : -1;
}

// Row of a popup whose box starts at y and shows `vis` rows from `skip`.
static int popupHit(int x, int y, int top, int skip, int vis) {
  const int at = y - (top + 38);
  return x >= 18 && x < 302 && at >= 0 && at < vis * 18 ? skip + at / 18 : -1;
}

// Bottom row of the on-screen keyboard: EN/AR Caps <- -> Bksp OK Cancel.
#define OSK_FN 7
static const int16_t OSK_FN_X[OSK_FN + 1] = {5, 55, 99, 137, 175, 221, 261, 317};
static int oskFnW(int i) { return OSK_FN_X[i + 1] - OSK_FN_X[i] - 2; }
static int oskFnAt(int x) {          // the key whose column holds x
  int i = 0;
  while (i < OSK_FN - 1 && x >= OSK_FN_X[i + 1]) i++;
  return i;
}

// On-screen keyboard with n character keys. col is 0..6 on the bottom row.
static bool oskHit(int x, int y, int n, int &row, int &col) {
  const int rows = (n + 9) / 10, fnY = 64 + rows * 24 + 2;
  if (x < 5) return false;
  if (y >= fnY && y < fnY + 22) {
    col = oskFnAt(x);
    row = rows;
    return x < OSK_FN_X[col] + oskFnW(col);
  }
  if (y < 64 || (y - 64) / 24 >= rows || (y - 64) % 24 >= 22 || (x - 5) % 31 >= 29) return false;
  row = (y - 64) / 24;
  col = (x - 5) / 31;
  return col < 10 && row * 10 + col < n;
}

// Time under the pointer on the 312 px seek bar.
static uint32_t barMs(int x, uint32_t durMs) {
  return (uint32_t)((uint64_t)constrain(x - 4, 0, 312) * durMs / 312);
}

// ------------------------------------------------------------------- input
static bool writing = false;         // a file action is running
static bool menuWanted = false;      // boot menu asked for while writing
static bool startTapped = false;     // Start pressed and released on its own
static uint16_t padHeld = 0;         // raw buttons held at the last poll

static void savePrefs();

static bool typing = false;          // a name prompt reads the keyboard itself
static bool namePrompt(const char *title, const std::string &dir, const std::string &original,
                       std::string &name);
static bool menuAsked = false;       // Select+Square: player / reader menu
static bool searchAsked = false;     // Ctrl+F in the browser
static bool markAsked = false;       // B key: bookmarks
static bool vizAsked = false;        // F key: spectrum on / off
static bool vizOn = true;
static bool gridView = false;        // browser: thumbnails instead of the list
static uint8_t kbKey = 0;            // keyboard key with no pad equivalent
static char kbText[8];

// One keyboard press per poll, turned into pad buttons. Arrows also count as
// held so scrolling and panning work.
static void kbPoll(uint16_t &held, uint16_t &tap) {
  held = tap = 0;
  kbKey = 0;
  if (!ps2Present()) return;
  Ps2Event e;
  if (ps2Next(e)) {
    const uint8_t k = e.key;
    if (k == K2_UP) tap = PAD_UP;
    else if (k == K2_DOWN) tap = PAD_DOWN;
    else if (k == K2_LEFT) tap = PAD_LEFT;
    else if (k == K2_RIGHT) tap = PAD_RIGHT;
    else if (!e.repeat) {
      if (k == K2_ENTER) tap = PAD_CROSS;
      else if (k == K2_ESC || k == K2_BKSP) tap = PAD_CIRCLE;
      else if (k == K2_PGUP) tap = PAD_L1;
      else if (k == K2_PGDN) tap = PAD_R1;
      else if (k == K2_F3) tap = PAD_TRIANGLE;
      else if (k == K2_TAB) startTapped = true;
      else if (k == K2_CHAR || k == K2_DEL || k == K2_F2 || k == K2_HOME || k == K2_END) {
        kbKey = k;
        memcpy(kbText, e.text, sizeof(kbText));
        if (k == K2_CHAR) {
          if (!strcmp(e.text, " ")) tap = PAD_CROSS;           // pause / zoom
          else if (!strcmp(e.text, "+") || !strcmp(e.text, "=")) tap = PAD_R2;
          else if (!strcmp(e.text, "-")) tap = PAD_L2;
        }
      }
    }
  }
  if (ps2Held(0x175)) held |= PAD_UP;
  if (ps2Held(0x172)) held |= PAD_DOWN;
  if (ps2Held(0x16B)) held |= PAD_LEFT;
  if (ps2Held(0x174)) held |= PAD_RIGHT;
}

static void backToMenu() {
  if (writing) { menuWanted = true; return; }        // finish safely first
  const esp_partition_t *p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "boot-menu");
  if (!p) p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (!p) return;
  saveLive();                        // leaving counts as Stop
  if (ringDirty) ringSave();
  savePrefs();
  if (esp_ota_set_boot_partition(p) == ESP_OK)
    esp_restart();                   // no drawing: display task may be busy
}

static bool rawButtons = false;      // a tool reads right / middle click itself

static void screenSleep() {
  screenGate.sleep();
  ledcWrite(TFT_BL, 0);              // playback carries on in the dark
}

// Newly pressed buttons. Also handles the boot-menu combo and the BOOT button
// (short press = next file, hold 1.5 s = boot menu). Works everywhere:
// browser, video, audio and image viewer all poll through here.
static uint16_t pollInput() {
  static uint16_t prev = 0;
  static uint32_t lastRead = 0, downAt = 0;
  static bool darkClick = false;
  mouseUpdate();
  if (screenGate.off || screenGate.hold) {           // no screen may see the click
    darkClick |= mLeft || mRight || mMiddle;
    mouseFlush();
    mRight = mMiddle = false;
  }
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

  static uint16_t kbDpad = 0;        // bits the keyboard added to padDpad
  padDpad &= ~kbDpad;
  // A one-read glitch (the Analog button, say) never becomes a press.
  static uint16_t lastRaw = 0, steady = 0;
  static uint32_t rawAt = 0;
  const uint16_t raw = padRead();
  if (raw == lastRaw || millis() - rawAt > 30) steady = raw;
  lastRaw = raw;
  rawAt = millis();
  if (screenGate.off || screenGate.hold) {
    bool key = false;
    Ps2Event e;
    while (ps2Next(e)) key |= !e.repeat;
    key |= ps2ScreenAsked || ps2MenuAsked;
    ps2ScreenAsked = ps2MenuAsked = false;
    ps2SettingsAt = 0;
    const bool boot = digitalRead(BTN_BOOT) == LOW;
    const bool was = screenGate.off;
    screenGate.filter(key || (steady & ~prev) || darkClick || boot,
                      steady || ps2AnyHeld() || mHeld || boot);
    if (was && !screenGate.off) ledcWrite(TFT_BL, backlight);
    darkClick = false;
    prev = steady;
    padHeld = padDpad = 0;
    padSX = padSY = 0;
    downAt = 0;
    startTapped = false;
    kbKey = 0;
    return 0;
  }
  uint16_t kbHeld = 0, kbTap = 0;
  if (!typing) kbPoll(kbHeld, kbTap);
  if (ps2ScreenAsked) {              // F9
    ps2ScreenAsked = false;
    screenSleep();
    return 0;
  }
  if (mRight && !rawButtons) { mRight = false; tap |= PAD_CIRCLE; }   // right button = back / cancel
  if (mMiddle && !rawButtons) { mMiddle = false; menuAsked = true; }
  if (!typing && kbKey == K2_CHAR && (ps2Held(0x14) || ps2Held(0x114)) &&
      (!strcmp(kbText, "f") || !strcmp(kbText, "F") || !strcmp(kbText, "ب")))
    searchAsked = true;
  if (!typing && kbKey == K2_CHAR &&
      (!strcmp(kbText, "v") || !strcmp(kbText, "V") || !strcmp(kbText, "ر")))
    picAsked = true;
  if (!typing && kbKey == K2_CHAR) {   // players only; same keys in Arabic layout
    const char *t = kbText;
    if (!strcmp(t, "g") || !strcmp(t, "G") || !strcmp(t, "ل") || !strcmp(t, "لأ")) scrubAsked = true;
    else if (!strcmp(t, "[") || !strcmp(t, "{") || !strcmp(t, "ج")) abKey = '[';
    else if (!strcmp(t, "]") || !strcmp(t, "}") || !strcmp(t, "د")) abKey = ']';
    else if (!strcmp(t, "\\") || !strcmp(t, "|")) abKey = '\\';
    else if (!strcmp(t, "b") || !strcmp(t, "B") || !strcmp(t, "لا") || !strcmp(t, "لآ")) markAsked = true;
    else if (!strcmp(t, "f") || !strcmp(t, "F") || !strcmp(t, "ب")) vizAsked = true;
  }
  if (ps2MenuAsked) {                // Ctrl+Alt+Esc or F10
    ps2MenuAsked = false;
    backToMenu();
  }
  kbDpad = (kbHeld | kbTap) & (PAD_UP | PAD_DOWN | PAD_LEFT | PAD_RIGHT) & ~padDpad;
  padDpad |= kbDpad;
  padHeld = steady;
  uint16_t held = steady | kbHeld | kbTap;
  const uint16_t combo = PAD_START | PAD_SELECT | PAD_L1 | PAD_R1;
  if ((held & combo) == combo) backToMenu();
  uint16_t pressed = held & ~prev;
  uint16_t released = prev & ~held;
  prev = held;

  // For the browser: Start counts on release, and only if nothing joined it.
  static bool startClean = false;
  if (pressed & PAD_START) startClean = true;
  if ((held & PAD_START) && (held & ~PAD_START)) startClean = false;
  if ((released & PAD_START) && startClean) startTapped = true;

  // Select counts as a tap on release, and only if nothing joined it.
  static bool selectClean = false;
  if (pressed & PAD_SELECT) selectClean = true;
  if ((held & PAD_SELECT) && (held & ~PAD_SELECT)) selectClean = false;
  if ((pressed & PAD_TRIANGLE) && (held & PAD_SELECT)) picAsked = true;
  if ((pressed & (PAD_LEFT | PAD_RIGHT)) && (held & PAD_SELECT)) scrubAsked = true;
  if ((pressed & PAD_SQUARE) && (held & PAD_SELECT)) menuAsked = true;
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
  // Not asked for a while means another screen had the input: a direction held
  // since then does not step at once.
  const bool away = r.seen && (int32_t)(millis() - r.seen) > 600;
  r.seen = millis() | 1;
  if (away && dir) {
    r.last = dir;
    r.next = millis() + first;
    return 0;
  }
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

// Hold-to-repeat for one button. Arm it on the press itself, so that a button
// already down when a screen opens does nothing there.
static void holdArm(Hold &h, int id) {
  h.id = id;
  h.next = millis() + REPEAT_FIRST;
}
// `down` is the armed id while that button is still held, else 0.
static bool holdDue(Hold &h, int down) {
  if (!h.id || down != h.id) { h.id = 0; return false; }
  if ((int32_t)(millis() - h.next) < 0) return false;
  h.next = millis() + REPEAT_EVERY;
  return true;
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
  if (picAsked) {
    picAsked = false;
    if (videoActive) {
      picMode = (picMode + 1) % PIC_MODES;
      buildPicLut();
      if (!hudPersist) hudUntil = millis() + HUD_MS;
    }
  }
  if (!k) return;
  bool flash = false;                // brief overlay after a setting changed
  if (k & (PAD_CIRCLE | PAD_SQUARE)) stopRequested = true;
  if (k & PAD_R1) skipDelta = 1;
  if (k & PAD_L1) skipDelta = -1;
  if (k & (PAD_CROSS | PAD_START)) { paused = !paused; audioPaused = paused; flash = true; }
  if (k & PAD_RIGHT) { seekDeltaMs += 10000; flash = true; }
  if (k & PAD_LEFT)  { seekDeltaMs -= 10000; flash = true; }
  if (k & PAD_UP)   { muted = false; volumePct = min(VOL_MAX, volumePct + VOL_STEP); flash = true; }
  if (k & PAD_DOWN) { muted = false; volumePct = max(0, volumePct - VOL_STEP); flash = true; }
  if (k & PAD_SELECT) { muted = !muted; flash = true; }
  if (k & (PAD_R2 | PAD_L2)) { adjustBrightness(k); flash = true; }
  if (k & PAD_TRIANGLE) { playMode = playMode == MODE_ONCE ? MODE_REPEAT : MODE_ONCE; flash = true; }
  if (k & PAD_R3) { speedPct = speedPct >= 150 ? 50 : speedPct + 25; flash = true; }
  if (k & PAD_L3) { hudPersist = !hudPersist; hudUntil = millis(); }
  if (flash && !hudPersist) hudUntil = millis() + HUD_MS;
}

// A-B loop and seek bar. Call before playbackKeys(): while the bar is open it
// takes its own buttons out of `k`. A seek to be done is left in scrubTo.
static void transportKeys(uint16_t &k, uint32_t posMs, uint32_t durMs) {
  static Repeat fine = {0, 0};
  const uint8_t ab = abKey;
  abKey = 0;
  if (ab == '[') {
    loopA = posMs;
    loopB = -1;
  } else if (ab == ']') {
    if (loopB >= 0) loopA = loopB = -1;
    else if (loopA >= 0 && posMs >= (uint32_t)loopA + AB_MIN_MS) loopB = posMs;
  } else if (ab == '\\') {
    loopA = loopB = -1;
  }
  if (ab && !hudPersist) hudUntil = millis() + HUD_MS;
  if (loopB >= 0 && !paused && posMs >= (uint32_t)loopB) scrubTo = loopA;

  if (scrubAsked) {
    scrubAsked = false;
    if (!scrubOn && durMs) {
      scrubOn = true;
      scrubMs = posMs < durMs ? posMs : durMs;
      fine = {heldHorizontal(64), millis() + 500};   // the opening press does not move
    }
  }
  if (!scrubOn) return;
  // fine: 1% of the file, kept within 1..5 s; coarse: 10%
  const uint32_t step = constrain(durMs / 100, (uint32_t)1000, (uint32_t)5000);
  int64_t t = scrubMs;
  t += (int64_t)repeatStep(fine, heldHorizontal(64), 400, 100) * step;
  if (k & PAD_R1) t += durMs / 10;
  if (k & PAD_L1) t -= durMs / 10;
  scrubMs = t < 0 ? 0 : t > durMs ? durMs : (uint32_t)t;
  if (k & PAD_CROSS) {
    scrubTo = scrubMs;
    scrubOn = false;
  } else if (k & (PAD_CIRCLE | PAD_SQUARE)) {
    scrubOn = false;
  }
  if (!scrubOn && !hudPersist) hudUntil = millis() + HUD_MS;
  k &= ~(PAD_LEFT | PAD_RIGHT | PAD_L1 | PAD_R1 | PAD_CROSS | PAD_START | PAD_CIRCLE | PAD_SQUARE);
}

// Mouse in a player; call before transportKeys(). Left: pause, or commit the
// seek bar; on the progress bar it opens that bar. Wheel: volume.
static void playerMouse(uint16_t &k, uint32_t durMs) {
  const bool moved = mouseMoved(), overlay = hudWanted();
  if (moved && !hudPersist) hudUntil = millis() + HUD_MS;
  if (scrubOn) {
    mouseKeep();
    if (moved && durMs && onSeekBar(mouseX(), mouseY(), SCR_H)) scrubMs = barMs(mouseX(), durMs);
  }
  if (mouseClick()) {
    const int x = mouseX(), y = mouseY();
    const bool bar = onSeekBar(x, y, SCR_H);
    if (scrubOn) {                   // on the bar: seek there; elsewhere: close it
      if (bar && durMs) scrubMs = barMs(x, durMs);
      k |= bar ? PAD_CROSS : PAD_CIRCLE;
    }
    else if (overlay && topArmed() && y < 15 && x >= HUD_BTN_X && x < HUD_BTN_X + HUD_BTN_W) menuAsked = true;
    else if (overlay && bar) scrubAsked = true;
    else k |= PAD_CROSS;
  }
  const int wheel = mouseWheel();
  if (wheel) {
    muted = false;
    volumePct = constrain(volumePct - wheel * VOL_STEP, 0, VOL_MAX);
    if (!hudPersist) hudUntil = millis() + HUD_MS;
  }
}

// ------------------------------------------------------------------ screen
static void message(const char *a, const char *b = "") {
  screenFill(themed(T_BG));
  gfx->setTextColor(themed(T_TEXT));
  gfx->setTextSize(2);
  gfx->setCursor(10, 90);  gfx->print(a);
  gfx->setCursor(10, 130); gfx->print(b);
  shadowOk = false;                  // the text is not in the shadow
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

static std::string fitText(const std::string &s, int maxW, bool big, int tail);

static int textW(const std::string &s, bool big);

static std::vector<Cue> subCues;       // of the file now playing
static int subShown = -1;              // cue laid out in subLine
static char subLine[2][160];

// Loads name.srt (video) or name.lrc (audio) from beside the file, if any.
static void subLoad(const std::string &media, bool lrc) {
  std::vector<Cue>().swap(subCues);
  subShown = -1;
  const std::string path = media.substr(0, media.rfind('.')) + (lrc ? ".lrc" : ".srt");
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) return;
  std::string text;
  char buf[512];
  ssize_t r;
  while (text.size() < 192 * 1024 && (r = ::read(fd, buf, sizeof(buf))) > 0) text.append(buf, r);
  ::close(fd);
  subParse(text, lrc, subCues);
}

// A cue as at most two screen lines; a long single line is broken at a space.
static void subLayout(const std::string &s) {
  const size_t nl = s.find('\n');
  std::string one = s.substr(0, nl), two = nl == std::string::npos ? "" : s.substr(nl + 1);
  if (two.empty() && textW(one, false) > 312) {
    size_t cut = 0;
    for (size_t at = one.find(' '); at != std::string::npos; at = one.find(' ', at + 1)) {
      if (textW(one.substr(0, at), false) > 312) break;
      cut = at;
    }
    if (cut) { two = one.substr(cut + 1); one = one.substr(0, cut); }
  }
  snprintf(subLine[0], sizeof(subLine[0]), "%s", fitText(one, 312, false, 0).c_str());
  snprintf(subLine[1], sizeof(subLine[1]), "%s", fitText(two, 312, false, 0).c_str());
}

static Hud makeHud(const char *name, uint32_t posMs, uint32_t durMs, bool on,
                   const char *src) {
  Hud h = {};
  if (scrubOn && durMs) {            // seek bar replaces the overlay
    char now[12], to[12], end[12];
    if (posMs > durMs) posMs = durMs;
    clockText(now, sizeof(now), posMs);
    clockText(to, sizeof(to), scrubMs);
    clockText(end, sizeof(end), durMs);
    h.on = h.scrub = true;
    snprintf(h.t1, sizeof(h.t1), "SEEK %s / %s   now %s", to, end, now);
    h.fill = (uint16_t)((uint64_t)posMs * 312 / durMs);
    h.mark = (uint16_t)((uint64_t)scrubMs * 312 / durMs);
    return h;
  }
  const int cue = subAt(subCues, posMs);
  if (cue >= 0) {
    if (cue != subShown) subLayout(subCues[cue].text);
    subShown = cue;
    memcpy(h.sub, subLine, sizeof(h.sub));
  }
  h.on = on;
  if (!on) {
    h.on = h.bare = cue >= 0;
    return h;
  }
  h.btn = topArmed();
  static const char *const modes[] = {"ONCE", "REPEAT 1"};
  const char *speed = speedPct == 150 ? "1.5x" : speedPct == 125 ? "1.25x"
                    : speedPct == 75 ? "0.75x" : speedPct == 50 ? "0.5x" : "1.0x";
  char vol[10], a[12], b[12], r[12];
  volumeText(vol, sizeof(vol));
  static std::string nameFor, nameShown;   // laid out once per file, not per frame
  if (nameFor != name) {
    nameFor = name;
    nameShown = fitText(nameFor, 278, false, 6);
  }
  snprintf(h.l1, sizeof(h.l1), "%s", nameShown.c_str());
  snprintf(h.src, sizeof(h.src), "%s", src);
  char rate[20] = "";
  if (hudRate && pickOutRate(hudRate) != hudRate)
    snprintf(rate, sizeof(rate), "%lu>%luHz", (unsigned long)hudRate,
             (unsigned long)pickOutRate(hudRate));
  else if (hudRate)
    snprintf(rate, sizeof(rate), "%luHz", (unsigned long)hudRate);
  static const char *const pics[] = {"STD", "SOFT", "VIVID"};
  snprintf(h.l2, sizeof(h.l2), "%s BL%3d%% %-5s %-8s %-5s %s", vol, brightShown(), speed,
           modes[playMode], videoActive ? pics[picMode] : "", rate);
  if (durMs && posMs > durMs) posMs = durMs;
  clockText(a, sizeof(a), posMs);
  clockText(b, sizeof(b), durMs);
  clockText(r, sizeof(r), durMs > posMs ? durMs - posMs : 0);
  snprintf(h.t1, sizeof(h.t1), "%s %s  -%s  / %s%s", paused ? "||" : "> ", a, r, b,
           loopB >= 0 ? "  A-B" : loopA >= 0 ? "  A-" : "");
  h.fill = durMs ? (uint16_t)((uint64_t)posMs * 312 / durMs) : 0;
  return h;
}

static bool sameHud(const Hud &a, const Hud &b) {
  return a.on == b.on && a.bare == b.bare && !memcmp(a.sub, b.sub, sizeof(a.sub)) && a.btn == b.btn && a.scrub == b.scrub && a.mark == b.mark && a.fill == b.fill && !strcmp(a.l1, b.l1) && !strcmp(a.src, b.src) &&
         !strcmp(a.l2, b.l2) && !strcmp(a.t1, b.t1);
}

// ----------------------------------------------------------------- overlay
// Everything is drawn into RAM first and reaches the panel in one transfer, so
// there is never a moment with video but no text (that was the flicker).
static void cvFill(const Canvas &c, int x, int y, int w, int h, uint16_t color) {
  if (!c.raw) color = themed(color);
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
  if (!c.raw) color = themed(color);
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

static void cvText(const Canvas &in, int x, int y, const char *s) {
  Canvas c = in;                     // text laid over pictures keeps its colours
  c.raw = true;
  cvGlyphs(c, x + 1, y + 1, s, C_BLACK);             // drop shadow
  cvGlyphs(c, x, y, s, C_WHITE);
}

// ------------------------------------------------------- UTF-8 text on a canvas
static uint32_t utf8Get(const std::string &s, size_t &i) {
  const uint8_t c = s[i++];
  if (c < 0x80) return c;
  int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
  uint32_t cp = c & (0x3F >> n);
  while (n-- > 0 && i < s.size() && ((uint8_t)s[i] & 0xC0) == 0x80)
    cp = (cp << 6) | (s[i++] & 0x3F);
  return cp;
}

static size_t utf8Prev(const std::string &s, size_t i) {
  if (i) do i--; while (i && ((uint8_t)s[i] & 0xC0) == 0x80);
  return i;
}

static size_t utf8Next(const std::string &s, size_t i) {
  if (i < s.size()) utf8Get(s, i);
  return i;
}

// 0 = neutral, 1 = left to right, 2 = Arabic
static uint8_t textDir(uint32_t c) {
  if (c >= 0x0600 && c <= 0x06FF) {
    if ((c >= 0x0660 && c <= 0x0669) || (c >= 0x06F0 && c <= 0x06F9)) return 1;
    return c == 0x060C || c == 0x061B || c == 0x061F ? 0 : 2;
  }
  return c >= 0x80 || isalnum((int)c) ? 1 : 0;
}

static bool textRtl(const std::string &s) {
  for (size_t i = 0; i < s.size();) {
    const uint8_t d = textDir(utf8Get(s, i));
    if (d) return d == 2;
  }
  return false;
}

// UTF-8 to screen cells, left to right as seen: Arabic is shaped and reversed,
// other runs keep their order. Returns the cell position of a cursor that sits
// before byte `cursor`.
static int layoutText(const std::string &s, size_t cursor, std::vector<Cell> &out) {
  std::vector<uint16_t> cp;
  std::vector<uint8_t> dir;
  size_t cur = 0;
  for (size_t i = 0; i < s.size();) {
    const size_t at = i;
    uint32_t c = utf8Get(s, i);
    if (arIsSkipped(c)) continue;                    // harakat are not drawn
    if (c > 0xFFFF) c = '?';
    cp.push_back(c);
    dir.push_back(textDir(c));
    if (at < cursor) cur = cp.size();
  }
  const int n = cp.size();
  uint8_t base = 1;
  for (int i = 0; i < n; i++)
    if (dir[i]) { base = dir[i]; break; }
  uint8_t prev = base;
  for (int i = 0; i < n;) {                          // neutrals follow neighbours
    if (dir[i]) { prev = dir[i++]; continue; }
    int j = i;
    while (j < n && !dir[j]) j++;
    const uint8_t next = j < n ? dir[j] : base;
    for (; i < j; i++) dir[i] = prev == next ? prev : base;
  }
  std::vector<int> starts;
  for (int i = 0; i < n; i++)
    if (!i || dir[i] != dir[i - 1]) starts.push_back(i);
  starts.push_back(n);
  const int runs = (int)starts.size() - 1;
  out.clear();
  int cursorCell = 0;
  for (int r = 0; r < runs; r++) {
    const int q = base == 2 ? runs - 1 - r : r;
    const int a = starts[q], b = starts[q + 1], at = out.size();
    const bool here = (int)cur >= a && ((int)cur < b || (b == n && (int)cur == n));
    if (dir[a] == 2) {
      std::vector<uint16_t> w(cp.begin() + a, cp.begin() + b);
      const int m = arShape(w.data(), w.size());
      for (int i = m - 1; i >= 0; i--) {
        uint16_t ch = w[i];
        if (ch == '(') ch = ')';
        else if (ch == ')') ch = '(';
        out.push_back({ch, true});
      }
      if (here) {
        std::vector<uint16_t> head(cp.begin() + a, cp.begin() + cur);
        const int p = head.empty() ? 0 : arShape(head.data(), head.size());
        cursorCell = at + max(0, m - p);
      }
    } else {
      for (int i = a; i < b; i++) out.push_back({cp[i], cp[i] >= 0x80 && arIsSupported(cp[i])});
      if (here) cursorCell = at + (cur - a);
    }
  }
  return cursorCell;
}

// big = 12x18 cells (list rows), else 6x12 Latin / 8x16 Arabic
static int cellW(const Cell &c, bool big) { return big ? 12 : c.ar ? AR_W : FONT_W; }

static void cvCell(const Canvas &c, int x, int y, const Cell &t, uint16_t color, bool big) {
  if (!c.raw) color = themed(color);
  const uint8_t *g = t.ar ? arGlyph(t.ch)
                          : FONT6X12[(t.ch >= 32 && t.ch <= 126 ? t.ch : '?') - 32];
  const int sw = t.ar ? AR_W : FONT_W, sh = t.ar ? AR_H : FONT_H;
  const int w = cellW(t, big), h = big ? 18 : sh;
  if (!big && !t.ar) y += 2;                         // share a baseline
  for (int dy = 0; dy < h; dy++) {
    const int yy = y + dy - c.y;
    const uint8_t bits = g[dy * sh / h];
    if (!bits || yy < 0 || yy >= c.h) continue;
    uint16_t *p = c.px + (size_t)yy * c.w;
    for (int dx = 0; dx < w; dx++) {
      const int xx = x + dx - c.x;
      if ((bits & (0x80 >> (dx * sw / w))) && xx >= 0 && xx < c.w) p[xx] = color;
    }
  }
}

static int textW(const std::string &s, bool big) {
  std::vector<Cell> cells;
  layoutText(s, 0, cells);
  int w = 0;
  for (const Cell &t : cells) w += cellW(t, big);
  return w;
}

static void cvUtf8(const Canvas &c, int x, int y, const std::string &s, uint16_t color, bool big) {
  std::vector<Cell> cells;
  layoutText(s, 0, cells);
  for (const Cell &t : cells) {
    cvCell(c, x, y, t, color, big);
    x += cellW(t, big);
  }
}

// Shortens to maxW pixels on a character boundary. The last `tail` characters
// are kept; tail 0 cuts the end, tail -1 keeps only the end.
static std::string fitText(const std::string &s, int maxW, bool big, int tail) {
  if (textW(s, big) <= maxW) return s;
  if (tail < 0) {
    size_t from = 0;
    std::string out = s;
    while (from < s.size() && textW(out, big) > maxW) {
      from = utf8Next(s, from);
      out = "~" + s.substr(from);
    }
    return out;
  }
  size_t back = s.size();
  for (int i = 0; i < tail; i++) back = utf8Prev(s, back);
  const std::string end = "~" + s.substr(back);
  size_t head = back;
  std::string out = end;
  while (head) {
    head = utf8Prev(s, head);
    out = s.substr(0, head) + end;
    if (textW(out, big) <= maxW) break;
  }
  return out;
}

static Canvas screenCv() { return {fb[0], 0, 0, SCR_W, SCR_H}; }

// Copies whole screen lines of fb[0] to the panel in one transfer.
static void blit(int y, int h) {
  panelPush(0, y, fb[0] + (size_t)y * SCR_W, SCR_W, h);
}

static void cvUtf8(const Canvas &c, int x, int y, const std::string &s, uint16_t color, bool big);

// Draws whatever part of the playback overlay falls inside the canvas.
static void subText(const Canvas &c, int y, const char *s) {
  const int x = (SCR_W - textW(s, false)) / 2;
  cvUtf8(c, x + 1, y + 1, s, C_BLACK, false);
  cvUtf8(c, x, y, s, C_WHITE, false);
}

static void hudCompose(const Canvas &in, const Hud &h) {
  Canvas c = in;                     // it lies over video: never re-themed
  c.raw = true;
  const int by = SCR_H - OV_BOT;
  if (h.bare) {                      // only a subtitle, no overlay
    const bool two = h.sub[1][0];
    cvStipple(c, two ? SCR_H - OV_H : by, SCR_H);
    subText(c, two ? SCR_H - OV_H : by + 4, h.sub[0]);
    if (two) subText(c, SCR_H - 16, h.sub[1]);
    return;
  }
  if (h.scrub) {
    cvStipple(c, by, SCR_H);
    cvText(c, 4, by + 2, h.t1);
    cvFill(c, 4, by + 18, 312, 3, T_LINE);
    cvFill(c, 4, by + 18, h.fill, 3, T_ACC);
    cvFill(c, 4 + h.fill, by + 16, 2, 7, C_WHITE);    // where playback is
    cvFill(c, 3 + h.mark, by + 15, 3, 9, C_YELLOW);   // where it would jump to
    return;
  }
  cvStipple(c, 0, OV_TOP);
  cvStipple(c, by, SCR_H);
  bool plain = true;
  for (const char *p = h.l1; *p; p++) plain &= (uint8_t)*p < 0x80;
  if (plain) {
    cvText(c, 4, 2, h.l1);
  } else {                                           // Arabic title
    cvUtf8(c, 5, 1, h.l1, C_BLACK, false);
    cvUtf8(c, 4, 0, h.l1, C_WHITE, false);
  }
  cvText(c, SCR_W - 4 - (int)strlen(h.src) * FONT_W, 2, h.src);
  if (h.btn) {
    cvFill(c, HUD_BTN_X, 1, HUD_BTN_W, 13, T_SEL);
    cvGlyphs(c, HUD_BTN_X + 2, 2, "Bookmarks", T_TEXT);
  }
  cvText(c, 4, 17, h.l2);
  if (h.sub[0][0]) {                 // the subtitle takes the time's row
    std::string s = h.sub[0];
    if (h.sub[1][0]) s = s + " " + h.sub[1];
    subText(c, by, fitText(s, 312, false, 0).c_str());
  } else {
    cvText(c, 4, by + 2, h.t1);
  }
  cvFill(c, 4, by + 18, h.fill, 3, T_ACC);           // thin 3 px progress bar
  cvFill(c, 4 + h.fill, by + 18, 312 - h.fill, 3, T_LINE);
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
      panelPush(0, y, row, SCR_W, 1);
    } else {
      if (s.x > 0) panelPush(0, y, row, s.x, 1);
      if (right < SCR_W) panelPush(right, y, row + right, SCR_W - right, 1);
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

// Soft knee for boosted volume: straight up to 32767 - room, then bends and
// never reaches full scale. Valid for |v| <= 65536 and room <= 8191.
static inline int32_t softLimit(int32_t v, int32_t room) {
  const int32_t knee = 32767 - room;
  const int32_t a = v < 0 ? -v : v;
  if (a <= knee) return v;
  const int32_t y = knee + (a - knee) * room / (a - knee + room);
  return v < 0 ? -y : y;
}

// Linear-interpolation resampler: handles the file rate and playback speed.
// PCM snapshot for the spectrum. audioTask writes only while vizFull is false,
// the player reads only while it is true: no lock needed.
static int16_t vizPcm[FFT_N];
static volatile bool vizFull = false;
static void vizTap(const int16_t *stereo, int n) {
  static int fill = 0;
  if (vizFull) { fill = 0; return; }
  for (int i = 0; i < n && fill < FFT_N; i++) vizPcm[fill++] = stereo[2 * i];
  if (fill == FFT_N) {
    __sync_synchronize();
    vizFull = true;
    fill = 0;
  }
}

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
      // the knee comes in gradually: none at 100%, full (-2.5 dBFS) from 150%
      const int32_t room = vol <= 100 ? 0 : vol >= 150 ? 8191 : (vol - 100) * 8191 / 50;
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
        v = (v * vol) / 100;           // in range by itself up to 100%
        if (room) v = softLimit(v, room);
        out[2 * n] = out[2 * n + 1] = (int16_t)v;       // same in L and R
        n++;
        phase += step;
      }
      audioStarved = dry;
      vizTap(out, n);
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
      if (s.fb < 0) {                // audio only: plain slate behind the text
        std::fill_n(underTop, SCR_W * OV_H, (uint16_t)T_BG);
        std::fill_n(underBot, SCR_W * OV_H, (uint16_t)T_BG);
      }
    }
    const bool changed = s.fresh || !sameHud(s.hud, drawn);
    if (s.fb >= 0) {
      uint16_t *px = fb[s.fb];
      saveUnder(px, s);
      if (s.hud.on) hudCompose({px, s.x, s.y, s.w, s.h}, s.hud);
      // RGB565 little-endian, row stride = decoded width * 2
      panelPush(s.x, s.y, px, s.w, s.h);
      xQueueSend(fbFreeQ, &s.fb, portMAX_DELAY);
      // letterbox / pillarbox parts of the strips: only when the text changes
      if ((s.w < SCR_W || s.h < SCR_H) && changed && (s.hud.on || drawn.on))
        for (int i = 0; i < 2; i++) stripOutside(stripRender(i, s.hud), s);
    } else if (changed && (s.hud.on || drawn.on)) {   // paused or audio only
      for (int i = 0; i < 2; i++) {
        const int y0 = stripRender(i, s.hud);
        panelPush(0, y0, stripBuf, SCR_W, OV_H);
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
static AviMp3 aviMp3;                // used by the reader task only, while it runs

// Internal RAM when there is room to spare (faster), else PSRAM.
static Mp3Dec *mp3Alloc() {
  Mp3Dec *d = nullptr;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > sizeof(Mp3Dec) + 96 * 1024)
    d = (Mp3Dec *)heap_caps_malloc(sizeof(Mp3Dec), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!d) d = (Mp3Dec *)heap_caps_malloc(sizeof(Mp3Dec), MALLOC_CAP_SPIRAM);
  return d;
}

static void aviMp3Free() {
  heap_caps_free(aviMp3.dec);
  aviMp3.dec = nullptr;
}

// Reader task: queue audio, waiting for room. false = the file is closing.
static bool audioPush(const uint8_t *p, size_t n) {
  size_t sent = 0;
  while (!abortFile && sent < n)
    sent += xStreamBufferSend(audioSB, p + sent, n - sent, pdMS_TO_TICKS(20));
  return !abortFile;
}

// Sample rate of the first MP3 frame; 0 = none found. Leaves the file rewound.
static int aviMp3Probe() {
  uint32_t size;
  AviStream::Type t;
  int rate = 0, tries = 0;
  while (!rate && tries < 16 && (t = avi.next(size)) != AviStream::END)
    if (t == AviStream::AUDIO) {
      tries++;
      rate = AviMp3::findRate(aviMp3.buf, avi.read(aviMp3.buf, sizeof(aviMp3.buf)));
    }
  avi.seekFrame(0);
  return rate;
}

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
        if (aviMp3.dec) aviMp3.feed(chunk, n, audioPush);
        else audioPush(chunk, n);
      }
    }                                // no audio stream: chunks are skipped
  }
  Frame end = {-1, 0, 0};            // last thing this task touches
  xQueueSend(readyQ, &end, portMAX_DELAY);
  vTaskDelete(nullptr);
}

// ------------------------------------------------------------- list screen
// A full-screen scrolling list. Returns the button that ended it: Cross,
// Circle, Square (also Del), Triangle (also F2), L1 or R1.
// `tags` puts small buttons on rows tagFrom..tagTo-1 for the mouse: E edit,
// X delete, ^ v move.
static uint16_t listPick(const char *title, const std::vector<std::string> &rows, int &at,
                         const char *hint, const char *tags = "", int tagFrom = 0, int tagTo = 0) {
  const Canvas c = screenCv();
  const int n = rows.size();
  at = constrain(at, 0, max(0, n - 1));
  Repeat r = {heldVertical(64), millis() + REPEAT_FIRST};
  bool dirty = true;
  const int tagN = strlen(tags), tagX = 316 - 22 * tagN;
  mouseFlush();
  for (;;) {
    if (dirty) {
      cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
      cvFill(c, 0, 0, SCR_W, 23, T_BAR);
      cvFill(c, 0, 23, SCR_W, 1, T_LINE);
      cvUtf8(c, 6, 3, title, T_ACC, true);
      const int first = at / ROWS * ROWS;
      for (int i = first; i < first + ROWS && i < n; i++) {
        const int y = LIST_Y + (i - first) * ROW_H;
        if (i == at) {
          cvFill(c, 1, y, SCR_W - 2, ROW_H, T_SEL);
          cvFill(c, 1, y + 2, 3, ROW_H - 4, T_ACC);
        }
        const bool tagged = tagN && ps2mAlive() && i >= tagFrom && i < tagTo;
        cvUtf8(c, 8, y, fitText(rows[i], tagged ? tagX - 12 : 304, true, 6), T_TEXT, true);
        for (int j = 0; tagged && j < tagN; j++) {
          const char t[2] = {tags[j], 0};
          cvFill(c, tagX + 22 * j + 1, y + 2, 20, ROW_H - 4, T_BAR);
          cvGlyphs(c, tagX + 22 * j + 8, y + 3, t, T_ACC);
        }
      }
      if (!n) cvGlyphs(c, 8, 30, "(empty)", T_MUTED);
      cvGlyphs(c, 4, 226, hint, T_MUTED);
      blit(0, SCR_H);
      dirty = false;
    }
    uint16_t k = pollInput();
    if (kbKey == K2_DEL) k |= PAD_SQUARE;
    if (kbKey == K2_F2) k |= PAD_TRIANGLE;
    kbKey = 0;
    startTapped = false;
    const int under = listHit(mouseX(), mouseY(), at / ROWS * ROWS, n);
    if (mouseMoved() && under >= 0 && under != at) { at = under; dirty = true; }
    const int wheel = mouseWheel();
    if (wheel && n) { at = constrain(at + wheel * ROWS, 0, n - 1); dirty = true; }
    if (mouseClick() && under >= 0) {
      at = under;
      const int j = (mouseX() - tagX) / 22;
      if (tagN && at >= tagFrom && at < tagTo && mouseX() >= tagX && j < tagN)
        return tags[j] == 'E' ? PAD_TRIANGLE : tags[j] == 'X' ? PAD_SQUARE : tags[j] == '^' ? PAD_L1 : PAD_R1;
      return PAD_CROSS;
    }
    for (const uint16_t b : {PAD_CIRCLE, PAD_CROSS, PAD_SQUARE, PAD_TRIANGLE, PAD_L1, PAD_R1})
      if (k & b) return b;
    const int step = repeatStep(r, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY);
    if (step && n) { at = (at + step + n) % n; dirty = true; }
    delay(5);
  }
}

// Copies a note, cut on a character boundary.
static void noteCopy(char *dst, const std::string &s) {   // dst: Mark::note
  size_t n = s.size();
  const size_t cap = sizeof(Mark::note);
  if (n > cap - 1) {
    n = cap - 1;
    while (n && (s[n] & 0xC0) == 0x80) n--;
  }
  memset(dst, 0, cap);
  memcpy(dst, s.data(), n);
}

static void marksStore(uint64_t key, const MarkSet &s) {
  if (marksSave(key, s)) return;
  message("Not saved", "Flash storage full");
  waitMs(1500);
}

// Add, jump to, annotate and delete bookmarks. Returns where to jump, or -1.
// `text`: positions are lines. `viz`: add the spectrum switch row.
static int64_t markScreen(uint64_t key, uint32_t here, bool text, bool viz) {
  MarkSet s;
  marksLoad(key, s);
  auto where = [&](uint32_t pos) {
    char t[20];
    if (text) snprintf(t, sizeof(t), "Line %lu", (unsigned long)pos + 1);
    else clockText(t, sizeof(t), pos);
    return std::string(t);
  };
  const bool video = !text && !viz;
  const int base = viz || video ? 2 : 1;
  int at = 0;
  int64_t result = -1;
  for (;;) {
    std::vector<std::string> rows = {"+ Add bookmark: " + where(here)};
    if (viz) rows.push_back(vizOn ? "Spectrum: ON" : "Spectrum: OFF");
    if (video) rows.push_back("Scene previews 3x3 (P)");
    for (uint32_t i = 0; i < s.n; i++) rows.push_back(where(s.m[i].pos) + "  " + s.m[i].note);
    const uint16_t k = listPick("Bookmarks", rows, at, "X:add/jump TRI:note []:delete O:close",
                                "EX", base, base + s.n);
    if (k == PAD_CIRCLE) break;
    if (at == 0) {
      if (k != PAD_CROSS) continue;
      if (s.n >= MARK_MAX) { message("Bookmarks full", "Delete one first"); waitMs(1500); continue; }
      uint32_t i = 0;
      while (i < s.n && s.m[i].pos < here) i++;
      if (i == s.n || s.m[i].pos != here) {
        memmove(&s.m[i + 1], &s.m[i], (s.n - i) * sizeof(Mark));
        s.n++;
        std::string note;
        namePrompt("Note (optional)", "", "", note);       // cancel: no note
        s.m[i].pos = here;
        noteCopy(s.m[i].note, note);
        marksStore(key, s);
      }
      at = i + base;
      continue;
    }
    if (viz && at == 1) {
      if (k == PAD_CROSS) vizOn = !vizOn;
      continue;
    }
    if (video && at == 1) {
      if (k != PAD_CROSS) continue;
      result = -2;                   // the caller shows the grid
      break;
    }
    const uint32_t i = at - base;
    if (i >= s.n) continue;
    if (k == PAD_CROSS) { result = s.m[i].pos; break; }
    if (k == PAD_TRIANGLE) {
      std::string note = s.m[i].note;
      if (namePrompt("Edit note", "", "", note)) {
        noteCopy(s.m[i].note, note);
        marksStore(key, s);
      }
    } else if (k == PAD_SQUARE) {
      memmove(&s.m[i], &s.m[i + 1], (s.n - i - 1) * sizeof(Mark));
      s.n--;
      marksStore(key, s);
    }
  }
  menuAsked = markAsked = vizAsked = scrubAsked = picAsked = false;   // typed in notes
  abKey = 0;
  return result;
}

// ---------------------------------------------------------------- spectrum
// Hann window, radix-2 FFT, then log-spaced bars as levels 0..1 (-60..0 dB).
static void vizBands(const int16_t *pcm, float *level) {
  static float win[FFT_N], cs[FFT_N / 2], sn[FFT_N / 2];
  static uint8_t edge[VIZ_BARS + 1];
  static float re[FFT_N], im[FFT_N];
  if (!edge[0]) {
    for (int i = 0; i < FFT_N; i++) win[i] = 0.5f - 0.5f * cosf(6.2831853f * i / FFT_N);
    for (int i = 0; i < FFT_N / 2; i++) {
      cs[i] = cosf(6.2831853f * i / FFT_N);
      sn[i] = -sinf(6.2831853f * i / FFT_N);
    }
    edge[0] = 1;
    for (int i = 1; i <= VIZ_BARS; i++)
      edge[i] = max((int)(powf(FFT_N / 2, (float)i / VIZ_BARS) + 0.5f), edge[i - 1] + 1);
  }
  for (int i = 0, j = 0; i < FFT_N; i++) {           // bit-reversed load
    re[j] = pcm[i] * win[i];
    im[j] = 0;
    int bit = FFT_N >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j |= bit;
  }
  for (int len = 2; len <= FFT_N; len <<= 1)
    for (int i = 0; i < FFT_N; i += len)
      for (int k = 0; k < len / 2; k++) {
        const int a = i + k, b = a + len / 2, t = k * (FFT_N / len);
        const float xr = re[b] * cs[t] - im[b] * sn[t], xi = re[b] * sn[t] + im[b] * cs[t];
        re[b] = re[a] - xr;  im[b] = im[a] - xi;
        re[a] += xr;         im[a] += xi;
      }
  const float full = 32767.0f * FFT_N / 4;           // a full-scale sine
  for (int i = 0; i < VIZ_BARS; i++) {
    float peak = 1;
    for (int b = edge[i]; b < edge[i + 1] && b < FFT_N / 2; b++)
      peak = fmaxf(peak, re[b] * re[b] + im[b] * im[b]);
    const float db = 10.0f * log10f(peak / (full * full));
    level[i] = constrain((db + 60.0f) / 60.0f, 0.0f, 1.0f);
  }
}

// cyan -> emerald -> amber -> coral, bottom to top
static uint16_t vizColor(int y) {
  static const uint8_t stop[4][3] = {{40, 210, 240}, {70, 220, 140}, {250, 190, 70}, {255, 110, 100}};
  const int p = y * 3 * 256 / VIZ_H, i = min(p >> 8, 2), f = p - (i << 8);
  uint8_t c[3];
  for (int k = 0; k < 3; k++) c[k] = stop[i][k] + (stop[i + 1][k] - stop[i][k]) * f / 256;
  return RGB16(c[0], c[1], c[2]);
}

static float vizLevel[VIZ_BARS], vizBar[VIZ_BARS], vizPeak[VIZ_BARS];
static uint32_t vizAt, vizSeen;
static bool vizShown = false;        // something of it is on the screen

// Called from the .wav / .mp3 loops; draws at most 30 times a second.
static void vizDraw() {
  if (vizAsked) { vizAsked = false; vizOn = !vizOn; }
  if (millis() - vizAt < 33 || (!vizOn && !vizShown)) return;
  vizAt = millis();
  if (vizFull) {
    __sync_synchronize();
    vizBands(vizPcm, vizLevel);
    __sync_synchronize();
    vizFull = false;
    vizSeen = vizAt;
  }
  const bool quiet = paused || muted || !volumePct || vizAt - vizSeen > 150;
  const Canvas c = screenCv();
  cvFill(c, 0, VIZ_Y, SCR_W, VIZ_H, T_BG);
  bool any = false;
  for (int i = 0; i < VIZ_BARS; i++) {
    const float to = quiet ? 0 : vizLevel[i];
    vizBar[i] = to > vizBar[i] ? vizBar[i] + (to - vizBar[i]) * 0.6f : vizBar[i] * 0.8f;
    if (vizBar[i] < 0.02f) vizBar[i] = 0;
    vizPeak[i] = fmaxf(vizBar[i], vizPeak[i] - 0.025f);
    if (!vizOn) continue;
    const int x = 20 + i * 10, h = (int)(vizBar[i] * (VIZ_H - 2)), p = (int)(vizPeak[i] * (VIZ_H - 2));
    for (int y = 0; y < h; y++) cvFill(c, x, VIZ_Y + VIZ_H - 1 - y, 8, 1, vizColor(y));
    if (p) cvFill(c, x, VIZ_Y + VIZ_H - 2 - p, 8, 2, vizColor(p));
    any |= p > 0;
  }
  if (!any && !vizShown) return;     // flat and already drawn flat
  vizShown = any;
  displayWaitIdle();                 // the display task shares the panel
  blit(VIZ_Y, VIZ_H);
}

// ------------------------------------------------------------- now playing
static uint16_t *coverPx = nullptr;  // ID3 cover art of the track being played
static int coverW, coverH;

static void nowPlaying(const std::string &title, const std::string &artist) {
  const Canvas c = screenCv();
  cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
  cvFill(c, 10, 48, 82, 16, T_SEL);
  cvGlyphs(c, 18, 50, "NOW PLAYING", T_OK);
  cvFill(c, 10, 68, 300, 1, T_LINE);
  int x = 10;
  if (coverPx) {
    for (int y = 0; y < coverH; y++)
      memcpy(c.px + (size_t)(74 + (80 - coverH) / 2 + y) * SCR_W + 10 + (80 - coverW) / 2,
             coverPx + (size_t)y * coverW, coverW * 2);
    x = 100;
  }
  const int room = 310 - x;
  int y = 78;
  for (size_t from = 0, to = 0; from < title.size() && y < (artist.empty() ? 154 : 134); from = to, y += 20) {
    to = utf8Next(title, from);
    while (to < title.size() && textW(title.substr(from, utf8Next(title, to) - from), true) <= room)
      to = utf8Next(title, to);
    cvUtf8(c, x, y, title.substr(from, to - from), T_TEXT, true);
  }
  if (!artist.empty()) cvUtf8(c, x, 142, fitText(artist, room, true, 0), T_MUTED, true);
  blit(0, SCR_H);
  vizShown = false;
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
  picAsked = videoActive = false;
  scrubAsked = scrubOn = false;
  scrubTo = loopA = loopB = -1;
  abKey = 0;
  menuAsked = markAsked = vizAsked = false;
  mouseFlush();
  mouseHide();
  memset(vizBar, 0, sizeof(vizBar));
  memset(vizPeak, 0, sizeof(vizPeak));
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
  if (picMode != PIC_STD) applyPicLut(fb[target], (size_t)info.width * info.height);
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
    if (aviMp3.dec) {                // decoded to mono before the stream buffer
      aviMp3.reset();
      audioPrepare(aviMp3.rate, 1);
    } else {
      audioPrepare(avi.sampleRate, avi.channels);
    }
    startUs = avi.audioUs();
  } else {
    xStreamBufferReset(audioSB);
  }
  abortFile = false;
  readerActive = true;
  xTaskCreatePinnedToCore(readerTask, "reader", 8192, nullptr, 3, nullptr, 0);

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

static int32_t sceneGrid(uint32_t posMs);   // Tools.h

static PlayResult playAvi(const std::string &path, const char *name) {
  if (!avi.open(path.c_str(), ioBuf, IO_BUF_SZ) || !avi.isMjpeg ||
      avi.width > 320 || avi.height > 240) {
    avi.close();
    message("Unsupported file", "Need MJPEG <=320x240");
    return PLAY_BAD;
  }
  const bool mp3 = avi.audioFormat == 0x55;
  if (avi.hasAudio && ((avi.audioFormat != 1 && !mp3) || avi.channels < 1 || avi.channels > 2 ||
                       (!mp3 && avi.bits != 16) || avi.sampleRate < 8000 || avi.sampleRate > 48000)) {
    avi.close();
    message("Unsupported audio", "Need pcm_s16le or mp3");
    return PLAY_BAD;
  }
  if (avi.hasAudio && mp3) {
    const char *why = nullptr;
    aviMp3.rate = aviMp3Probe();
    if (aviMp3.rate < 8000) why = "No Layer III frames";
    else if (!(aviMp3.dec = mp3Alloc())) why = "Out of memory";
    if (why) {
      avi.close();
      message("Unsupported audio", why);
      return PLAY_BAD;
    }
    mp3Init(aviMp3.dec);
  }
  const uint32_t durMs = (uint32_t)((uint64_t)avi.totalFrames * avi.usPerFrame / 1000);
  const char *src = sourceOf(path);
  startRequests();
  subLoad(path, false);
  videoActive = true;
  screenFill(C_BLACK);

  const uint64_t key = resumeKey(path, fileSizeOf(path));
  const ResumeEntry *saved = ringFind(key);
  uint32_t posMs = saved ? saved->elapsedSec * 1000 : 0;
  live = {L_AV, key, posMs, durMs, false};
  if (posMs) {
    uint32_t frame = (uint32_t)((uint64_t)posMs * 1000 / avi.usPerFrame);
    if (!avi.seekFrame(frame)) { avi.seekFrame(0); posMs = 0; frame = 0; }
    avi.index = frame;
  }
  MediaClock clock;
  startPipeline(clock);

  bool fresh = true, needFrame = true, finished = false;
  Hud lastHud = {};
  uint8_t shownPic = picMode;
  // frame step while paused
  uint32_t shown = 0;                  // index of the frame on screen
  uint32_t stepFrom = 0, stepAt = 0;   // frame stepped from / last one asked for
  int32_t stepTo = -1;                 // frame to seek to, -1 = none
  int stepDir = 0;                     // non-zero until the stepped frame shows

  while (!stopRequested && !skipDelta) {
    uint16_t k = pollInput();
    playerMouse(k, durMs);
    transportKeys(k, posMs, durMs);
    playbackKeys(k);
    if (usbLost(path)) stopRequested = true;
    if (stopRequested || skipDelta) break;

    bool redraw = false;               // the menu painted over the video
    const bool askScene = kbKey == K2_CHAR &&
        (!strcmp(kbText, "p") || !strcmp(kbText, "P") || !strcmp(kbText, "ح"));
    if (menuAsked || markAsked || askScene) {
      audioPaused = true;
      displayWaitIdle();
      kbKey = 0;
      int64_t to = askScene ? -2 : markScreen(key, posMs, false, false);
      if (to == -2) {                  // reads the file: reader task out first
        stopPipeline();
        displayWaitIdle();
        to = sceneGrid(posMs);
        menuAsked = markAsked = scrubAsked = picAsked = false;
        abKey = 0;
      }
      audioPaused = paused;
      if (to >= 0) scrubTo = to;
      screenFill(C_BLACK);
      fresh = redraw = true;
      stepTo = -1;
      stepDir = 0;
    }

    const bool wantHud = hudWanted();
    // a new picture mode while paused: decode the frame on screen again
    const bool repaint = paused && !needFrame && picMode != shownPic;
    shownPic = picMode;
    const bool jumped = scrubTo >= 0;  // seek bar or A-B loop
    if (jumped) {
      seekDeltaMs = scrubTo - (int32_t)posMs;
      scrubTo = -1;
      stepTo = -1;
      stepDir = 0;
    } else if (paused && seekDeltaMs) {   // Left / Right: one frame
      const int dir = seekDeltaMs > 0 ? 1 : -1;
      seekDeltaMs = 0;
      if (!needFrame && (dir < 0 ? shown > 0 : !avi.totalFrames || shown + 1 < avi.totalFrames)) {
        stepDir = dir;
        stepFrom = shown;
        stepTo = (int32_t)shown + dir;
      }
    }
    if (stepTo >= 0 || seekDeltaMs || repaint || redraw) {
      int64_t target = (int64_t)posMs + seekDeltaMs;
      if (seekDeltaMs && durMs && target > (int64_t)durMs - 1000) target = (int64_t)durMs - 1000;
      seekDeltaMs = 0;
      if (target < 0) target = 0;
      stopPipeline();
      displayWaitIdle();
      uint32_t frame = (uint32_t)((target * 1000 + (repaint || jumped || redraw ? avi.usPerFrame - 1 : 0)) /
                                  avi.usPerFrame);
      if (stepTo >= 0) {
        frame = stepAt = stepTo;
        stepTo = -1;
      }
      if (!avi.seekFrame(frame)) {
        frame = stepDir ? shown : 0;
        stepDir = 0;
        if (!avi.seekFrame(frame)) { avi.seekFrame(0); frame = 0; }
      }
      avi.index = frame;
      posMs = (uint32_t)((uint64_t)frame * avi.usPerFrame / 1000);
      startPipeline(clock);
      needFrame = true;
      continue;
    }

    live.a = posMs;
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
    if (f.slot < 0) {
      readerActive = false;
      if (stepDir) {                   // nothing to show there: go back
        stepTo = stepFrom;
        stepDir = 0;
        continue;
      }
      if (loopB >= 0 && !paused) { scrubTo = loopA; continue; }   // B at the very end
      finished = true;
      break;
    }
    // stepping back landed on empty chunks and ran forward again: go further
    if (stepDir < 0 && f.index >= stepFrom && stepAt > 0) {
      xQueueSend(freeQ, &f.slot, 0);
      stepTo = stepAt - 1;
      continue;
    }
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
           millis() - waitStart < 500 + avi.usPerFrame / (10 * speedPct))
      vTaskDelay(1);
    posMs = (uint32_t)(due / 1000);
    live.a = posMs;
    s.hud = makeHud(name, posMs, durMs, wantHud, src);
    s.fresh = fresh;
    fresh = needFrame = false;
    shown = f.index;
    stepDir = 0;
    lastHud = s.hud;
    show(s);
  }

  if (finished && !stopRequested && !skipDelta && avi.hasAudio && !paused) {
    uint32_t t = millis();             // let the tail of the audio play
    while (!(xStreamBufferIsEmpty(audioSB) && audioStarved) && millis() - t < 300000U / speedPct) delay(5);
    delay(80);
  }
  stopPipeline();
  displayWaitIdle();
  audioSilence();                      // zeros into I2S before the file goes away
  avi.close();                         // the only close, after decoding ended
  aviMp3Free();
  PlayResult result = requested(finished);
  live.a = posMs;
  live.done = result == PLAY_DONE;                           // DONE clears it
  saveLive();
  return result;
}

static uint32_t be32(const uint8_t *p);

// --------------------------------------------------------------------- wav
// Offset of the first sample. WavFile has already validated the file.
static off_t wavDataStart(int fd) {
  uint8_t h[8];
  off_t at = 12;
  while (lseek(fd, at, SEEK_SET) >= 0 && ::read(fd, h, 8) == 8) {
    if (!memcmp(h, "data", 4)) return at + 8;
    uint32_t size = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
    const uint64_t next = (uint64_t)at + 8 + size + (size & 1);
    if (next > INT32_MAX) break;       // damaged size: would wrap and loop
    at = next;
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
  subLoad(path, true);

  nowPlaying(name, "");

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
  const uint64_t key = resumeKey(path, fileSizeOf(path));
  const ResumeEntry *saved = ringFind(key);
  const uint32_t startMs = saved ? saved->elapsedSec * 1000 : 0;
  live = {L_AV, key, startMs, durMs, false};
  jump(startMs);

  uint32_t posMs = startMs, emptyAt = 0;
  bool finished = false, fresh = true;
  Hud lastHud = {};

  while (!stopRequested && !skipDelta && !finished) {
    posMs = (uint32_t)((uint64_t)from * 1000 / bytesPerSec +
                       (uint64_t)audioConsumed * 1000 / info.rate);
    live.a = posMs;
    uint16_t k = pollInput();
    playerMouse(k, durMs);
    transportKeys(k, posMs, durMs);
    playbackKeys(k);
    if (usbLost(path)) stopRequested = true;
    if (stopRequested || skipDelta) break;
    if (menuAsked || markAsked) {
      audioPaused = true;
      displayWaitIdle();
      const int64_t to = markScreen(key, posMs, false, true);
      audioPaused = paused;
      if (to >= 0) scrubTo = to;
      nowPlaying(name, "");
      fresh = true;
    }
    if (scrubTo >= 0) {                // seek bar or A-B loop
      seekDeltaMs = scrubTo - (int32_t)posMs;
      scrubTo = -1;
    }
    if (seekDeltaMs) {
      int64_t target = (int64_t)posMs + seekDeltaMs;
      seekDeltaMs = 0;
      if (target > (int64_t)durMs - 1000) target = (int64_t)durMs - 1000;
      jump(target > 0 ? (uint32_t)target : 0);
      emptyAt = 0;
      continue;
    }

    Hud hud = makeHud(name, posMs, durMs, true, src);   // always visible for audio
    if (fresh || !sameHud(hud, lastHud)) {
      Shot s = {};
      s.fb = -1;
      s.hud = hud;
      s.fresh = fresh;
      fresh = false;
      show(s);
      lastHud = hud;
    }

    vizDraw();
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
        else if (millis() - emptyAt > 80) {
          if (loopB >= 0) scrubTo = loopA;     // B at the very end
          else finished = true;
          emptyAt = 0;
        }
      }
      delay(5);
    }
  }
  audioStop();
  displayWaitIdle();
  audioSilence();
  ::close(fd);
  PlayResult result = requested(finished);
  live.a = posMs;
  live.done = result == PLAY_DONE;
  saveLive();
  return result;
}

// --------------------------------------------------------------------- mp3
// Appends one code point as UTF-8.
static void utf8Put(std::string &out, uint32_t cp) {
  if (cp < 0x80) out += (char)cp;
  else {
    if (cp < 0x800) out += (char)(0xC0 | (cp >> 6));
    else {
      if (cp < 0x10000) out += (char)(0xE0 | (cp >> 12));
      else { out += (char)(0xF0 | (cp >> 18)); out += (char)(0x80 | ((cp >> 12) & 63)); }
      out += (char)(0x80 | ((cp >> 6) & 63));
    }
    out += (char)(0x80 | (cp & 63));
  }
}

// ID3 text to UTF-8. enc: 0 Latin-1, 1 UTF-16 with BOM, 2 UTF-16BE, 3 UTF-8.
static std::string id3Text(const uint8_t *p, size_t n, int enc) {
  std::string out;
  if (enc == 1 || enc == 2) {
    bool big = enc == 2;
    size_t i = 0;
    if (n >= 2 && ((p[0] == 0xFF && p[1] == 0xFE) || (p[0] == 0xFE && p[1] == 0xFF))) {
      big = p[0] == 0xFE;
      i = 2;
    }
    for (; i + 1 < n; i += 2) {
      uint32_t c = big ? (p[i] << 8) | p[i + 1] : p[i] | (p[i + 1] << 8);
      if (!c) break;
      if (c >= 0xD800 && c < 0xDC00 && i + 3 < n) {
        const uint32_t lo = big ? (p[i + 2] << 8) | p[i + 3] : p[i + 2] | (p[i + 3] << 8);
        c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00);
        i += 2;
      }
      utf8Put(out, c);
    }
  } else {
    for (size_t i = 0; i < n && p[i]; i++) {
      if (enc == 3) out += (char)p[i];
      else utf8Put(out, p[i]);
    }
  }
  while (!out.empty() && (uint8_t)out.back() <= ' ') out.pop_back();
  return out;
}

static bool readAt(int fd, uint32_t pos, void *dst, size_t n) {
  return lseek(fd, pos, SEEK_SET) >= 0 && ::read(fd, dst, n) == (ssize_t)n;
}

// Narrows [start, end) to the audio and picks up title / artist.
static void mp3Tags(int fd, uint32_t &start, uint32_t &end, std::string &title,
                    std::string &artist) {
  uint8_t h[10];
  for (int tags = 0; tags < 4 && start + 10 < end; tags++) {      // leading ID3v2
    if (!readAt(fd, start, h, 10) || memcmp(h, "ID3", 3)) break;
    const uint32_t size = ((h[6] & 127) << 21) | ((h[7] & 127) << 14) |
                          ((h[8] & 127) << 7) | (h[9] & 127);
    const int ver = h[3], flags = h[5];
    const uint32_t stop = min((uint64_t)start + 10 + size, (uint64_t)end);
    uint32_t at = start + 10;
    if (ver >= 3 && (flags & 0x40) && readAt(fd, at, h, 4))      // extended header
      at += ver == 4 ? ((h[0] & 127) << 21) | ((h[1] & 127) << 14) | ((h[2] & 127) << 7) | (h[3] & 127)
                     : be32(h) + 4;
    const uint32_t hl = ver == 2 ? 6 : 10;
    for (int frames = 0; ver >= 2 && ver <= 4 && frames < 200 && at + hl <= stop; frames++) {
      if (!readAt(fd, at, h, hl) || !h[0]) break;
      uint32_t n = ver == 2 ? (h[3] << 16) | (h[4] << 8) | h[5]
                 : ver == 3 ? be32(h + 4)
                 : ((h[4] & 127) << 21) | ((h[5] & 127) << 14) | ((h[6] & 127) << 7) | (h[7] & 127);
      if (!n || n > stop - at - hl) break;
      std::string *to = nullptr;
      if (!memcmp(h, ver == 2 ? "TT2" : "TIT2", ver == 2 ? 3 : 4)) to = &title;
      if (!memcmp(h, ver == 2 ? "TP1" : "TPE1", ver == 2 ? 3 : 4)) to = &artist;
      if (to) {
        uint8_t text[256];
        const uint32_t take = min(n, (uint32_t)sizeof(text));
        if (take > 1 && readAt(fd, at + hl, text, take)) *to = id3Text(text + 1, take - 1, text[0]);
      }
      at += hl + n;
    }
    start = min((uint64_t)start + 10 + size + ((flags & 0x10) ? 10 : 0), (uint64_t)end);
  }
  uint8_t v1[128];                                               // trailing ID3v1
  if (end - start >= 128 && readAt(fd, end - 128, v1, 128) && !memcmp(v1, "TAG", 3)) {
    if (title.empty()) title = id3Text(v1 + 3, 30, 0);
    if (artist.empty()) artist = id3Text(v1 + 33, 30, 0);
    end -= 128;
  }
}

// Finds the picture in a leading ID3v2 tag (APIC, or PIC in v2.2).
static bool id3Art(int fd, uint32_t len, uint32_t &at, uint32_t &size) {
  uint8_t h[10];
  if (len < 20 || !readAt(fd, 0, h, 10) || memcmp(h, "ID3", 3)) return false;
  const int ver = h[3], flags = h[5];
  if (ver < 2 || ver > 4 || (flags & 0x80)) return false;      // unsynchronised: skip
  const uint32_t tag = ((h[6] & 127) << 21) | ((h[7] & 127) << 14) | ((h[8] & 127) << 7) | (h[9] & 127);
  const uint32_t stop = min(tag + 10, len);
  uint32_t p = 10;
  if (ver >= 3 && (flags & 0x40) && readAt(fd, p, h, 4))
    p += ver == 4 ? ((h[0] & 127) << 21) | ((h[1] & 127) << 14) | ((h[2] & 127) << 7) | (h[3] & 127)
                  : be32(h) + 4;
  const uint32_t hl = ver == 2 ? 6 : 10;
  for (int frames = 0; frames < 200 && p < stop && stop - p >= hl; frames++) {
    if (!readAt(fd, p, h, hl) || !h[0]) break;
    const uint32_t n = ver == 2 ? (h[3] << 16) | (h[4] << 8) | h[5]
                     : ver == 3 ? be32(h + 4)
                     : ((h[4] & 127) << 21) | ((h[5] & 127) << 14) | ((h[6] & 127) << 7) | (h[7] & 127);
    if (!n || n > stop - p - hl) break;
    if (!memcmp(h, ver == 2 ? "PIC" : "APIC", ver == 2 ? 3 : 4)) {
      uint8_t b[300];
      const uint32_t take = min(n, (uint32_t)sizeof(b));
      if (!readAt(fd, p + hl, b, take)) return false;
      uint32_t i = 1;                                  // after the text encoding
      if (ver == 2) i += 3;                            // "JPG" / "PNG"
      else { while (i < take && b[i]) i++; i++; }      // MIME type
      i++;                                             // picture type
      if (b[0] == 1 || b[0] == 2) {                    // UTF-16 description
        while (i + 1 < take && (b[i] || b[i + 1])) i += 2;
        i += 2;
      } else {
        while (i < take && b[i]) i++;
        i++;
      }
      if (i >= take) return false;
      at = p + hl + i;
      size = n - i;
      return true;
    }
    p += hl + n;
  }
  return false;
}

static PlayResult playMp3(const std::string &path, const char *name) {
  const int fd = ::open(path.c_str(), O_RDONLY);
  const off_t sz = fd >= 0 ? lseek(fd, 0, SEEK_END) : -1;
  uint32_t start = 0, end = sz > 0 ? (uint32_t)sz : 0;
  std::string title, artist;
  if (end) mp3Tags(fd, start, end, title, artist);

  // first frame: a header that is followed by another one like it
  Mp3Info first = {}, next = {};
  uint32_t at = 0;
  bool found = false;
  for (uint32_t base = start; !found && base + 4 < end && base - start < 128 * 1024;) {
    const size_t n = min((uint32_t)IO_BUF_SZ, end - base);
    if (!readAt(fd, base, ioBuf, n)) break;
    for (size_t i = 0; i + 4 <= n; i++) {
      if (!mp3Header(ioBuf + i, first)) continue;
      uint8_t h[4];
      const uint32_t follow = base + i + first.bytes;
      if (follow + 4 <= end && (!readAt(fd, follow, h, 4) || !mp3Header(h, next) ||
                                next.rate != first.rate)) {
        continue;
      }
      at = base + i;
      found = true;
      break;
    }
    if (n < IO_BUF_SZ) break;
    base += n - 3;
  }

  Mp3Dec *dec = found ? mp3Alloc() : nullptr;
  if (!dec) {
    if (fd >= 0) ::close(fd);
    message("Unsupported MP3", found ? "Out of memory" : "No Layer III audio");
    return PLAY_BAD;
  }
  mp3Init(dec);

  // Xing / Info / VBRI: exact length and a seek table, and no audio of its own
  uint32_t audio = at, frames = 0, tagBytes = 0;
  uint8_t toc[100];
  bool hasToc = false;
  if (first.bytes <= IO_BUF_SZ && at + first.bytes <= end && readAt(fd, at, ioBuf, first.bytes)) {
    const int x = 4 + (first.crc ? 2 : 0) +
                  (first.lsf ? (first.channels == 1 ? 9 : 17) : (first.channels == 1 ? 17 : 32));
    if (x + 120 <= first.bytes && (!memcmp(ioBuf + x, "Xing", 4) || !memcmp(ioBuf + x, "Info", 4))) {
      const uint32_t flags = be32(ioBuf + x + 4);
      int q = x + 8;
      if (flags & 1) { frames = be32(ioBuf + q); q += 4; }
      if (flags & 2) { tagBytes = be32(ioBuf + q); q += 4; }
      if (flags & 4) { memcpy(toc, ioBuf + q, 100); hasToc = true; }
      audio = at + first.bytes;
    } else if (first.bytes >= 54 && !memcmp(ioBuf + 36, "VBRI", 4)) {
      frames = be32(ioBuf + 50);
      audio = at + first.bytes;
    }
  }
  if (!tagBytes || tagBytes > end - at) tagBytes = end - at;
  uint32_t kbps = first.kbps;
  if (!frames) {                       // no header: average the first frames
    const size_t n = min((uint32_t)IO_BUF_SZ, end - audio);
    uint32_t sum = 0, count = 0;
    Mp3Info m;
    if (readAt(fd, audio, ioBuf, n))
      for (size_t i = 0; i + 4 <= n && mp3Header(ioBuf + i, m); i += m.bytes) { sum += m.kbps; count++; }
    if (count) kbps = sum / count;
    hasToc = false;
  }
  uint32_t durMs = frames ? (uint32_t)((uint64_t)frames * first.samples * 1000 / first.rate)
                          : (uint32_t)((uint64_t)(end - audio) * 8 / kbps);
  if (!durMs) durMs = 1;

  const std::string shown = title.empty() ? std::string(name)
                            : artist.empty() ? title : artist + " - " + title;
  const char *src = sourceOf(path);
  startRequests();
  subLoad(path, true);
  const std::string heading = title.empty() ? std::string(name) : title;
  nowPlaying(heading, artist);

  uint32_t offset = audio, from = 0;   // next byte to read, position of the last jump
  size_t have = 0, used = 0, pcmLen = 0, pcmSent = 0;
  int preroll = 0;
  bool drained = false;
  auto jump = [&](uint32_t ms) {
    audioStop();
    audioPrepare(first.rate, first.channels);
    mp3Reset(dec);
    if (ms >= durMs) ms = durMs - 1;
    from = ms;
    offset = audio;
    if (ms && hasToc) {
      const float pc = ms * 100.0f / durMs;
      const int i = min(99, (int)pc);
      const float a = toc[i], b = i < 99 ? toc[i + 1] : 256;
      offset = at + (uint32_t)((a + (b - a) * (pc - i)) / 256.0f * tagBytes);
    } else if (ms) {
      offset = audio + (uint32_t)((uint64_t)(end - audio) * ms / durMs);
    }
    offset = max(audio, min(offset, end));
    have = used = pcmLen = pcmSent = 0;
    preroll = ms ? 2 : 0;              // frames that only refill the reservoir
    drained = false;
    audioRun = true;
  };
  const uint64_t key = resumeKey(path, fileSizeOf(path));
  const ResumeEntry *saved = ringFind(key);
  const uint32_t startMs = saved ? min(saved->elapsedSec * 1000, durMs - 1) : 0;
  live = {L_AV, key, startMs, durMs, false};
  jump(startMs);

  uint32_t posMs = startMs, emptyAt = 0;
  bool finished = false, fresh = true, overlay = true;
  Hud lastHud = {};

  while (!stopRequested && !skipDelta && !finished) {
    posMs = from + (uint32_t)((uint64_t)audioConsumed * 1000 / first.rate);
    live.a = posMs;
    live.b = posMs > durMs ? posMs + 6000 : durMs;   // estimated length too short
    uint16_t k = pollInput();
    if (k & PAD_L3) { overlay = !overlay; k &= ~PAD_L3; }
    playerMouse(k, durMs);
    transportKeys(k, posMs, durMs);
    playbackKeys(k);
    if (usbLost(path)) stopRequested = true;
    if (stopRequested || skipDelta) break;
    if (menuAsked || markAsked) {
      audioPaused = true;
      displayWaitIdle();
      const int64_t to = markScreen(key, posMs, false, true);
      audioPaused = paused;
      if (to >= 0) scrubTo = to;
      nowPlaying(heading, artist);
      fresh = true;
    }
    if (scrubTo >= 0) {                // seek bar or A-B loop
      seekDeltaMs = scrubTo - (int32_t)posMs;
      scrubTo = -1;
    }
    if (seekDeltaMs) {
      int64_t target = (int64_t)posMs + seekDeltaMs;
      seekDeltaMs = 0;
      if (target > (int64_t)durMs - 1000) target = (int64_t)durMs - 1000;
      jump(target > 0 ? (uint32_t)target : 0);
      emptyAt = 0;
      continue;
    }

    Hud hud = makeHud(shown.c_str(), posMs, durMs, overlay, src);
    if (fresh || !sameHud(hud, lastHud)) {
      Shot s = {};
      s.fb = -1;
      s.hud = hud;
      s.fresh = fresh;
      fresh = false;
      show(s);
      lastHud = hud;
    }

    vizDraw();
    if (pcmSent < pcmLen) {
      pcmSent += xStreamBufferSend(audioSB, (const uint8_t *)dec->pcm + pcmSent,
                                   pcmLen - pcmSent, pdMS_TO_TICKS(10));
      continue;
    }
    if (!drained) {
      if (have - used < 4096 && offset < end) {      // refill the 32 KB window
        memmove(ioBuf, ioBuf + used, have - used);
        have -= used;
        used = 0;
        const size_t want = min((uint32_t)(IO_BUF_SZ - have), end - offset);
        ssize_t r = -1;
        if (lseek(fd, offset, SEEK_SET) >= 0) r = ::read(fd, ioBuf + have, want);
        if (r <= 0) offset = end;
        else { have += r; offset += r; }
      }
      Mp3Info m;
      int skipped = 0;                 // resync over junk, a bit at a time
      while (used + 4 <= have && skipped < 4096 &&
             !(mp3Header(ioBuf + used, m) && m.rate == first.rate && m.channels == first.channels)) {
        used++;
        skipped++;
      }
      if (skipped >= 4096) continue;
      if (used + 4 > have || used + m.bytes > have) {
        if (offset >= end) drained = true;
        continue;
      }
      mp3Decode(dec, ioBuf + used, m);
      used += m.bytes;
      if (preroll) preroll--;
      else {
        pcmLen = (size_t)m.samples * m.channels * 2;
        pcmSent = 0;
      }
    } else {
      if (!paused && xStreamBufferIsEmpty(audioSB) && audioStarved) {
        if (!emptyAt) emptyAt = millis() | 1;
        else if (millis() - emptyAt > 80) {
          if (loopB >= 0) scrubTo = loopA;     // B at the very end
          else finished = true;
          emptyAt = 0;
        }
      }
      delay(5);
    }
  }
  audioStop();
  displayWaitIdle();
  audioSilence();
  ::close(fd);
  heap_caps_free(dec);
  PlayResult result = requested(finished);
  live.a = posMs;
  live.done = result == PLAY_DONE;
  saveLive();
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

// Reads from a picture source. File data passes through the DMA-capable ioBuf,
// so PSRAM targets work on SD and USB.
static bool srcRead(ByteSrc &s, uint8_t *dst, size_t n) {
  if (s.pos > s.len || n > s.len - s.pos) return false;
  if (s.mem) {
    memcpy(dst, s.mem + s.pos, n);
    s.pos += n;
    return true;
  }
  if (lseek(s.fd, s.base + s.pos, SEEK_SET) < 0) return false;
  while (n) {
    size_t c = n < IO_BUF_SZ ? n : IO_BUF_SZ;
    ssize_t r = ::read(s.fd, ioBuf, c);
    if (r <= 0) return false;
    if (dst != ioBuf) memcpy(dst, ioBuf, r);
    dst += r;
    s.pos += r;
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

// ---------------------------------------------------------- decode context
// The decoders write imgBuf / imgW / picInfo / ioBuf. They run either on the
// loop task or, for the next comic page, on a prefetch task - never both: every
// foreground decode first joins or drops the prefetch.
static volatile bool decodeBackground;   // the prefetch task owns the decoders
static volatile bool aheadCancel;
static bool jxReduced;                   // PSRAM forced a smaller JPEG scale
static uint16_t keptKeys;                // presses seen while decoding
static bool decodeYields = false;        // thumbnails: any press interrupts

static bool decodeCancelled() {
  if (decodeBackground) return aheadCancel;      // no input on that task
  const uint16_t k = pollInput();
  keptKeys |= k;
  if (decodeYields) return k || mLeft || mWheel;
  return k & (PAD_CIRCLE | PAD_SQUARE);
}

// Hands the decoded picture over; imgBuf is free for the next decode.
static Pic picTake() {
  const Pic p = {imgBuf, imgW, imgH, imgFullW, imgFullH};
  imgBuf = nullptr;
  return p;
}
static Pic shown;                        // what the zoom viewer draws

// ------------------------------------------------------- picture header probe
static PicInfo picInfo;              // the picture being opened

static uint32_t be16(const uint8_t *p) { return (p[0] << 8) | p[1]; }
static uint32_t be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | (p[2] << 8) | p[3];
}

static bool srcAt(ByteSrc &s, uint32_t pos, uint8_t *dst, size_t n) {
  s.pos = pos;
  return srcRead(s, dst, n);
}

// Magic bytes first, so a PNG that is named .jpg still opens.
static void picProbe(ByteSrc &src, PicInfo &p) {
  p = {};
  p.adobe = -1;
  p.bytes = src.len;
  uint8_t h[32] = {};
  const size_t n = min((size_t)src.len, sizeof(h));
  if (n < 4 || !srcAt(src, 0, h, n)) return;
  if (h[0] == 0xFF && h[1] == 0xD8) {
    p.type = PT_JPEG;
    uint32_t at = 2;
    for (int guard = 0; guard < 1000; guard++) {
      uint8_t m[4];
      if (!srcAt(src, at, m, 2) || m[0] != 0xFF) break;
      if (m[1] == 0xFF) { at++; continue; }              // fill byte
      if (m[1] == 0x01 || (m[1] >= 0xD0 && m[1] <= 0xD8)) { at += 2; continue; }
      if (m[1] == 0xD9 || !srcAt(src, at + 2, m + 2, 2)) break;
      const uint32_t len = be16(m + 2);
      if (len < 2) break;
      if (m[1] >= 0xC0 && m[1] <= 0xCF && m[1] != 0xC4 && m[1] != 0xC8 && m[1] != 0xCC) {
        uint8_t f[18] = {};
        const size_t want = min((uint32_t)sizeof(f), len - 2);
        if (want < 6 || !srcAt(src, at + 4, f, want)) break;
        p.sof = m[1];
        p.prec = f[0];
        p.h = be16(f + 1);
        p.w = be16(f + 3);
        p.comps = f[5];
        p.rgbIds = p.comps == 3 && want >= 15 && f[6] == 'R' && f[9] == 'G' && f[12] == 'B';
        break;
      }
      if (m[1] == 0xEE && len >= 14) {
        uint8_t a[12];
        if (srcAt(src, at + 4, a, 12) && !memcmp(a, "Adobe", 5)) p.adobe = a[11];
      }
      if (m[1] == 0xDA) break;
      at += 2 + len;
    }
  } else if (n >= 29 && !memcmp(h, "\x89PNG\r\n\x1a\n", 8)) {
    p.type = PT_PNG;
    p.w = be32(h + 16);
    p.h = be32(h + 20);
    p.prec = h[24];
    p.comps = h[25];                                     // PNG colour type
    p.interlace = h[28];
  } else if (h[0] == 'B' && h[1] == 'M') {
    p.type = PT_BMP;
    if (n >= 26) {
      p.w = rd32(h + 18);
      const int32_t tall = (int32_t)rd32(h + 22);
      p.h = tall < 0 ? (uint32_t)0 - (uint32_t)tall : (uint32_t)tall;
    }
  } else if (n >= 10 && !memcmp(h, "GIF8", 4)) {
    p.type = PT_GIF;
    p.w = rd16(h + 6);
    p.h = rd16(h + 8);
  } else if (n >= 20 && !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WEBP", 4)) {
    p.type = PT_WEBP;
    if (!memcmp(h + 12, "VP8X", 4)) {
      p.w = (rd32(h + 24) & 0xFFFFFF) + 1;
      p.h = (rd32(h + 26) >> 8) + 1;
    } else if (!memcmp(h + 12, "VP8 ", 4)) {
      p.w = rd16(h + 26) & 0x3FFF;
      p.h = rd16(h + 28) & 0x3FFF;
    } else if (!memcmp(h + 12, "VP8L", 4)) {
      const uint32_t v = rd32(h + 21);
      p.w = (v & 0x3FFF) + 1;
      p.h = ((v >> 14) & 0x3FFF) + 1;
    }
  }
}

// Short name of the format, for the error screen.
static void picKind(const PicInfo &p, char *out, size_t cap) {
  const char *s = "Unknown file type";
  if (p.type == PT_JPEG) {
    if (!p.sof) s = "JPEG, no frame header";
    else if (p.comps == 4) s = "CMYK 4-ch JPEG";
    else if (p.sof >= 0xC9) { snprintf(out, cap, "Arithmetic JPEG (SOF%d)", p.sof - 0xC0); return; }
    else if (p.sof >= 0xC5) { snprintf(out, cap, "Hierarchical JPEG (SOF%d)", p.sof - 0xC0); return; }
    else if (p.sof == 0xC3) s = "Lossless JPEG (SOF3)";
    else if (p.prec != 8) s = "12-bit JPEG";
    else if (p.sof == 0xC2) s = "Progressive JPEG (SOF2)";
    else if (p.comps == 1) s = "Grayscale JPEG";
    else s = p.sof == 0xC1 ? "Extended JPEG (SOF1)" : "Baseline JPEG (SOF0)";
  } else if (p.type == PT_PNG) {
    s = p.interlace ? "PNG (interlaced)" : "PNG image";
  } else if (p.type == PT_BMP) s = "BMP image";
  else if (p.type == PT_GIF) s = "GIF image";
  else if (p.type == PT_WEBP) s = "WebP image";
  snprintf(out, cap, "%s", s);
}

// ------------------------------------------------------- full JPEG decoder
// For everything the ROM decoder refuses: progressive, grey, CMYK / YCCK,
// odd sampling, several scans. A large progressive picture does not fit its
// coefficients in PSRAM, so only the ones needed for the output scale are
// kept, and if need be the file is read once per horizontal band.
static const uint8_t JX_ZIG[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};

static int jxByte(JxDec &j) {
  if (j.at == j.have) {
    const size_t r = min((size_t)IO_BUF_SZ, (size_t)(j.src->len - j.src->pos));
    if (!r || !srcRead(*j.src, ioBuf, r)) return -1;
    j.have = r;
    j.at = 0;
  }
  return ioBuf[j.at++];
}

static int jxWord(JxDec &j) {
  const int a = jxByte(j), b = jxByte(j);
  return a < 0 || b < 0 ? -1 : (a << 8) | b;
}

// Entropy bytes, most significant bit first. A marker ends the data: zeros
// are fed from then on.
static void jxFill(JxDec &j) {
  while (j.nbits <= 24) {
    int b = 0;
    if (!j.marker) {
      b = jxByte(j);
      if (b < 0) {
        j.eof = true;
        j.marker = 0xD9;
        b = 0;
      } else if (b == 0xFF) {
        int c = jxByte(j);
        while (c == 0xFF) c = jxByte(j);
        if (c != 0) {
          j.marker = c < 0 ? 0xD9 : c;
          b = 0;
        } else {
          b = 0xFF;
        }
      }
    }
    j.bits |= (uint32_t)b << (24 - j.nbits);
    j.nbits += 8;
  }
}

static inline void jxDrop(JxDec &j, int n) {
  j.bits <<= n;
  j.nbits -= n;
}

static inline int jxGet(JxDec &j, int n) {           // n <= 16
  if (!n) return 0;
  if (j.nbits < n) jxFill(j);
  const int v = j.bits >> (32 - n);
  jxDrop(j, n);
  return v;
}

static inline int jxExtend(JxDec &j, int s) {
  const int v = jxGet(j, s);
  return s && v < (1 << (s - 1)) ? v - (1 << s) + 1 : v;
}

static int jxSym(JxDec &j, const JxHuff &h) {
  if (j.nbits < 16) jxFill(j);
  const uint16_t f = h.fast[j.bits >> 23];
  if (f) {
    jxDrop(j, f >> 8);
    return f & 255;
  }
  for (int len = 10; len <= 16; len++) {
    const int32_t code = j.bits >> (32 - len);
    if (code < h.maxcode[len]) {
      jxDrop(j, len);
      return h.val[(code + h.delta[len]) & 255];
    }
  }
  j.bad = true;
  return 0;
}

static bool jxTables(JxDec &j, int len) {             // DHT
  while (len >= 17) {
    const int id = jxByte(j);
    if (id < 0 || (id >> 4) > 1 || (id & 15) > 3) return false;
    JxHuff &h = j.huff[id >> 4][id & 15];
    uint8_t count[17];
    int total = 0;
    for (int i = 1; i <= 16; i++) {
      const int c = jxByte(j);
      if (c < 0) return false;
      count[i] = c;
      total += c;
    }
    len -= 17;
    if (total > 256 || total > len) return false;
    for (int i = 0; i < total; i++) h.val[i] = jxByte(j);
    len -= total;
    memset(h.fast, 0, sizeof(h.fast));
    int32_t code = 0, k = 0;
    for (int l = 1; l <= 16; l++) {
      h.delta[l] = k - code;
      if (code + count[l] > (1 << l)) return false;
      for (int i = 0; i < count[l]; i++, code++, k++)
        if (l <= 9)
          for (int x = 0; x < (1 << (9 - l)); x++) h.fast[(code << (9 - l)) + x] = (l << 8) | h.val[k];
      h.maxcode[l] = code;
      code <<= 1;
    }
    h.ok = true;
  }
  return len == 0;
}

// One 8x8 block of a scan. `co` is null outside the band being kept.
static void jxBlock(JxDec &j, JxComp &c, int16_t *co, uint64_t *nz, int ss, int se, int ah,
                    int al) {
  if (!j.progressive) {                              // DC and AC together
    const int t = jxSym(j, j.huff[0][c.td]) & 15;
    c.pred += jxExtend(j, t);
    if (co) co[0] = c.pred;
    for (int k = 1; k < 64;) {
      const int rs = jxSym(j, j.huff[1][c.ta]), s = rs & 15, r = rs >> 4;
      if (!s) {
        if (r != 15) break;
        k += 16;
        continue;
      }
      k += r;
      if (k > 63) { j.bad = true; break; }
      const int v = jxExtend(j, s);
      if (co && j.keep[k] >= 0) co[j.keep[k]] = v;
      k++;
    }
    return;
  }
  if (ss == 0) {                                     // DC scans
    if (!ah) {
      const int t = jxSym(j, j.huff[0][c.td]) & 15;
      c.pred += jxExtend(j, t);
      if (co) co[0] = c.pred * (1 << al);
    } else if (jxGet(j, 1) && co) {
      co[0] += 1 << al;
    }
    return;
  }
  const int bit = 1 << al;
  if (!ah) {                                         // AC, first pass
    if (j.eobrun) { j.eobrun--; return; }
    for (int k = ss; k <= se;) {
      const int rs = jxSym(j, j.huff[1][c.ta]), s = rs & 15, r = rs >> 4;
      if (!s) {
        if (r < 15) {
          j.eobrun = (1 << r) - 1;
          if (r) j.eobrun += jxGet(j, r);
          return;
        }
        k += 16;
        continue;
      }
      k += r;
      if (k > 63) { j.bad = true; return; }
      const int v = jxExtend(j, s) * bit;
      if (co && j.keep[k] >= 0) co[j.keep[k]] = v;
      *nz |= 1ULL << k;
      k++;
    }
    return;
  }
  // AC refinement
  auto refine = [&](int k) {
    if (jxGet(j, 1) && co && j.keep[k] >= 0) {
      int16_t &v = co[j.keep[k]];
      v += v > 0 ? bit : -bit;
    }
  };
  int k = ss;
  if (!j.eobrun) {
    while (k <= se) {
      const int rs = jxSym(j, j.huff[1][c.ta]);
      int s = rs & 15, r = rs >> 4, v = 0;
      if (!s) {
        if (r < 15) {
          j.eobrun = 1 << r;
          if (r) j.eobrun += jxGet(j, r);
          break;
        }
      } else {
        v = jxGet(j, 1) ? bit : -bit;
      }
      for (; k <= se; k++) {
        if (*nz & (1ULL << k)) { refine(k); continue; }
        if (r) { r--; continue; }
        if (v) {
          if (co && j.keep[k] >= 0) co[j.keep[k]] = v;
          *nz |= 1ULL << k;
        }
        k++;
        break;
      }
      if (j.bad) return;
    }
  }
  if (j.eobrun) {
    for (; k <= se; k++)
      if (*nz & (1ULL << k)) refine(k);
    j.eobrun--;
  }
}

static void jxAlive(JxDec &j) {
  if (millis() - j.polled > 50) {
    j.polled = millis();
    if (decodeCancelled()) j.cancel = true;
    vTaskDelay(1);
  }
}

// Skips entropy data up to the next real marker and returns it.
static int jxNextMarker(JxDec &j) {
  int m = j.marker;
  j.marker = 0;
  j.bits = 0;
  j.nbits = 0;
  while (!m || (m >= 0xD0 && m <= 0xD7)) {
    int b = jxByte(j);
    if (b < 0) return 0xD9;
    if (b != 0xFF) { m = 0; continue; }
    do b = jxByte(j); while (b == 0xFF);
    m = b < 0 ? 0xD9 : b;
  }
  return m;
}

static bool jxScan(JxDec &j) {                        // SOS
  const int len = jxWord(j), ns = jxByte(j);
  if (ns < 1 || ns > j.ncomp || len != 6 + 2 * ns) return false;
  JxComp *sc[4];
  for (int i = 0; i < ns; i++) {
    const int id = jxByte(j), t = jxByte(j);
    sc[i] = nullptr;
    for (int c = 0; c < j.ncomp; c++)
      if (j.comp[c].id == id) sc[i] = &j.comp[c];
    if (!sc[i] || t < 0 || (t >> 4) > 3 || (t & 15) > 3) return false;
    sc[i]->td = t >> 4;
    sc[i]->ta = t & 15;
  }
  const int ss = jxByte(j), se = jxByte(j), a = jxByte(j);
  const int ah = a >> 4, al = a & 15;
  if (a < 0) return false;
  if (j.progressive) {
    if (se > 63 || ss > se || al > 13 || (ss == 0 && se != 0) || (ss && ns != 1)) return false;
  }
  for (int i = 0; i < ns; i++) {
    const bool needDc = !j.progressive || (ss == 0 && !ah), needAc = !j.progressive || ss > 0;
    if ((needDc && !j.huff[0][sc[i]->td].ok) || (needAc && !j.huff[1][sc[i]->ta].ok)) return false;
  }
  j.bits = 0;
  j.nbits = 0;
  j.marker = 0;
  j.eobrun = 0;
  for (int c = 0; c < j.ncomp; c++) j.comp[c].pred = 0;
  if (j.progressive && ss && j.N == 1) return true;  // 1/8 scale uses DC only

  const uint32_t across = ns == 1 ? sc[0]->sw : j.mcux, down = ns == 1 ? sc[0]->sh : j.mcuy;
  const int per = j.N * j.N;
  uint32_t left = j.restart;
  uint64_t none = 0;
  for (uint32_t my = 0; my < down; my++) {
    for (uint32_t mx = 0; mx < across; mx++) {
      if (j.restart && !left) {                      // RSTn
        while (!j.marker) {
          const int b = jxByte(j);
          if (b < 0) return true;
          if (b != 0xFF) continue;
          int c = jxByte(j);
          while (c == 0xFF) c = jxByte(j);
          if (c) j.marker = c < 0 ? 0xD9 : c;
        }
        if (j.marker < 0xD0 || j.marker > 0xD7) return true;
        j.marker = 0;
        j.bits = 0;
        j.nbits = 0;
        j.eobrun = 0;
        for (int c = 0; c < j.ncomp; c++) j.comp[c].pred = 0;
        left = j.restart;
      }
      for (int i = 0; i < ns; i++) {
        JxComp &c = *sc[i];
        const int bh = ns == 1 ? 1 : c.h, bv = ns == 1 ? 1 : c.v;
        for (int y = 0; y < bv; y++)
          for (int x = 0; x < bh; x++) {
            const uint32_t bx = ns == 1 ? mx : mx * c.h + x, by = ns == 1 ? my : my * c.v + y;
            int16_t *co = nullptr;
            if (by >= j.row0 * c.v && by < j.row1 * c.v)
              co = c.coef + (size_t)((by - j.row0 * c.v) * c.bw + bx) * per;
            jxBlock(j, c, co, c.nz ? c.nz + (size_t)by * c.bw + bx : &none, ss, se, ah, al);
          }
      }
      if (j.restart) left--;
      if (j.bad) return false;
    }
    jxAlive(j);
    if (j.cancel) return false;
    if (j.eof) break;
  }
  return true;
}

// Reads the markers up to the frame header. Fills size and components.
static bool jxFrame(JxDec &j) {
  j.src->pos = 0;
  j.have = j.at = 0;
  j.restart = 0;
  j.eof = j.bad = false;
  j.marker = 0;
  j.adobe = -1;
  for (int t = 0; t < 2; t++)
    for (int i = 0; i < 4; i++) j.huff[t][i].ok = false;
  return jxWord(j) == 0xFFD8;
}

// Handles one table or frame marker. Returns false if it is not usable.
static bool jxSegment(JxDec &j, int m) {
  if (m == 0x01 || (m >= 0xD0 && m <= 0xD7)) return true;
  int len = jxWord(j) - 2;
  if (len < 0) return false;
  if (m == 0xC4) return jxTables(j, len);
  if (m == 0xDB) {
    while (len > 64) {
      const int id = jxByte(j);
      if (id < 0 || (id & 15) > 3 || (id >> 4) > 1) return false;
      for (int k = 0; k < 64; k++) j.q[id & 15][JX_ZIG[k]] = (id >> 4) ? jxWord(j) : jxByte(j);
      len -= (id >> 4) ? 129 : 65;
    }
    return len == 0;
  }
  if (m == 0xDD && len == 2) {
    j.restart = jxWord(j);
    return true;
  }
  if (m >= 0xC0 && m <= 0xC2) {
    if (jxByte(j) != 8) return false;
    j.h = jxWord(j);
    j.w = jxWord(j);
    j.ncomp = jxByte(j);
    j.progressive = m == 0xC2;
    if (!j.w || !j.h || !(j.ncomp == 1 || j.ncomp == 3 || j.ncomp == 4) || len != 6 + 3 * j.ncomp)
      return false;
    j.hmax = j.vmax = 1;
    for (int i = 0; i < j.ncomp; i++) {
      JxComp &c = j.comp[i];
      c.id = jxByte(j);
      const int s = jxByte(j);
      c.tq = jxByte(j) & 3;
      c.h = s >> 4;
      c.v = s & 15;
      if (j.ncomp == 1) c.h = c.v = 1;               // sampling is meaningless alone
      if (s < 0 || c.h < 1 || c.h > 4 || c.v < 1 || c.v > 4) return false;
      j.hmax = max(j.hmax, (int)c.h);
      j.vmax = max(j.vmax, (int)c.v);
    }
    j.mcux = (j.w + 8 * j.hmax - 1) / (8 * j.hmax);
    j.mcuy = (j.h + 8 * j.vmax - 1) / (8 * j.vmax);
    for (int i = 0; i < j.ncomp; i++) {
      JxComp &c = j.comp[i];
      c.bw = j.mcux * c.h;
      c.bh = j.mcuy * c.v;
      c.sw = (((j.w * c.h + j.hmax - 1) / j.hmax) + 7) / 8;
      c.sh = (((j.h * c.v + j.vmax - 1) / j.vmax) + 7) / 8;
    }
    return true;
  }
  if (m == 0xEE && len >= 12) {
    uint8_t a[12];
    for (uint8_t &b : a) b = jxByte(j);
    if (!memcmp(a, "Adobe", 5)) j.adobe = a[11];
    len -= 12;
  }
  while (len--)
    if (jxByte(j) < 0) return false;
  return true;
}

static void jxIdct(const JxDec &j, const int16_t *co, const uint16_t *q, uint8_t *out,
                   uint32_t stride) {
  const int N = j.N;
  float f[64], t[64];
  bool flat = true;
  for (int v = 0, i = 0; v < N; v++)
    for (int u = 0; u < N; u++, i++) {
      f[i] = (float)co[i] * q[v * 8 + u];
      if (i && co[i]) flat = false;
    }
  if (flat) {
    const int p = constrain((int)(f[0] / 8.0f + 128.5f), 0, 255);
    for (int y = 0; y < N; y++) memset(out + y * stride, p, N);
    return;
  }
  for (int v = 0; v < N; v++)
    for (int x = 0; x < N; x++) {
      float s = 0;
      for (int u = 0; u < N; u++) s += j.idct[x][u] * f[v * N + u];
      t[v * N + x] = s;
    }
  for (int y = 0; y < N; y++)
    for (int x = 0; x < N; x++) {
      float s = 128.5f;
      for (int v = 0; v < N; v++) s += j.idct[y][v] * t[v * N + x];
      out[y * stride + x] = s <= 0 ? 0 : s >= 255 ? 255 : (uint8_t)s;
    }
}

// Turns the kept band into RGB565 rows of imgBuf.
static void jxOutput(JxDec &j, const uint16_t *xmap) {
  const int N = j.N;
  const bool rgb = j.ncomp == 3 && (j.adobe == 0 || (j.comp[0].id == 'R' && j.comp[1].id == 'G' &&
                                                     j.comp[2].id == 'B'));
  for (uint32_t row = j.row0; row < j.row1; row++) {
    for (int i = 0; i < j.ncomp; i++) {
      JxComp &c = j.comp[i];
      for (int v = 0; v < c.v; v++)
        for (uint32_t bx = 0; bx < c.bw; bx++)
          jxIdct(j, c.coef + (size_t)(((row - j.row0) * c.v + v) * c.bw + bx) * N * N, j.q[c.tq],
                 c.plane + (size_t)v * N * c.bw * N + bx * N, c.bw * N);
    }
    for (int y = 0; y < j.vmax * N; y++) {
      const int oy = row * j.vmax * N + y;
      if (oy >= imgH) break;
      const uint8_t *line[4] = {};
      for (int i = 0; i < j.ncomp; i++) {
        const JxComp &c = j.comp[i];
        line[i] = c.plane + (size_t)(y * c.v / j.vmax) * c.bw * N;
      }
      uint16_t *o = imgBuf + (size_t)oy * imgW;
      for (int x = 0; x < imgW; x++) {
        const int a = line[0][xmap[x]];
        int r = a, g = a, b = a;
        if (j.ncomp > 1) {
          const int u = line[1][xmap[imgW + x]], v = line[2][xmap[2 * imgW + x]];
          if (rgb || (j.ncomp == 4 && j.adobe != 2)) {
            r = a; g = u; b = v;
          } else {
            const int cb = u - 128, cr = v - 128;
            r = constrain(a + ((91881 * cr) >> 16), 0, 255);
            g = constrain(a - ((22554 * cb + 46802 * cr) >> 16), 0, 255);
            b = constrain(a + ((116130 * cb) >> 16), 0, 255);
          }
          if (j.ncomp == 4) {                        // Adobe stores inks inverted
            int k = line[3][xmap[3 * imgW + x]];
            if (j.adobe < 0) { r = 255 - r; g = 255 - g; b = 255 - b; k = 255 - k; }
            else if (j.adobe == 2) { r = 255 - r; g = 255 - g; b = 255 - b; }
            r = div255(r * k);
            g = div255(g * k);
            b = div255(b * k);
          }
        }
        o[x] = dither565(r, g, b, x, oy);
      }
    }
    jxAlive(j);
  }
}

// *err == nullptr: cancelled.
static bool jxRun(JxDec &j, const char **err) {
  *err = "Damaged JPEG header";
  if (!jxFrame(j)) return false;
  j.ncomp = 0;
  while (!j.ncomp) {                                 // up to the frame header
    const int m = jxNextMarker(j);
    if (m == 0xD9 || m == 0xDA) return false;
    if (!jxSegment(j, m)) return false;
  }

  // Pick the largest scale that fits the screen limits and PSRAM in <= 4 passes.
  uint32_t ow = 0, oh = 0, rows = 0;
  size_t nzBytes = 0, rowBytes = 0;
  const size_t freeNow = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
  for (j.shift = 0; j.shift < 4; j.shift++) {
    j.N = 8 >> j.shift;
    ow = (j.w * j.N + 7) / 8;
    oh = (j.h * j.N + 7) / 8;
    if (ow > IMG_MAX_W || oh > IMG_MAX_H) continue;
    nzBytes = rowBytes = 0;
    for (int i = 0; i < j.ncomp; i++) {
      if (j.progressive && j.N > 1) nzBytes += (size_t)j.comp[i].bw * j.comp[i].bh * 8;
      rowBytes += (size_t)j.comp[i].bw * j.comp[i].v * j.N * j.N * 2;
    }
    const size_t fixed = (size_t)ow * oh * 2 + nzBytes + 384 * 1024;
    rows = freeNow > fixed ? (freeNow - fixed) / rowBytes : 0;
    if (rows && (j.mcuy + rows - 1) / rows <= 4) break;
  }
  if (j.shift == 4) { *err = "Too large for PSRAM"; return false; }
  int fit = 0;                       // the scale the size limits alone ask for
  while (fit < 3 && ((j.w * (8 >> fit) + 7) / 8 > IMG_MAX_W || (j.h * (8 >> fit) + 7) / 8 > IMG_MAX_H))
    fit++;
  if (j.shift > fit) jxReduced = true;
  rows = min(rows, j.mcuy);

  *err = "Out of PSRAM";
  if (!imgAlloc((size_t)ow * oh * 2)) return false;
  imgFullW = j.w;
  imgFullH = j.h;
  imgW = ow;
  imgH = oh;
  memset(imgBuf, 0, (size_t)ow * oh * 2);
  for (int k = 0; k < 64; k++) {
    const int u = JX_ZIG[k] & 7, v = JX_ZIG[k] >> 3;
    j.keep[k] = u < j.N && v < j.N ? v * j.N + u : -1;
  }
  for (int x = 0; x < j.N; x++)
    for (int u = 0; u < j.N; u++)
      j.idct[x][u] = (u ? 0.5f : 0.35355339f) * cosf((2 * x + 1) * u * 3.14159265f / (2 * j.N));

  const uint32_t w0 = j.w, h0 = j.h;
  const int n0 = j.ncomp;
  const bool prog0 = j.progressive;
  uint8_t samp0[4] = {};
  for (int i = 0; i < n0; i++) samp0[i] = (j.comp[i].h << 4) | j.comp[i].v;
  uint8_t *nz = nzBytes ? (uint8_t *)heap_caps_malloc(nzBytes, MALLOC_CAP_SPIRAM) : nullptr;
  uint8_t *coef = (uint8_t *)heap_caps_malloc((size_t)rows * rowBytes, MALLOC_CAP_SPIRAM);
  uint16_t *xmap = (uint16_t *)heap_caps_malloc((size_t)ow * j.ncomp * 2, MALLOC_CAP_SPIRAM);
  size_t planeBytes = 0;
  for (int i = 0; i < j.ncomp; i++)
    planeBytes += (size_t)j.comp[i].bw * j.comp[i].v * j.N * j.N;
  uint8_t *plane = (uint8_t *)heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM);
  bool ok = coef && xmap && plane && (!nzBytes || nz);
  if (ok) {
    size_t nzAt = 0, cAt = 0, pAt = 0;
    for (int i = 0; i < j.ncomp; i++) {
      JxComp &c = j.comp[i];
      c.nz = nz ? (uint64_t *)(nz + nzAt) : nullptr;
      nzAt += (size_t)c.bw * c.bh * 8;
      c.coef = (int16_t *)(coef + cAt);
      cAt += (size_t)rows * c.bw * c.v * j.N * j.N * 2;
      c.plane = plane + pAt;
      pAt += (size_t)c.bw * c.v * j.N * j.N;
      for (uint32_t x = 0; x < ow; x++) xmap[i * ow + x] = x * c.h / j.hmax;
    }
    for (j.row0 = 0; ok && j.row0 < j.mcuy; j.row0 += rows) {
      j.row1 = min(j.row0 + rows, j.mcuy);
      memset(coef, 0, (size_t)rows * rowBytes);
      if (nz) memset(nz, 0, nzBytes);
      ok = jxFrame(j);
      int scans = 0;
      while (ok && !j.cancel) {
        const int m = jxNextMarker(j);
        if (m == 0xD9) break;
        if (m == 0xDA) {
          ok = jxScan(j);
          if (ok) scans++;
        } else {
          ok = jxSegment(j, m);
          if (ok && m >= 0xC0 && m <= 0xC2 && m != 0xC4) {
            ok = j.w == w0 && j.h == h0 && j.ncomp == n0 && j.progressive == prog0;
            for (int i = 0; ok && i < n0; i++) ok = samp0[i] == ((j.comp[i].h << 4) | j.comp[i].v);
            if (!ok) scans = 0;          // never draw a frame that changed shape
          }
        }
      }
      // A file cut short still shows what arrived.
      if (!ok && scans && (j.eof || j.bad) && !j.cancel) ok = true;
      *err = "JPEG data is damaged";
      if (j.cancel || !scans) ok = false;
      if (ok) jxOutput(j, xmap);
      if (j.cancel) ok = false;
    }
  }
  if (j.cancel) *err = nullptr;
  heap_caps_free(plane);
  heap_caps_free(xmap);
  heap_caps_free(coef);
  heap_caps_free(nz);
  return ok;
}

static bool loadJpegFull(ByteSrc &src, const char **err) {
  JxDec *j = (JxDec *)heap_caps_calloc(1, sizeof(JxDec), MALLOC_CAP_SPIRAM);
  if (!j) { *err = "Out of PSRAM"; return false; }
  j->src = &src;
  j->polled = millis();
  const bool ok = jxRun(*j, err);
  heap_caps_free(j);
  if (!ok) imgFree();
  return ok;
}

// ------------------------------------------------------------- PNG decoder
// Not interlaced. Inflated through a 32 KB window by the ROM's tinfl, row by
// row, so the file and the raw image are never held in memory. Transparent
// parts are shown on white.
#if HAS_TINFL
static void __attribute__((optimize("O2"))) pngRow(PngState &p) {
  uint8_t *c = p.cur + 1;
  const uint8_t *u = p.prev + 1;
  const uint32_t n = p.rowBytes, bpp = p.bpp;
  switch (p.cur[0]) {                // one loop per filter, no tests per byte
    case 1:
      for (uint32_t i = bpp; i < n; i++) c[i] += c[i - bpp];
      break;
    case 2:
      for (uint32_t i = 0; i < n; i++) c[i] += u[i];
      break;
    case 3:
      for (uint32_t i = 0; i < bpp && i < n; i++) c[i] += u[i] >> 1;
      for (uint32_t i = bpp; i < n; i++) c[i] += (c[i - bpp] + u[i]) >> 1;
      break;
    case 4:
      for (uint32_t i = 0; i < bpp && i < n; i++) c[i] += u[i];
      for (uint32_t i = bpp; i < n; i++) {
        const int a = c[i - bpp], b = u[i], d = u[i - bpp];
        const int pa = abs(b - d), pb = abs(a - d), pc = abs(a + b - 2 * d);
        c[i] += pa <= pb && pa <= pc ? a : pb <= pc ? b : d;
      }
      break;
  }
  if (p.y % p.f == 0 && p.y / p.f < p.oh && p.f == 1 && p.depth == 8 &&
      (p.ctype == 2 || p.ctype == 0)) {              // opaque RGB or grey, full size
    uint16_t *o = imgBuf + (size_t)p.y * p.ow;
    const uint8_t *s = c;
    if (p.ctype == 2)
      for (uint32_t x = 0; x < p.ow; x++, s += 3) o[x] = dither565(s[0], s[1], s[2], x, p.y);
    else
      for (uint32_t x = 0; x < p.ow; x++) o[x] = dither565(s[x], s[x], s[x], x, p.y);
  } else if (p.y % p.f == 0 && p.y / p.f < p.oh) {
    const uint32_t oy = p.y / p.f;
    uint16_t *o = imgBuf + (size_t)oy * p.ow;
    const int step = p.depth == 16 ? 2 : 1;
    for (uint32_t ox = 0; ox < p.ow; ox++) {
      const uint32_t x = ox * p.f;
      int r, g, b, a = 255;
      if (p.depth < 8) {
        const uint32_t bit = x * p.depth;
        const int mask = (1 << p.depth) - 1;
        const int v = (c[bit >> 3] >> (8 - p.depth - (bit & 7))) & mask;
        if (p.ctype == 3) { r = p.pal[v * 4]; g = p.pal[v * 4 + 1]; b = p.pal[v * 4 + 2]; a = p.pal[v * 4 + 3]; }
        else r = g = b = v * 255 / mask;
      } else {
        const uint8_t *s = c + (size_t)x * p.chans * step;
        if (p.ctype == 3) { const uint8_t *e = p.pal + s[0] * 4; r = e[0]; g = e[1]; b = e[2]; a = e[3]; }
        else if (p.ctype == 0) r = g = b = s[0];
        else if (p.ctype == 4) { r = g = b = s[0]; a = s[step]; }
        else {
          r = s[0]; g = s[step]; b = s[2 * step];
          if (p.ctype == 6) a = s[3 * step];
        }
      }
      if (a != 255) {
        r = div255(r * a + 255 * (255 - a));
        g = div255(g * a + 255 * (255 - a));
        b = div255(b * a + 255 * (255 - a));
      }
      o[ox] = dither565(r, g, b, ox, oy);
    }
  }
  p.y++;
  uint8_t *t = p.prev;
  p.prev = p.cur;
  p.cur = t;
}
#endif

static bool loadPng(ByteSrc &src, const char **err) {
#if HAS_TINFL
  uint8_t h[25];
  *err = "Truncated header";
  if (!srcAt(src, 8, h, sizeof(h)) || be32(h) != 13 || memcmp(h + 4, "IHDR", 4)) return false;
  if (h[20]) { *err = "PNG page (interlaced/unsupported)"; return false; }
  PngState *p = (PngState *)heap_caps_calloc(1, sizeof(PngState), MALLOC_CAP_SPIRAM);
  if (!p) { *err = "Out of PSRAM"; return false; }
  p->w = be32(h + 8);
  p->h = be32(h + 12);
  p->depth = h[16];
  p->ctype = h[17];
  const int d = p->depth, t = p->ctype;
  p->chans = t == 2 ? 3 : t == 4 ? 2 : t == 6 ? 4 : 1;
  const bool good = (t == 0 && (d == 1 || d == 2 || d == 4 || d == 8 || d == 16)) ||
                    (t == 3 && (d == 1 || d == 2 || d == 4 || d == 8)) ||
                    ((t == 2 || t == 4 || t == 6) && (d == 8 || d == 16));
  if (!good || h[18] || h[19] || !p->w || !p->h || p->w > 16384 || p->h > 16384) {
    *err = "PNG type not supported";
    heap_caps_free(p);
    return false;
  }
  p->f = 1;
  while ((uint64_t)(p->w / p->f) * (p->h / p->f) > IMG_MAX_PIXELS) p->f++;
  p->ow = p->w / p->f;
  p->oh = p->h / p->f;
  p->rowBytes = (p->w * p->chans * p->depth + 7) / 8;
  p->bpp = max(1, p->chans * p->depth / 8);
  for (int i = 0; i < 256; i++) p->pal[i * 4 + 3] = 255;

  tinfl_decompressor *z =
      (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
  uint8_t *dict = (uint8_t *)heap_caps_malloc(32768, MALLOC_CAP_SPIRAM);
  uint8_t *a = (uint8_t *)heap_caps_calloc(1, p->rowBytes + 1, MALLOC_CAP_SPIRAM);
  uint8_t *b = (uint8_t *)heap_caps_calloc(1, p->rowBytes + 1, MALLOC_CAP_SPIRAM);
  p->cur = a;
  p->prev = b;
  bool ok = false;
  if (!z || !dict || !a || !b || !p->ow || !p->oh || !imgAlloc((size_t)p->ow * p->oh * 2)) {
    *err = "Out of PSRAM";
  } else {
    memset(imgBuf, 0, (size_t)p->ow * p->oh * 2);
    tinfl_init(z);
    uint32_t at = 33, polled = millis();              // first chunk after IHDR
    size_t ofs = 0;
    bool stop = false;
    *err = "Truncated PNG";
    while (!stop && p->y < p->h) {
      uint8_t ch[8];
      if (at > src.len || !srcAt(src, at, ch, 8)) break;
      uint32_t len = be32(ch);
      if (len > src.len - at - 8 || !memcmp(ch + 4, "IEND", 4)) break;
      const uint32_t next = at + 12 + len;
      if (!memcmp(ch + 4, "PLTE", 4) && len <= 768 && srcRead(src, ioBuf, len)) {
        for (uint32_t i = 0; i < len / 3; i++) memcpy(p->pal + i * 4, ioBuf + i * 3, 3);
      } else if (!memcmp(ch + 4, "tRNS", 4) && t == 3 && len <= 256 && srcRead(src, ioBuf, len)) {
        for (uint32_t i = 0; i < len; i++) p->pal[i * 4 + 3] = ioBuf[i];
      } else if (!memcmp(ch + 4, "IDAT", 4)) {
        while (len && !stop && p->y < p->h) {
          const size_t have = min((size_t)len, (size_t)IO_BUF_SZ);
          if (!srcRead(src, ioBuf, have)) { *err = "Read error"; stop = true; break; }
          len -= have;
          size_t used = 0;
          for (;;) {
            size_t in = have - used, out = 32768 - ofs;
            const tinfl_status s = tinfl_decompress(
                z, ioBuf + used, &in, dict, dict + ofs, &out,
                TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_HAS_MORE_INPUT);
            used += in;
            for (size_t n = 0; n < out && p->y < p->h;) {
              const size_t take = min(out - n, (size_t)(p->rowBytes + 1 - p->got));
              memcpy(p->cur + p->got, dict + ofs + n, take);
              p->got += take;
              n += take;
              if (p->got == p->rowBytes + 1) {
                pngRow(*p);
                p->got = 0;
              }
            }
            ofs = (ofs + out) & 32767;
            if (s < 0) { *err = "Bad PNG data"; stop = true; }
            if (s == TINFL_STATUS_DONE) stop = true;
            if (stop || p->y >= p->h || s == TINFL_STATUS_NEEDS_MORE_INPUT) break;
          }
          if (millis() - polled > 50) {
            polled = millis();
            if (decodeCancelled()) { *err = nullptr; stop = true; }
            vTaskDelay(1);
          }
        }
      }
      at = next;
    }
    ok = p->y == p->h && *err;
    if (ok) {
      imgFullW = p->w;
      imgFullH = p->h;
      imgW = p->ow;
      imgH = p->oh;
    }
  }
  heap_caps_free(a);
  heap_caps_free(b);
  heap_caps_free(dict);
  heap_caps_free(z);
  heap_caps_free(p);
  if (!ok) imgFree();
  return ok;
#else
  *err = "PNG needs ROM inflate";
  return false;
#endif
}

// Baseline colour JPEGs go through the ROM's TJpgDec: it reads the file in small
// pieces (no 8 MB input buffer), saturates every colour channel, and can shrink
// by 1/2, 1/4 or 1/8 while decoding. Everything else goes to loadJpegFull().
static UINT jpgIn(JDEC *jd, BYTE *buf, UINT n) {
  JpegSrc *s = (JpegSrc *)jd->device;
  UINT done = 0;
  while (done < n) {
    if (s->pos == s->have) {
      const size_t r = min((size_t)IO_BUF_SZ, (size_t)(s->src->len - s->src->pos));
      if (!r || !srcRead(*s->src, ioBuf, r)) break;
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
    if (decodeCancelled()) s->cancel = true;
    vTaskDelay(1);
  }
  return s->cancel ? 0 : 1;
}

// On failure *err says why; *err == nullptr means the user cancelled.
static int jpgFitW = 0, jpgFitH = 0;    // thumbnails: decode no larger than needed

static bool loadJpeg(ByteSrc &in, const char **err) {
  static char why[40];
  const PicInfo &p = picInfo;
  if (!in.len || in.len > IMG_FILE_MAX) { *err = "JPEG over 8 MB"; return false; }
  if (!p.sof) { *err = "Truncated header"; return false; }
  if (p.sof > 0xC2 || p.prec != 8 || !(p.comps == 1 || p.comps == 3 || p.comps == 4)) {
    picKind(p, why, sizeof(why));
    *err = why;
    return false;
  }
  // The ROM decoder assumes YCbCr, so RGB-coded files skip it.
  if (p.sof == 0xC2 || p.comps != 3 || p.adobe == 0 || p.rgbIds) return loadJpegFull(in, err);

  void *pool = heap_caps_malloc(JPG_POOL, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!pool) { *err = "Out of RAM"; return false; }
  in.pos = 0;
  JpegSrc src = {&in, 0, 0, millis(), false};
  JDEC jd;
  bool ok = false, retry = true;
  if (jd_prepare(&jd, jpgIn, pool, JPG_POOL, &src) == JDR_OK) {      // header only
    int scale = 0;                   // smallest shrink that fits 1600x1200
    while (scale < 3 && ((jd.width >> scale) > IMG_MAX_W || (jd.height >> scale) > IMG_MAX_H ||
                         (jpgFitW && ((int)(jd.width >> (scale + 1)) >= jpgFitW ||
                                      (int)(jd.height >> (scale + 1)) >= jpgFitH))))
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
      if (src.cancel) { *err = nullptr; retry = false; }
      else if (r == JDR_OK) ok = true;
    }
  }
  heap_caps_free(pool);
  if (!ok) {
    imgFree();
    if (retry) ok = loadJpegFull(in, err);
  }
  return ok;
}

// Uncompressed 24-bit, 32-bit and 16-bit (555 or 565 bit-fields) BMP. Huge
// images are decimated by an integer factor so the result fits IMG_MAX_PIXELS.
static bool loadBmp(ByteSrc &src, const char **err) {
  src.pos = 0;
  uint8_t h[66] = {};
  uint8_t *row = nullptr;
  bool ok = false;
  do {
    const size_t head = min((size_t)src.len, sizeof(h));     // tiny files are legal
    if (head < 54 || !srcRead(src, h, head) || h[0] != 'B' || h[1] != 'M') {
      *err = "Not a BMP";
      break;
    }
    const uint32_t dataOff = rd32(h + 10), dib = rd32(h + 14);
    const int32_t w = (int32_t)rd32(h + 18), hh = (int32_t)rd32(h + 22);
    const uint16_t bpp = rd16(h + 28);
    const uint32_t comp = rd32(h + 30);
    const bool topDown = hh < 0;
    const uint32_t ah = topDown ? 0u - (uint32_t)hh : (uint32_t)hh;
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
    if (dataOff > src.len) { *err = "Bad BMP"; break; }
    src.pos = dataOff;

    bool good = true;
    for (uint32_t fr = 0; fr < ah && good; fr++) {           // file order, forward only
      const uint32_t sy = topDown ? fr : ah - 1 - fr;        // picture row
      if (sy % f != 0 || sy / f >= oh) {
        good = stride <= src.len - src.pos;
        if (good) src.pos += stride;
        continue;
      }
      if (!srcRead(src, row, stride)) { good = false; break; }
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
  if (!ok) imgFree();
  return ok;
}

// WebP: the whole file is held in PSRAM, pixels arrive row by row.
static int webpBegin(void *, int w, int h) {
  int f = 1;
  while (w / f > IMG_MAX_W || h / f > IMG_MAX_H) f++;
  while (jpgFitW && w / (f + 1) >= jpgFitW && h / (f + 1) >= jpgFitH) f++;   // thumbnails
  imgFullW = w;
  imgFullH = h;
  imgW = w / f;
  imgH = h / f;
  return imgW && imgH && imgAlloc((size_t)imgW * imgH * 2) ? f : 0;
}
static void webpRow(void *, int y, const uint8_t *p, int n) {
  uint16_t *o = imgBuf + (size_t)y * imgW;
  for (int x = 0; x < n; x++, p += 3) o[x] = dither565(p[0], p[1], p[2], x, y);
}
static bool webpTick(void *ctx) {
  uint32_t &polled = *(uint32_t *)ctx;
  if (millis() - polled <= 50) return true;
  polled = millis();
  const bool stop = decodeCancelled();
  vTaskDelay(1);
  return !stop;
}

static bool loadWebp(ByteSrc &src, const char **err) {
  if (!src.len || src.len > IMG_FILE_MAX) { *err = "WebP over 8 MB"; return false; }
  const uint8_t *data = src.mem;
  uint8_t *file = nullptr;
  if (!data) {
    file = (uint8_t *)heap_caps_malloc(src.len, MALLOC_CAP_SPIRAM);
    if (!file) { *err = "Out of PSRAM"; return false; }
    src.pos = 0;
    if (!srcRead(src, file, src.len)) {
      heap_caps_free(file);
      *err = "Read error";
      return false;
    }
    data = file;
  }
  uint32_t polled = millis();
  const WpSink sink = {&polled, webpBegin, webpRow, webpTick};
  const WpResult r = webpDecode(data, src.len, sink);
  heap_caps_free(file);
  if (r == WP_OK) return true;
  imgFree();
  *err = r == WP_CANCEL ? nullptr : r == WP_MEM ? "Out of PSRAM" : "Bad WebP data";
  return false;
}

// Picks the decoder from the file's own header. *err == nullptr: cancelled.
static bool loadPicture(ByteSrc &src, const char **err) {
  picProbe(src, picInfo);
  src.pos = 0;
  switch (picInfo.type) {
    case PT_JPEG: return loadJpeg(src, err);
    case PT_BMP:  return loadBmp(src, err);
    case PT_PNG:  return loadPng(src, err);
    case PT_GIF:  *err = "GIF image"; return false;
    case PT_WEBP: return loadWebp(src, err);
    default:      *err = src.len < 32 ? "Truncated header" : "Unknown file type"; return false;
  }
}

// Box-filters src into a new PSRAM picture that fits mw x mh (never enlarged).
static uint16_t *shrinkPic(const uint16_t *src, int sw, int sh, int mw, int mh, int &w, int &h) {
  const float s = fminf(1.0f, fminf((float)mw / sw, (float)mh / sh));
  w = max(1, (int)(sw * s));
  h = max(1, (int)(sh * s));
  uint16_t *px = (uint16_t *)heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM);
  if (!px) return nullptr;
  for (int y = 0; y < h; y++) {      // every source pixel counts
    const int y0 = y * sh / h, y1 = max(y0 + 1, (y + 1) * sh / h);
    for (int x = 0; x < w; x++) {
      const int x0 = x * sw / w, x1 = max(x0 + 1, (x + 1) * sw / w);
      uint64_t r = 0, g = 0, b = 0;
      for (int yy = y0; yy < y1; yy++) {
        const uint16_t *p = src + (size_t)yy * sw + x0;
        for (int xx = x0; xx < x1; xx++, p++) { r += *p >> 11; g += (*p >> 5) & 63; b += *p & 31; }
      }
      const uint64_t c = (uint64_t)(x1 - x0) * (y1 - y0);
      px[(size_t)y * w + x] = dither565((r * 255 + c * 31 / 2) / (c * 31), (g * 255 + c * 63 / 2) / (c * 63),
                                        (b * 255 + c * 31 / 2) / (c * 31), x, y);
    }
  }
  return px;
}

// The ID3 cover of an .mp3, fitted to mw x mh, or null.
static uint16_t *coverLoad(const char *path, int mw, int mh, int &w, int &h) {
  const int fd = ::open(path, O_RDONLY);
  if (fd < 0) return nullptr;
  const off_t len = lseek(fd, 0, SEEK_END);
  uint32_t at = 0, size = 0;
  uint16_t *px = nullptr;
  if (len > 0 && id3Art(fd, len, at, size) && size <= IMG_FILE_MAX && at <= (uint32_t)len &&
      size <= (uint32_t)len - at) {
    ByteSrc src = {fd, nullptr, at, size, 0};
    const char *err = "";
    jpgFitW = mw;
    jpgFitH = mh;
    const bool ok = loadPicture(src, &err);
    jpgFitW = jpgFitH = 0;
    if (ok) {
      px = shrinkPic(imgBuf, imgW, imgH, mw, mh, w, h);
      imgFree();
    }
  }
  ::close(fd);
  return px;
}

static void sizeText(char *out, size_t cap, uint64_t b);

// Why a picture cannot be shown, with what its header says.
static void picError(const std::string &title, const char *why) {
  const Canvas c = screenCv();
  cvFill(c, 0, 0, SCR_W, SCR_H, C_BLACK);
  cvFill(c, 0, 0, SCR_W, 24, 0xA000);
  cvUtf8(c, 6, 3, fitText(title, 306, true, 6), C_WHITE, true);
  cvGlyphs(c, 8, 44, "Cannot show this picture", C_GRAY);
  const bool big = textW(why, true) <= 304;
  cvUtf8(c, 8, 66, why, C_YELLOW, big);
  if (picInfo.bytes) {
    char kind[48], size[12], line[64];
    picKind(picInfo, kind, sizeof(kind));
    cvGlyphs(c, 8, 100, kind, C_WHITE);
    sizeText(size, sizeof(size), picInfo.bytes);
    if (picInfo.w && picInfo.h)
      snprintf(line, sizeof(line), "%lu x %lu pixels, %s", (unsigned long)picInfo.w,
               (unsigned long)picInfo.h, size);
    else
      snprintf(line, sizeof(line), "size unknown, %s", size);
    cvGlyphs(c, 8, 118, line, C_WHITE);
  }
  cvGlyphs(c, 8, 220, "O: back     L1 / R1: previous / next", C_GRAY);
  blit(0, SCR_H);
}

static float imgFit() {
  return fminf(320.0f / shown.w, 240.0f / shown.h);
}

// Keep the view inside the image; a side that fits the screen is centred.
static void clampView(ImgView &v) {
  const float S = imgFit() * v.zoom;
  const float hw = 160.0f / S, hh = 120.0f / S;
  v.cx = shown.w <= 2 * hw ? shown.w / 2.0f : fminf(fmaxf(v.cx, hw), shown.w - hw);
  v.cy = shown.h <= 2 * hh ? shown.h / 2.0f : fminf(fmaxf(v.cy, hh), shown.h - hh);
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
static void imgRender(const ImgView &v, bool info, const char *name, const char *src,
                      int page, int pages) {
  uint16_t *o = fb[0];
  const float S = imgFit() * v.zoom, inv = 1.0f / S;
  const float x0 = v.cx - 160.0f * inv, y0 = v.cy - 120.0f * inv;
  static int left[SCR_W], right[SCR_W];
  for (int sx = 0; sx < SCR_W; sx++) imgSpan(x0 + sx * inv, inv, shown.w, left[sx], right[sx]);
  for (int sy = 0; sy < SCR_H; sy++) {
    uint16_t *line = o + sy * SCR_W;
    int top, bottom;
    imgSpan(y0 + sy * inv, inv, shown.h, top, bottom);
    if (top < 0) { memset(line, 0, SCR_W * 2); continue; }
    for (int sx = 0; sx < SCR_W; sx++) {
      const int a = left[sx], b = right[sx];
      if (a < 0) { line[sx] = 0; continue; }
      const uint32_t n = (uint32_t)(b - a) * (bottom - top);
      if (n == 1) { line[sx] = shown.px[(size_t)top * shown.w + a]; continue; }   // as is
      uint32_t r = 0, g = 0, bl = 0;               // every covered pixel counts
      for (int y = top; y < bottom; y++) {
        const uint16_t *p = shown.px + (size_t)y * shown.w + a;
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
    int textX = 4;
    if (shown.w != shown.fullW || shown.h != shown.fullH)
      snprintf(size, sizeof(size), "%dx%d>%dx%d", shown.fullW, shown.fullH, shown.w, shown.h);
    else
      snprintf(size, sizeof(size), "%dx%d", shown.w, shown.h);
    if (pages)
      snprintf(line, sizeof(line), "page %d / %d  %s  %dx  %s", page + 1, pages, size, v.zoom, src);
    else
      snprintf(line, sizeof(line), "%s %dx %s", size, v.zoom, src);
    const Canvas c = {o, 0, 0, SCR_W, SCR_H, true};     // strip over the picture
    cvStipple(c, SCR_H - INFO_H, SCR_H);
    if (!pages) {
      const std::string title = fitText(name, 310 - (int)strlen(line) * FONT_W, false, 6);
      cvUtf8(c, 4, SCR_H - INFO_H - 1, title, C_WHITE, false);
      textX = 10 + textW(title, false);
    }
    cvText(c, textX, SCR_H - INFO_H + 1, line);
  }
  panelPush(0, 0, o, 320, 240);
}

// Hand-written RGB565 values sent the same way as video. If this looks wrong,
// the cause is the panel or wiring, not a photo or a decoder.
static void testCard() {
  uint16_t *o = fb[0];
  const Canvas c = {o, 0, 0, SCR_W, SCR_H, true};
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
  panelPush(0, 0, o, SCR_W, SCR_H);
  shadowOk = false;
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

static bool imgInfo = false;           // L3 strip of the comic being read

static int zoomStep(int zoom, int dir) {
  static const int levels[] = {1, 2, 3, 4, 6, 8};
  int i = 0;
  while (i < 5 && levels[i] < zoom) i++;
  return levels[constrain(i + dir, 0, 5)];
}

static void aheadStart(int page);

static int popup(const char *title, const char *note, const char *const *items, int n, bool *all);
static bool popupPlain = false;      // popup() over a plain screen, not the browser
static int jumpPage = 0;             // where PLAY_JUMP goes

// Page picker for a comic. Returns 0..n-1, or -1 to stay.
static int pageAsk(int page, int n) {
  static const char *const names[] = {"-10", "-1", "+1", "+10", "OK", "Cancel"};
  static const int8_t steps[] = {-10, -1, 1, 10};
  int at = page, typed = 0, over = -1;
  Repeat rv = {heldVertical(64), millis() + REPEAT_FIRST}, rh = {heldHorizontal(64), millis() + REPEAT_FIRST};
  mouseFlush();
  kbKey = 0;
  bool dirty = true;
  for (;;) {
    if (dirty) {
      const Canvas c = screenCv();
      cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
      cvFill(c, 0, 0, SCR_W, 24, T_BAR);
      cvUtf8(c, 8, 4, "Jump to page", T_ACC, true);
      char num[24];
      snprintf(num, sizeof(num), "%d / %d", at + 1, n);
      cvUtf8(c, (SCR_W - textW(num, true)) / 2, 90, num, C_WHITE, true);
      for (int i = 0; i < 6; i++) {
        cvFill(c, 10 + i * 50, 140, 48, 26, i == over ? T_SEL : T_BAR);
        cvGlyphs(c, 34 + i * 50 - (int)strlen(names[i]) * 3, 148, names[i], T_TEXT);
      }
      cvGlyphs(c, 8, 214, "Left/Right: 1   Up/Down: 10   type a number", T_MUTED);
      blit(0, SCR_H);
      dirty = false;
    }
    const uint16_t k = pollInput();
    int step = 0;
    if (kbKey == K2_CHAR && kbText[0] >= '0' && kbText[0] <= '9' && !kbText[1]) {
      typed = typed * 10 + kbText[0] - '0';
      if (typed > n) typed = kbText[0] - '0';        // start a new number
      if (typed >= 1 && typed <= n) { at = typed - 1; dirty = true; }
    }
    kbKey = 0;
    if (k & (PAD_CIRCLE | PAD_SQUARE)) return -1;
    if (k & PAD_CROSS) return at;
    if (k & PAD_L1) step -= 10;
    if (k & PAD_R1) step += 10;
    step += repeatStep(rh, heldHorizontal(64), REPEAT_FIRST, REPEAT_EVERY);
    step -= 10 * repeatStep(rv, heldVertical(64), REPEAT_FIRST, 150);
    step += mouseWheel();
    const bool moved = mouseMoved(), click = mouseClick();
    const int x = mouseX() - 10, y = mouseY();
    const int hit = x >= 0 && x < 300 && x % 50 < 48 && y >= 140 && y < 166 ? x / 50 : -1;
    if ((moved || click) && hit != over) { over = hit; dirty = true; }
    if (click && hit >= 0) {
      if (hit == 4) return at;
      if (hit == 5) return -1;
      step += steps[hit];
    }
    if (step) {
      at = constrain(at + step, 0, n - 1);
      typed = 0;
      dirty = true;
    }
    delay(5);
  }
}

// Zoom and pan loop for the decoded picture. pages > 0 means a comic page:
// R1 / L1 then stop at the first and last page. Frees the picture on return.
// PLAY_STOP = back to the browser; PLAY_NEXT / PLAY_PREV = neighbouring one.
static PlayResult imgShow(const std::string &path, const char *name, int page, int pages) {
  shown = picTake();
  bool prefetched = false;
  ImgView v = {shown.w / 2.0f, shown.h / 2.0f, 1};
  bool info = pages ? imgInfo : false, dirty = true, card = false;
  uint32_t lastPan = 0;
  PlayResult result = PLAY_STOP;
  DoubleClick twice;
  mouseFlush();
  menuAsked = false;

  for (;;) {
    uint16_t k = pollInput();
    if (usbLost(path) || (k & (PAD_CIRCLE | PAD_SQUARE))) break;
    mouseMoved();
    if (mouseClick() && !card) {
      if (v.zoom == 1 && mouseX() < 64) k |= PAD_L1;            // screen edges turn pages
      else if (v.zoom == 1 && mouseX() >= SCR_W - 64) k |= PAD_R1;
      else if (twice.press(mouseX(), mouseY(), millis())) {
        v.zoom = v.zoom == 1 ? 2 : 1;
        clampView(v);
        dirty = true;
      }
    }
    if (menuAsked) {                 // middle click, or Select+Square
      enum { VM_INFO, VM_JUMP, VM_RESET, VM_CARD, VM_EXIT };
      const char *items[5];
      int ids[5], count = 0;
      auto add = [&](int id, const char *label) { ids[count] = id; items[count++] = label; };
      add(VM_INFO, "Toggle info strip");
      if (pages) add(VM_JUMP, "Jump to page...");
      add(VM_RESET, "Reset zoom (1x)");
      add(VM_CARD, "Test card");
      add(VM_EXIT, "Exit");
      popupPlain = true;
      const int c = popup(pages ? "Comic" : "Picture", name, items, count, nullptr);
      popupPlain = false;
      const int pick = c < 0 ? -1 : ids[c];
      if (pick == VM_EXIT) break;
      if (pick == VM_JUMP) {
        const int to = pageAsk(page, pages);
        if (to >= 0 && to != page) { jumpPage = to; result = PLAY_JUMP; break; }
      }
      if (pick == VM_INFO) { info = !info; card = false; }
      if (pick == VM_RESET) { v.zoom = 1; clampView(v); card = false; }
      if (pick == VM_CARD) card = !card;
      menuAsked = false;
      mouseFlush();
      twice.cancel();
      dirty = true;
      continue;
    }
    if ((k & PAD_R1) && (!pages || page + 1 < pages)) { result = PLAY_NEXT; break; }
    if ((k & PAD_L1) && (!pages || page > 0)) { result = PLAY_PREV; break; }
    if (k & PAD_TRIANGLE) { card = !card; dirty = true; }
    if (card) {
      if (k & PAD_CROSS) { switchPanelSetup(); dirty = true; }
      if (dirty) { testCard(); dirty = false; }
      delay(10);
      continue;
    }
    if (k & PAD_L3) { info = !info; dirty = true; }
    const int dz = k & (PAD_CROSS | PAD_R2) ? 1 : k & PAD_L2 ? -1 : 0;
    if (dz && zoomStep(v.zoom, dz) != v.zoom) {
      v.zoom = zoomStep(v.zoom, dz);   // the centre stays where it is
      clampView(v);
      dirty = true;
    }

    for (int wheel = mouseWheel(); wheel; wheel += wheel < 0 ? 1 : -1) {
      const int z = zoomStep(v.zoom, wheel < 0 ? 1 : -1);
      if (z == v.zoom) continue;
      v.zoom = z;
      clampView(v);
      dirty = true;
    }
    int dragX, dragY;
    const bool dragged = mouseDrag(dragX, dragY);
    if (dragged && abs(dragX) + abs(dragY) > 4) twice.cancel();
    if (dragged && v.zoom > 1) {                     // the picture follows the hand
      v.cx -= dragX / (imgFit() * v.zoom);
      v.cy -= dragY / (imgFit() * v.zoom);
      clampView(v);
      dirty = true;
    }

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
        // screen px per frame: 14 up to 4x, then finer (9 at 6x, 7 at 8x)
        const float speed = v.zoom <= 4 ? 14.0f : 56.0f / v.zoom;
        const float step = speed / (imgFit() * v.zoom);
        v.cx += dx * step;
        v.cy += dy * step;
        clampView(v);
        if (v.cx != before.cx || v.cy != before.cy) dirty = true;
      }
    }
    if (dirty) {
      clampView(v);
      imgRender(v, info, name, sourceOf(path), page, pages);
      dirty = false;
      if (pages && !prefetched) {      // the page is up: decode the next one
        prefetched = true;
        aheadStart(page + 1);
      }
    } else {
      delay(5);
    }
  }
  if (pages) imgInfo = info;
  heap_caps_free(shown.px);            // PSRAM is released on every way out
  shown.px = nullptr;
  return result;
}

// PLAY_STOP also covers a load cancelled by the user.
static PlayResult viewImage(const std::string &path, const char *name) {
  const char *err = "";
  message("Loading image...");
  picInfo = {};
  bool ok = false;
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) err = "Cannot open file";
  else {
    const off_t sz = lseek(fd, 0, SEEK_END);
    ByteSrc src = {fd, nullptr, 0, sz > 0 ? (uint32_t)sz : 0, 0};
    ok = loadPicture(src, &err);
    ::close(fd);
  }
  if (!ok) {
    if (!err) return PLAY_STOP;
    picError(name, err);
    return PLAY_BAD;
  }
  return imgShow(path, name, 0, 0);
}

// ------------------------------------------------------------- comic reader
// A .cbz is a ZIP of pictures. Only the central directory is kept; each page is
// read straight from the archive (STORE) or inflated into PSRAM (DEFLATE).

// "page2" sorts before "page10"; letters ignore case.
static bool naturalLess(const std::string &a, const std::string &b) {
  const char *x = a.c_str(), *y = b.c_str();
  while (*x && *y) {
    if (isdigit((uint8_t)*x) && isdigit((uint8_t)*y)) {
      while (*x == '0') x++;
      while (*y == '0') y++;
      size_t m = 0, n = 0;
      while (isdigit((uint8_t)x[m])) m++;
      while (isdigit((uint8_t)y[n])) n++;
      if (m != n) return m < n;
      const int c = memcmp(x, y, m);
      if (c) return c < 0;
      x += m;
      y += n;
    } else {
      const int c = tolower((uint8_t)*x) - tolower((uint8_t)*y);
      if (c) return c < 0;
      x++;
      y++;
    }
  }
  if (*x || *y) return !*x;
  return a < b;
}

static bool cbzList(ByteSrc &zip, std::vector<ZipPage> &pages, const char **err) {
  // end-of-central-directory record: in the last 64 KB + 22 bytes
  const uint32_t tail = min(zip.len, (uint32_t)(65535 + 22));
  *err = "Not a ZIP file";
  if (tail < 22) return false;
  uint8_t *buf = (uint8_t *)heap_caps_malloc(tail, MALLOC_CAP_SPIRAM);
  if (!buf) { *err = "Out of PSRAM"; return false; }
  uint32_t dirAt = 0, dirLen = 0, count = 0;
  zip.pos = zip.len - tail;
  bool found = false;
  if (srcRead(zip, buf, tail)) {
    for (int32_t i = tail - 22; i >= 0 && !found; i--) {
      if (rd32(buf + i) != 0x06054B50) continue;
      count = rd16(buf + i + 10);
      dirLen = rd32(buf + i + 12);
      dirAt = rd32(buf + i + 16);
      found = true;
    }
  }
  heap_caps_free(buf);
  if (!found) return false;
  if (count == 0xFFFF || dirAt == 0xFFFFFFFFUL) { *err = "ZIP64 not supported"; return false; }
  if (!dirLen || dirLen > CBZ_DIR_MAX || dirAt > zip.len || dirLen > zip.len - dirAt) {
    *err = "Bad or huge ZIP index";
    return false;
  }
  uint8_t *dir = (uint8_t *)heap_caps_malloc(dirLen, MALLOC_CAP_SPIRAM);
  if (!dir) { *err = "Out of PSRAM"; return false; }
  zip.pos = dirAt;
  if (!srcRead(zip, dir, dirLen)) {
    heap_caps_free(dir);
    *err = "Read error";
    return false;
  }
  for (uint32_t at = 0, i = 0; i < count && at + 46 <= dirLen; i++) {
    const uint8_t *h = dir + at;
    if (rd32(h) != 0x02014B50) break;
    const uint32_t nameLen = rd16(h + 28);
    const uint32_t next = at + 46 + nameLen + rd16(h + 30) + rd16(h + 32);
    if (at + 46 + nameLen > dirLen) break;
    ZipPage p;
    p.name.assign((const char *)h + 46, nameLen);
    p.flags = rd16(h + 8);
    p.method = rd16(h + 10);
    p.csize = rd32(h + 20);
    p.usize = rd32(h + 24);
    p.lho = rd32(h + 42);
    at = next;
    const size_t slash = p.name.rfind('/');
    const char *base = p.name.c_str() + (slash == std::string::npos ? 0 : slash + 1);
    if (base[0] == '.' || p.name.rfind("__MACOSX/", 0) == 0 || kindOf(base) != K_IMG) continue;
    pages.push_back(p);
    if (pages.size() >= CBZ_MAX_PAGES) break;
  }
  heap_caps_free(dir);
  if (pages.empty()) { *err = "No picture pages"; return false; }
  std::sort(pages.begin(), pages.end(),
            [](const ZipPage &a, const ZipPage &b) { return naturalLess(a.name, b.name); });
  return true;
}

#if HAS_TINFL
// Raw DEFLATE from the archive into `out`. *err == nullptr: cancelled.
static bool cbzInflate(ByteSrc &in, uint8_t *out, uint32_t outLen, const char **err) {
  tinfl_decompressor *t =
      (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
  if (!t) { *err = "Out of PSRAM"; return false; }
  tinfl_init(t);
  size_t done = 0, have = 0, at = 0;
  bool ok = false;
  *err = "Bad compressed page";
  for (;;) {
    if (at == have && in.pos < in.len) {
      have = min((size_t)IO_BUF_SZ, (size_t)(in.len - in.pos));
      at = 0;
      if (!srcRead(in, ioBuf, have)) { *err = "Read error"; break; }
      if (decodeCancelled()) { *err = nullptr; break; }
    }
    size_t inLen = have - at, room = outLen - done;
    const tinfl_status s = tinfl_decompress(
        t, ioBuf + at, &inLen, out, out + done, &room,
        TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF |
            (in.pos < in.len ? TINFL_FLAG_HAS_MORE_INPUT : 0));
    at += inLen;
    done += room;
    if (s == TINFL_STATUS_DONE) { ok = done == outLen; break; }
    if (s != TINFL_STATUS_NEEDS_MORE_INPUT || (at == have && in.pos >= in.len)) break;
  }
  heap_caps_free(t);
  return ok;
}
#endif

// Decodes one page into imgBuf. *err == nullptr: cancelled.
static bool cbzLoad(ByteSrc &zip, const ZipPage &p, const char **err) {
  uint8_t h[30];
  picInfo = {};
  zip.pos = p.lho;
  if (!srcRead(zip, h, sizeof(h)) || rd32(h) != 0x04034B50) { *err = "Bad ZIP entry"; return false; }
  const uint64_t data = (uint64_t)p.lho + 30 + rd16(h + 26) + rd16(h + 28);
  if (data + p.csize > zip.len) { *err = "Truncated archive"; return false; }
  if (p.flags & 1) { *err = "Encrypted page"; return false; }
  ByteSrc part = {zip.fd, nullptr, (uint32_t)data, p.csize, 0};
  if (p.method == 0) return loadPicture(part, err);
#if HAS_TINFL
  if (p.method == 8) {
    if (!p.usize || p.usize > IMG_FILE_MAX) { *err = "Page over 8 MB"; return false; }
    uint8_t *mem = (uint8_t *)heap_caps_malloc(p.usize, MALLOC_CAP_SPIRAM);
    if (!mem) { *err = "Out of PSRAM"; return false; }
    bool ok = cbzInflate(part, mem, p.usize, err);
    if (ok) {
      ByteSrc plain = {-1, mem, 0, p.usize, 0};
      ok = loadPicture(plain, err);
    }
    heap_caps_free(mem);
    return ok;
  }
  *err = "Unsupported compression";
#else
  *err = "Deflated: re-zip as STORE";
#endif
  return false;
}

// ------------------------------------------------------------ page prefetch
// Two slots: the page on screen (`shown`) and the next one, decoded on core 0
// while this one is being read.
static ByteSrc *aheadZip;
static const std::vector<ZipPage> *aheadPages;
static volatile bool aheadBusy;
static bool aheadOk;
static int aheadPage = -1;           // page in (or on its way to) the slot
static Pic aheadPic;

static void aheadTask(void *) {
  ByteSrc zip = *aheadZip;
  const char *err = "";
  jxReduced = false;
  bool ok = cbzLoad(zip, (*aheadPages)[aheadPage], &err);
  // never keep a page that came out smaller only because two were in PSRAM
  if (ok && jxReduced) { imgFree(); ok = false; }
  aheadPic = picTake();
  aheadOk = ok;
  __sync_synchronize();
  aheadBusy = false;
  vTaskDelete(nullptr);
}

static void aheadStart(int page) {
  if (!aheadPages || page < 0 || page >= (int)aheadPages->size() || aheadBusy || aheadPage >= 0) return;
  if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < 1536 * 1024) return;
  aheadPage = page;
  aheadOk = false;
  aheadCancel = false;
  aheadBusy = true;
  decodeBackground = true;
  if (xTaskCreatePinnedToCore(aheadTask, "prefetch", 12288, nullptr, 1, nullptr, 0) != pdPASS) {
    aheadBusy = false;
    decodeBackground = false;
    aheadPage = -1;
  }
}

// Stops the task and empties the slot. Safe to call at any time.
static void aheadDrop() {
  aheadCancel = true;
  while (aheadBusy) { pollInput(); delay(5); }       // boot combo stays live
  decodeBackground = false;
  heap_caps_free(aheadPic.px);
  aheadPic = {};
  aheadPage = -1;
}

// Page `page` from the slot into imgBuf. 1 = got it, 0 = decode it now,
// -1 = cancelled with Circle / Square while waiting.
static int aheadUse(int page) {
  if (aheadPage != page) { aheadDrop(); return 0; }
  if (aheadBusy) message("Loading page...");
  while (aheadBusy) {
    if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) { aheadDrop(); return -1; }
    delay(5);
  }
  int got = 0;
  if (aheadOk) {
    imgBuf = aheadPic.px;
    imgW = aheadPic.w;
    imgH = aheadPic.h;
    imgFullW = aheadPic.fullW;
    imgFullH = aheadPic.fullH;
    aheadPic = {};
    got = 1;
  }
  aheadDrop();
  return got;
}

// Pages of a ZIP in the zoom viewer, from `page`. key != 0: a comic, whose page
// is remembered.
static void showPages(const std::string &path, const char *name, ByteSrc &zip,
                      const std::vector<ZipPage> &pages, int page, uint64_t key) {
  const int n = pages.size();
  imgInfo = false;
  aheadZip = &zip;
  aheadPages = &pages;
  while (!usbLost(path)) {
    char wait[32];
    snprintf(wait, sizeof(wait), "%d / %d", page + 1, n);
    const char *err = "";
    const int ready = aheadUse(page);
    if (ready < 0) break;
    PlayResult r;
    bool ok = ready == 1;
    if (!ok) {
      message("Loading page", wait);
      ok = cbzLoad(zip, pages[page], &err);
    }
    if (ok) {
      if (key) live = {L_CBZ, key, (uint32_t)page, 0, false};    // only pages that were shown
      r = imgShow(path, name, page, n);
    } else {
      if (!err) break;                                  // cancelled
      picError(std::string("Page ") + wait, err);
      uint16_t k = 0;
      while (!(k & (PAD_CIRCLE | PAD_SQUARE | PAD_R1 | PAD_L1)) && !usbLost(path)) k = waitMs(100);
      r = (k & PAD_R1) && page + 1 < n ? PLAY_NEXT : (k & PAD_L1) && page > 0 ? PLAY_PREV
        : (k & (PAD_R1 | PAD_L1)) ? PLAY_CONTINUE : PLAY_STOP;
    }
    if (r == PLAY_STOP) break;
    if (r == PLAY_NEXT) page++;
    if (r == PLAY_PREV) page--;
    if (r == PLAY_JUMP) page = jumpPage;
  }
  aheadDrop();                       // before the caller closes the file
  aheadPages = nullptr;
}

static void viewComic(const std::string &path, const char *name) {
  message("Opening comic...");
  const int fd = ::open(path.c_str(), O_RDONLY);
  const off_t sz = fd >= 0 ? lseek(fd, 0, SEEK_END) : -1;
  ByteSrc zip = {fd, nullptr, 0, sz > 0 ? (uint32_t)sz : 0, 0};
  std::vector<ZipPage> pages;                // read once, kept while open
  const char *err = "Cannot open file";
  if (sz <= 0 || !cbzList(zip, pages, &err)) {
    if (fd >= 0) ::close(fd);
    message("Cannot read comic", err);
    waitMs(2500);
    return;
  }
  const uint64_t key = resumeKey(path, fileSizeOf(path));
  const ResumeEntry *saved = ringFind(key);
  const int n = pages.size();
  const int page = saved ? (int)min(saved->pageIndex, (uint32_t)(n - 1)) : 0;
  showPages(path, name, zip, pages, page, key);
  saveLive();
  ::close(fd);
}

// ------------------------------------------------------------- text reader
// The file stays on the drive. Only an index of line starts (4 bytes per line)
// is kept in PSRAM, built 32 KB at a time while the first page is already shown.
// HTML is additionally stripped into a PSRAM buffer, in the same small steps.
static uint8_t txtWin[TXT_WIN] __attribute__((aligned(4)));
static uint16_t txtXl[TXT_XL];       // one line as screen cells, logical order
static bool txtRtl, txtArabic;       // the line in txtXl: direction, 8x16 font
static bool txtWrapPref = true, txtWrap = true, txtBars = true;
static int txtTheme = 0;
static uint8_t txtSize = 0;          // 0 S, 1 M, 2 L; kept in NVS
static int txtShownImage = -1;       // first inline picture on screen
static Thumb thumbs[THUMB_SLOTS];
static uint32_t thumbClock;

// cell sizes per text size: Latin, then Arabic
static const uint8_t TXT_W[2][3] = {{6, 9, 12}, {8, 10, 16}};
static const uint8_t TXT_H[2][3] = {{12, 18, 24}, {16, 20, 32}};
static const uint8_t TXT_GAP[3] = {3, 4, 5};
#define TXT_MARGIN 8

// ---------------------------------------------------------------- HTML strip
enum { H_TEXT, H_OPEN, H_NAME, H_ATTR, H_BANG, H_COMMENT, H_ENTITY, H_RAW };

static void htmlOut(TextDoc &d, uint8_t c) {
  if (d.outLen < d.memCap) d.mem[d.outLen++] = c;
  else d.cut = true;
}

// Ends the line until `want` newlines are at the end of the output.
static void htmlBreak(TextDoc &d, int want) {
  HtmlStrip &h = d.html;
  while (h.newlines < want) { htmlOut(d, '\n'); h.newlines++; }
  h.space = false;
}

static void htmlChar(TextDoc &d, uint8_t c) {
  HtmlStrip &h = d.html;
  if (h.space && !h.newlines && !h.glue) htmlOut(d, ' ');
  h.space = h.glue = false;
  if (h.chapter) {                   // first text of a spine item
    h.chapter = false;
    if (!d.outLen || d.mem[d.outLen - 1] != HTML_HEADING) htmlOut(d, HTML_CHAPTER);
  }
  htmlOut(d, c);
  h.newlines = 0;
}

static void htmlSource(TextDoc &d, uint8_t c) {      // text between tags
  HtmlStrip &h = d.html;
  if (h.pre) {
    if (c == '\n') { htmlOut(d, '\n'); if (h.newlines < 2) h.newlines++; }
    else if (c != '\r') htmlChar(d, c);
  } else if (c == ' ' || c == '\n' || c == '\r' || c == '\t') {
    h.space = true;
  } else if (c >= 32) {
    htmlChar(d, c);
  }
}

static void htmlCodepoint(TextDoc &d, uint32_t cp) {
  if (cp == ' ' || cp == 0xA0) { htmlChar(d, ' '); return; }
  if (cp < 32 || cp > 0x10FFFF) return;
  if (cp < 0x80) { htmlChar(d, cp); return; }
  if (cp < 0x800) htmlChar(d, 0xC0 | (cp >> 6));
  else {
    if (cp < 0x10000) htmlChar(d, 0xE0 | (cp >> 12));
    else { htmlChar(d, 0xF0 | (cp >> 18)); htmlChar(d, 0x80 | ((cp >> 12) & 63)); }
    htmlChar(d, 0x80 | ((cp >> 6) & 63));
  }
  htmlChar(d, 0x80 | (cp & 63));
}

// `semi` false: what followed '&' was not an entity after all.
static void htmlEntity(TextDoc &d, bool semi) {
  HtmlStrip &h = d.html;
  h.ent[h.entLen] = 0;
  static const struct { const char *name; uint16_t cp; } named[] = {
      {"amp", '&'}, {"lt", '<'}, {"gt", '>'}, {"quot", '"'}, {"apos", '\''},
      {"nbsp", 0xA0}, {"mdash", 0x2014}, {"ndash", 0x2013}, {"hellip", 0x2026},
      {"lsquo", 0x2018}, {"rsquo", 0x2019}, {"ldquo", 0x201C}, {"rdquo", 0x201D},
      {"laquo", 0xAB}, {"raquo", 0xBB}};
  if (semi) {
    if (h.ent[0] == '#') {
      const bool hex = h.ent[1] == 'x' || h.ent[1] == 'X';
      const uint32_t cp = strtoul(h.ent + (hex ? 2 : 1), nullptr, hex ? 16 : 10);
      if (cp) { htmlCodepoint(d, cp); return; }
    }
    for (const auto &e : named)
      if (!strcmp(h.ent, e.name)) { htmlCodepoint(d, e.cp); return; }
  }
  htmlChar(d, '&');
  for (int i = 0; i < h.entLen; i++) htmlChar(d, h.ent[i]);
  if (semi) htmlChar(d, ';');
}

static std::string xmlAttr(const char *a, const char *e, const char *key);
static std::string epubPath(const std::string &base, const std::string &href);
static int zipFind(const std::vector<ZipPage> &files, const std::string &name);

// EPUB <img src> or SVG <image href>: a picture line if the file is in the book
// and can be decoded, else "[Image: file]".
static void htmlImage(TextDoc &d) {
  HtmlStrip &h = d.html;
  const char *a = h.attr, *e = h.attr + h.attrLen;
  std::string src = xmlAttr(a, e, "src");
  if (src.empty()) src = xmlAttr(a, e, "xlink:href");
  if (src.empty()) src = xmlAttr(a, e, "href");
  if (src.empty()) return;
  const bool data = src.compare(0, 5, "data:") == 0;
  const std::string path = data ? std::string() : epubPath(d.book->base, src);
  const int file = data ? -1 : zipFind(d.book->files, path);
  const char *p = path.c_str();
  htmlBreak(d, 1);
  if (file >= 0 && kindOf(p) == K_IMG && !hasExt(p, ".gif") &&
      d.book->images.size() < 2000) {
    if (d.outLen && (d.mem[d.outLen - 1] == HTML_HEADING || d.mem[d.outLen - 1] == HTML_CHAPTER))
      htmlOut(d, '\n');
    if (h.chapter) { h.chapter = false; htmlOut(d, HTML_CHAPTER); htmlOut(d, '\n'); }
    std::string alt = xmlAttr(a, e, "alt");
    if (alt.size() > 120) {
      size_t cutAt = 120;
      while (cutAt && ((uint8_t)alt[cutAt] & 0xC0) == 0x80) cutAt--;
      alt.resize(cutAt);
    }
    char num[12];
    snprintf(num, sizeof(num), "%u", (unsigned)d.book->images.size());
    d.book->images.push_back({file, alt, 0, 0, false});
    htmlOut(d, HTML_IMAGE);
    for (const char *q = num; *q; q++) htmlOut(d, *q);
    h.newlines = 0;
    h.space = false;
  } else {
    const std::string leaf = data ? "embedded" : path.substr(path.rfind('/') + 1);
    for (const char *q = "[Image: "; *q; q++) htmlChar(d, *q);
    for (const char ch : leaf)
      if ((uint8_t)ch >= 32) htmlChar(d, ch);
    htmlChar(d, ']');
  }
  htmlBreak(d, 1);
}

static void htmlTag(TextDoc &d) {
  HtmlStrip &h = d.html;
  h.name[h.nameLen] = 0;
  const bool close = h.name[0] == '/';
  const char *t = h.name + (close ? 1 : 0);
  auto is = [t](const char *x) { return !strcmp(t, x); };
  h.state = H_TEXT;
  if (!close && h.last != '/') {
    const char *raw = is("script") ? "script" : is("style") ? "style" : is("title") ? "title"
 : nullptr;
    if (raw) { h.raw = raw; h.match = 0; h.state = H_RAW; return; }
  }
  if (h.epub && is("svg")) {
    if (close) { if (h.svg) h.svg--; }
    else if (h.last != '/' && h.svg < 200) h.svg++;
  } else if (h.epub && !close && (is("img") || is("image"))) {
    htmlImage(d);
  } else if (is("br")) {
    if (h.newlines < 2) { htmlOut(d, '\n'); h.newlines++; }
    h.space = false;
  } else if (is("p")) {
    htmlBreak(d, 2);
  } else if (t[0] == 'h' && t[1] >= '1' && t[1] <= '6' && !t[2]) {
    htmlBreak(d, close ? 1 : 2);
    if (!close && t[1] <= '3') {
      htmlOut(d, HTML_HEADING);
      h.newlines = 0;
      h.glue = true;                 // no space between marker and title
    }
  } else if (is("li")) {
    htmlBreak(d, 1);
    if (!close) { htmlChar(d, '-'); h.space = true; }
  } else if (is("pre")) {
    htmlBreak(d, 1);
    h.pre = !close;
  } else if (is("div") || is("tr") || is("ul") || is("ol") || is("table") || is("hr") ||
             is("blockquote") || is("section") || is("article") || is("body")) {
    htmlBreak(d, 1);
  }
}

static void htmlByte(TextDoc &d, uint8_t c) {
  HtmlStrip &h = d.html;
  switch (h.state) {
    case H_TEXT:
      if (c == '<') h.state = H_OPEN;
      else if (h.svg) break;           // vector text is not part of the page
      else if (c == '&') { h.state = H_ENTITY; h.entLen = 0; }
      else htmlSource(d, c);
      break;
    case H_OPEN:
      if (c == '!' || c == '?') { h.state = H_BANG; h.dashes = 0; h.match = c; }
      else if (c == '/' || isalpha(c)) {
        h.name[0] = tolower(c);
        h.nameLen = 1;
        h.last = 0;
        h.quote = 0;
        h.attrLen = 0;
        h.state = H_NAME;
      } else {                       // a literal '<'
        h.state = H_TEXT;
        htmlChar(d, '<');
        htmlByte(d, c);
      }
      break;
    case H_NAME:
      if (isalnum(c)) { if (h.nameLen < sizeof(h.name) - 1) h.name[h.nameLen++] = tolower(c); }
      else if (c == '>') htmlTag(d);
      else { h.state = H_ATTR; h.last = c; }
      break;
    case H_ATTR:
      if (h.epub && h.attrLen < sizeof(h.attr) &&
          ((h.nameLen == 3 && !memcmp(h.name, "img", 3)) ||
           (h.nameLen == 5 && !memcmp(h.name, "image", 5))))
        h.attr[h.attrLen++] = c;
      if (h.quote) { if (c == h.quote) h.quote = 0; }
      else if (c == '>') htmlTag(d);
      else {
        if (c == '"' || c == '\'') { if (h.last == '=') h.quote = c; }
        if (c > ' ') h.last = c;
      }
      break;
    case H_BANG:                     // <!-- comment -->, or <!DOCTYPE>, <?xml?>
      if (h.match == '!' && c == '-' && h.dashes < 2) {
        if (++h.dashes == 2) { h.state = H_COMMENT; h.dashes = 0; }
      } else {
        h.match = 0;
        if (c == '>') h.state = H_TEXT;
      }
      break;
    case H_COMMENT:
      if (c == '-') { if (h.dashes < 2) h.dashes++; }
      else { if (c == '>' && h.dashes == 2) h.state = H_TEXT; h.dashes = 0; }
      break;
    case H_ENTITY:
      if (c == ';') { h.state = H_TEXT; htmlEntity(d, true); }
      else if ((isalnum(c) || c == '#') && h.entLen < sizeof(h.ent) - 1) h.ent[h.entLen++] = c;
      else { h.state = H_TEXT; htmlEntity(d, false); htmlByte(d, c); }
      break;
    case H_RAW: {                    // wait for </script> and friends
      const int rawLen = strlen(h.raw);
      if (h.match == 0) h.match = c == '<';
      else if (h.match == 1) h.match = c == '/' ? 2 : c == '<';
      else if (tolower(c) == h.raw[h.match - 2]) {
        if (++h.match == rawLen + 2) {
          h.name[0] = '/';
          strcpy(h.name + 1, h.raw);
          h.nameLen = rawLen + 1;
          h.quote = h.last = 0;
          h.state = H_ATTR;
        }
      } else h.match = c == '<';
      break;
    }
  }
}

// --------------------------------------------------------------------- epub
// Every entry of the ZIP central directory. The archive is only ever read.
static bool zipDir(ByteSrc &zip, std::vector<ZipPage> &files) {
  const uint32_t tail = min(zip.len, (uint32_t)(65535 + 22));
  if (tail < 22) return false;
  uint8_t *buf = (uint8_t *)heap_caps_malloc(tail, MALLOC_CAP_SPIRAM);
  if (!buf) return false;
  uint32_t dirAt = 0, dirLen = 0, count = 0;
  zip.pos = zip.len - tail;
  if (srcRead(zip, buf, tail))
    for (int32_t i = tail - 22; i >= 0; i--) {
      if (rd32(buf + i) != 0x06054B50) continue;
      count = rd16(buf + i + 10);
      dirLen = rd32(buf + i + 12);
      dirAt = rd32(buf + i + 16);
      break;
    }
  heap_caps_free(buf);
  if (!dirLen || dirLen > CBZ_DIR_MAX || dirAt > zip.len || dirLen > zip.len - dirAt) return false;
  uint8_t *dir = (uint8_t *)heap_caps_malloc(dirLen, MALLOC_CAP_SPIRAM);
  if (!dir) return false;
  zip.pos = dirAt;
  const bool ok = srcRead(zip, dir, dirLen);
  for (uint32_t at = 0, i = 0; ok && i < count && at + 46 <= dirLen; i++) {
    const uint8_t *h = dir + at;
    const uint32_t nameLen = rd16(h + 28);
    if (rd32(h) != 0x02014B50 || at + 46 + nameLen > dirLen) break;
    ZipPage p;
    p.name.assign((const char *)h + 46, nameLen);
    p.flags = rd16(h + 8);
    p.method = rd16(h + 10);
    p.csize = rd32(h + 20);
    p.usize = rd32(h + 24);
    p.lho = rd32(h + 42);
    at += 46 + nameLen + rd16(h + 30) + rd16(h + 32);
    files.push_back(p);
    if (files.size() >= EPUB_FILES_MAX) break;
  }
  heap_caps_free(dir);
  return !files.empty();
}

// One entry inflated into PSRAM with a 0 after it, or null. The caller frees it.
// No buttons are polled here, so background indexing never swallows a press.
static uint8_t *zipEntry(int fd, uint32_t fileLen, const ZipPage &p) {
  ByteSrc zip = {fd, nullptr, 0, fileLen, p.lho};
  uint8_t h[30];
  if ((p.flags & 1) || p.usize > EPUB_ITEM_MAX || p.csize > EPUB_ITEM_MAX ||
      !srcRead(zip, h, sizeof(h)) || rd32(h) != 0x04034B50) return nullptr;
  zip.pos = p.lho + 30 + rd16(h + 26) + rd16(h + 28);
  uint8_t *out = (uint8_t *)heap_caps_malloc(p.usize + 1, MALLOC_CAP_SPIRAM);
  if (!out) return nullptr;
  bool ok = false;
  if (p.method == 0) {
    ok = p.csize == p.usize && srcRead(zip, out, p.usize);
  }
#if HAS_TINFL
  else if (p.method == 8 && p.csize) {
    uint8_t *packed = (uint8_t *)heap_caps_malloc(p.csize, MALLOC_CAP_SPIRAM);
    tinfl_decompressor *t =
        (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
    if (packed && t && srcRead(zip, packed, p.csize)) {
      tinfl_init(t);
      size_t in = p.csize, got = p.usize;
      ok = tinfl_decompress(t, packed, &in, out, out, &got,
                            TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF) == TINFL_STATUS_DONE &&
           got == p.usize;
    }
    heap_caps_free(t);
    heap_caps_free(packed);
  }
#endif
  if (!ok) { heap_caps_free(out); return nullptr; }
  out[p.usize] = 0;
  return out;
}

// Next element in an XML text: its name without a namespace prefix, and where
// its attributes lie. Comments and declarations are skipped.
static bool xmlNext(const char *&p, std::string &name, const char *&a, const char *&e) {
  while ((p = strchr(p, '<'))) {
    p++;
    if (!strncmp(p, "!--", 3)) {
      if (!(p = strstr(p + 3, "-->"))) return false;
      continue;
    }
    if (*p == '/' || *p == '!' || *p == '?') continue;
    const char *q = p;
    while (*q && *q != '>' && *q != '/' && (uint8_t)*q > ' ') {
      if (*q == ':') p = q + 1;
      q++;
    }
    name.assign(p, q - p);
    a = q;
    for (char quote = 0; *q && (quote || *q != '>'); q++) {
      if (quote) { if (*q == quote) quote = 0; }
      else if (*q == '"' || *q == '\'') quote = *q;
    }
    e = q;
    p = q;
    return true;
  }
  return false;
}

static std::string xmlAttr(const char *a, const char *e, const char *key) {
  while (a < e) {
    while (a < e && ((uint8_t)*a <= ' ' || *a == '/')) a++;
    const char *n = a;
    while (a < e && *a != '=' && (uint8_t)*a > ' ') a++;
    const size_t len = a - n;
    while (a < e && *a != '"' && *a != '\'') a++;
    if (a >= e) break;
    const char quote = *a++, *v = a;
    while (a < e && *a != quote) a++;
    if (len == strlen(key) && !memcmp(n, key, len)) {
      std::string out(v, a - v);
      for (size_t i = 0; (i = out.find("&amp;", i)) != std::string::npos; i++) out.erase(i + 1, 4);
      return out;
    }
    a++;
  }
  return "";
}

// An href relative to `base` ("OEBPS/") as the name of a ZIP entry.
static std::string epubPath(const std::string &base, const std::string &href) {
  std::string all = base, out;
  for (size_t i = 0; i < href.size() && href[i] != '#'; i++) {
    if (href[i] == '%' && i + 2 < href.size() && isxdigit((uint8_t)href[i + 1]) &&
        isxdigit((uint8_t)href[i + 2])) {
      const char hex[3] = {href[i + 1], href[i + 2], 0};
      all += (char)strtoul(hex, nullptr, 16);
      i += 2;
    } else {
      all += href[i];
    }
  }
  for (size_t from = 0; from <= all.size();) {
    size_t to = all.find('/', from);
    if (to == std::string::npos) to = all.size();
    const std::string part = all.substr(from, to - from);
    if (part == "..") {
      const size_t slash = out.rfind('/');
      out.resize(slash == std::string::npos ? 0 : slash);
    } else if (!part.empty() && part != ".") {
      if (!out.empty()) out += '/';
      out += part;
    }
    from = to + 1;
  }
  return out;
}

static int zipFind(const std::vector<ZipPage> &files, const std::string &name) {
  for (size_t i = 0; i < files.size(); i++)
    if (files[i].name == name) return i;
  return -1;
}

// Fills the spine (reading order). `total` = bytes of all chapters.
static bool epubOpen(int fd, uint32_t len, EpubBook &b, uint32_t &total, const char **err) {
  ByteSrc zip = {fd, nullptr, 0, len, 0};
  *err = "Not an EPUB (bad ZIP)";
  if (!zipDir(zip, b.files)) return false;
  std::string opf, name;
  const char *a, *e;
  int at = zipFind(b.files, "META-INF/container.xml");
  uint8_t *xml = at >= 0 ? zipEntry(fd, len, b.files[at]) : nullptr;
  if (xml) {
    for (const char *p = (const char *)xml; opf.empty() && xmlNext(p, name, a, e);)
      if (name == "rootfile") opf = xmlAttr(a, e, "full-path");
    heap_caps_free(xml);
  }
  at = opf.empty() ? -1 : zipFind(b.files, epubPath("", opf));
  xml = at >= 0 ? zipEntry(fd, len, b.files[at]) : nullptr;
  if (xml) {
    const std::string base = opf.substr(0, opf.rfind('/') + 1);   // npos + 1 == 0
    std::vector<std::pair<std::string, int>> items;               // id, entry
    std::vector<std::string> order;
    for (const char *p = (const char *)xml; xmlNext(p, name, a, e);) {
      if (name == "item" && xmlAttr(a, e, "media-type").find("html") != std::string::npos) {
        const int i = zipFind(b.files, epubPath(base, xmlAttr(a, e, "href")));
        if (i >= 0) items.push_back({xmlAttr(a, e, "id"), i});
      } else if (name == "itemref") {
        order.push_back(xmlAttr(a, e, "idref"));
      }
    }
    heap_caps_free(xml);
    for (const std::string &id : order)
      for (const auto &it : items)
        if (it.first == id) { b.spine.push_back(it.second); break; }
  }
  if (b.spine.empty()) {             // no usable package: chapters by name
    for (size_t i = 0; i < b.files.size(); i++) {
      const char *n = b.files[i].name.c_str();
      if (hasExt(n, ".xhtml") || hasExt(n, ".html") || hasExt(n, ".htm")) b.spine.push_back(i);
    }
    std::sort(b.spine.begin(), b.spine.end(), [&b](int x, int y) {
      return naturalLess(b.files[x].name, b.files[y].name);
    });
  }
  *err = "No chapters found";
  if (b.spine.empty()) return false;
  uint64_t sum = 0;
  for (int i : b.spine) sum += b.files[i].usize;
  total = min(sum, (uint64_t)HTML_MAX);
  return true;
}

// Strips the next spine item into d.mem.
static void epubStep(TextDoc &d) {
  if (d.srcPos < d.srcLen) {
    const ZipPage &p = d.book->files[d.book->spine[d.srcPos]];
    uint8_t *text = zipEntry(d.fd, d.bytes, p);
    HtmlStrip &h = d.html;
    h.state = H_TEXT;                // nothing carries over from the last item
    h.pre = h.glue = h.space = false;
    h.svg = 0;
    d.book->base = p.name.substr(0, p.name.rfind('/') + 1);   // npos + 1 == 0
    h.epub = h.chapter = true;
    htmlBreak(d, 2);
    if (text) {
      uint32_t i = p.usize >= 3 && !memcmp(text, "\xEF\xBB\xBF", 3) ? 3 : 0;
      for (; i < p.usize && !d.cut; i++) htmlByte(d, text[i]);
      if (h.state == H_ENTITY) htmlEntity(d, false);
      heap_caps_free(text);
    } else {
      for (const char *m = "[Chapter could not be read]"; *m; m++) htmlChar(d, *m);
    }
    d.srcPos++;
  }
  if (d.srcPos >= d.srcLen || d.cut) d.srcDone = true;
}

// Strips one more block of the source file into d.mem.
static void htmlStep(TextDoc &d) {
  if (d.book) { epubStep(d); return; }
  const size_t want = min((uint32_t)IO_BUF_SZ, d.srcLen - d.srcPos);
  ssize_t r = 0;
  if (want) {
    r = -1;
    if (lseek(d.fd, d.srcPos, SEEK_SET) >= 0) r = ::read(d.fd, ioBuf, want);
    if (r <= 0) { d.bad = d.srcDone = true; return; }
  }
  for (ssize_t i = 0; i < r && !d.cut; i++) htmlByte(d, ioBuf[i]);
  d.srcPos += r;
  if (d.srcPos >= d.srcLen || d.cut) {
    if (d.html.state == H_ENTITY) htmlEntity(d, false);
    d.srcDone = true;
  }
}

// --------------------------------------------------------------- line index
static uint32_t txtAvail(const TextDoc &d) {     // lines that are complete
  return d.done ? d.n : (d.n ? d.n - 1 : 0);
}

static void txtIndexStep(TextDoc &d) {
  if (d.done) return;
  const uint8_t *chunk = ioBuf;
  ssize_t r = -1;
  if (d.mem) {
    if (d.scanned == d.outLen && !d.srcDone) htmlStep(d);
    d.size = d.outLen;
    chunk = d.mem + d.scanned;
    r = min((uint32_t)IO_BUF_SZ, d.outLen - d.scanned);
    if (!r) {
      if (d.srcDone) { d.done = true; d.full = d.cut; }
      return;
    }
  } else {
    const size_t want = min((uint32_t)IO_BUF_SZ, d.size - d.scanned);
    if (lseek(d.fd, d.scanned, SEEK_SET) >= 0) r = ::read(d.fd, ioBuf, want);
    if (r <= 0) {
      d.bad = d.done = true;
      d.size = d.scanned;
      return;
    }
  }
  for (ssize_t i = 0; i < r; i++) {
    const uint8_t c = chunk[i];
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
  if (d.scanned >= d.size && (!d.mem || d.srcDone)) { d.done = true; d.full = d.cut; }
}

static unsigned txtIndexed(const TextDoc &d) {   // percent of the source read
  if (d.mem) return d.srcLen ? (unsigned)((uint64_t)d.srcPos * 100 / d.srcLen) : 100;
  return d.size ? (unsigned)((uint64_t)d.scanned * 100 / d.size) : 100;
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
      snprintf(pct, sizeof(pct), "%u%%   O: cancel", txtIndexed(d));
      message("Indexing...", pct);
    }
    delay(1);
  }
  return true;
}

static const uint8_t *txtBytes(TextDoc &d, uint32_t off, uint32_t len) {
  if (d.mem) return d.mem + off;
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

static uint32_t txtLineLen(const TextDoc &d, uint32_t i) {
  const uint32_t from = d.off[i], to = i + 1 < d.n ? d.off[i + 1] : d.size;
  return min(to - from, (uint32_t)(TXT_SEG + 3));
}

// Line i as screen cells in txtXl; returns their number and sets txtRtl and
// txtArabic. Tabs are expanded, common UTF-8 punctuation is converted, Arabic
// is shaped, other non-ASCII shows as '?'.
static int txtExpand(TextDoc &d, uint32_t i) {
  txtRtl = txtArabic = false;
  if (i >= d.n) return 0;
  if (d.book && d.mem[d.off[i]] == HTML_IMAGE) return 0;
  const uint32_t len = txtLineLen(d, i);
  const uint8_t *p = txtBytes(d, d.off[i], len);
  if (!p) { d.bad = true; return 0; }
  int o = 0;
  bool arabic = false;
  for (uint32_t k = d.mem && len && (p[0] == HTML_HEADING || p[0] == HTML_CHAPTER) ? 1 : 0; k < len && o < TXT_XL - 5;) {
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
      if (arIsSkipped(cp)) continue;
      if (cp == 0x0671) cp = 0x0627;           // alef wasla
      if (arIsSupported(cp)) { txtXl[o++] = cp; arabic = true; }
      else if (cp == 0x2018 || cp == 0x2019) txtXl[o++] = '\'';
      else if (cp == 0x201C || cp == 0x201D) txtXl[o++] = '"';
      else if (cp == 0x2013 || cp == 0x2014 || cp == 0x2212) txtXl[o++] = '-';
      else if (cp == 0x2022 || cp == 0x00B7) txtXl[o++] = '*';
      else if (cp == 0x00A0) txtXl[o++] = ' ';
      else if (cp == 0x2026) { txtXl[o++] = '.'; txtXl[o++] = '.'; txtXl[o++] = '.'; }
      else txtXl[o++] = '?';
    }
  }
  if (arabic) {
    o = arShape(txtXl, o);
    txtArabic = true;
    txtRtl = arBaseRtl(txtXl, o);
  }
  return o;
}

// ------------------------------------------------------------------- layout
static int txtColsNow() { return (SCR_W - 2 * TXT_MARGIN) / TXT_W[txtArabic][txtSize]; }
static int txtRowH() { return TXT_H[txtArabic][txtSize] + TXT_GAP[txtSize]; }
// an empty line in a book is a paragraph break: half height
static int txtLineH(const TextDoc &d, int len) { return d.mem && !len ? txtRowH() / 2 : txtRowH(); }

// The picture on line i, or -1.
static int imageAt(const TextDoc &d, uint32_t i) {
  if (!d.book || i >= d.n) return -1;
  const uint32_t at = d.off[i];
  if (at >= d.outLen || d.mem[at] != HTML_IMAGE) return -1;
  uint32_t v = 0;
  for (uint32_t k = at + 1; k < d.outLen && isdigit(d.mem[k]) && v < 100000; k++)
    v = v * 10 + d.mem[k] - '0';
  return v < d.book->images.size() ? (int)v : -1;
}

static void thumbFree() {
  for (Thumb &t : thumbs) {
    heap_caps_free(t.px);
    t = {};
  }
}

// Pixels of a picture's thumbnail, decoding it if needed. null: cannot be shown.
static const uint16_t *thumbGet(TextDoc &d, int n) {
  EpubImage &im = d.book->images[n];
  if (im.bad) return nullptr;
  Thumb *slot = &thumbs[0];
  for (Thumb &t : thumbs) {
    if (t.px && t.image == n) { t.used = ++thumbClock; return t.px; }
    if (!t.px) slot = &t;
    else if (slot->px && t.used < slot->used) slot = &t;
  }
  if (keptKeys & (PAD_CIRCLE | PAD_SQUARE)) return nullptr;     // leaving
  gfx->setTextSize(1);
  gfx->setTextColor(C_WHITE);
  curDirect();
  gfx->fillRect(0, SCR_H - 12, 110, 12, C_NAVY);
  gfx->setCursor(4, SCR_H - 10);
  gfx->print("Loading image...");
  ByteSrc zip = {d.fd, nullptr, 0, d.bytes, 0};
  const char *err = "";
  if (!cbzLoad(zip, d.book->files[im.file], &err)) {
    if (err) im.bad = true;          // null: cancelled, try again another time
    return nullptr;
  }
  int w, h;
  uint16_t *px = shrinkPic(imgBuf, imgW, imgH, THUMB_W, THUMB_H, w, h);
  imgFree();
  if (!px) { im.bad = true; return nullptr; }
  im.w = w;
  im.h = h;
  heap_caps_free(slot->px);
  *slot = {n, px, ++thumbClock};
  return px;
}

// Height of picture n's block, caption included; 0 = show it as text.
static int imageH(TextDoc &d, int n) {
  EpubImage &im = d.book->images[n];
  if (!im.h && !im.bad) thumbGet(d, n);
  return im.h && !im.bad ? im.h + 8 + (im.alt.empty() ? 0 : 18) : 0;
}

// One wrapped row of txtXl: returns where it ends, `next` = start of the next.
static int txtBreak(int len, int start, int &next) {
  const int cols = txtColsNow();
  if (len - start <= cols) return next = len;
  for (int i = start + cols; i > start + cols / 2; i--)
    if (txtXl[i] == ' ') { next = i + 1; return i; }
  return next = start + cols;
}

// Rows of a line; h = pixel height of each.
static int txtRows(TextDoc &d, uint32_t line, int &h) {
  const int img = imageAt(d, line);
  if (img >= 0) {
    h = imageH(d, img);
    if (!h) h = TXT_H[0][txtSize] + TXT_GAP[txtSize];
    return 1;
  }
  const int len = txtExpand(d, line);
  h = txtLineH(d, len);
  if (!txtWrap) return 1;
  int rows = 0, at = 0;
  do { txtBreak(len, at, at); rows++; } while (at < len);
  return rows;
}

static bool txtUp(TextDoc &d, TextPos &p) {
  int h;
  if (p.sub > 0) p.sub--;
  else if (p.line > 0) { p.line--; p.sub = txtRows(d, p.line, h) - 1; }
  else return false;
  return true;
}

// Pixels of text from p to the end of the file, counted no further than limit.
static int txtBelow(TextDoc &d, const TextPos &p, int limit) {
  int h;
  int total = (txtRows(d, p.line, h) - p.sub) * h;
  for (uint32_t l = p.line + 1; total < limit && l < txtAvail(d); l++) {
    const int rows = txtRows(d, l, h);
    total += rows * h;
  }
  return total;
}

// delta is in rows, vis is the height of the text area in pixels.
static void txtScroll(TextDoc &d, TextPos &p, int delta, int vis) {
  int h;
  for (; delta < 0 && txtUp(d, p); delta++) {}
  for (; delta > 0 && txtBelow(d, p, vis + 1) > vis; delta--) {
    if (p.sub + 1 < txtRows(d, p.line, h)) p.sub++;
    else { p.line++; p.sub = 0; }
  }
}

static void txtPage(TextDoc &d, TextPos &p, int dir, int vis) {
  for (int moved = 0; moved < vis - txtRowH();) {
    const TextPos before = p;
    txtScroll(d, p, dir, vis);
    if (p.line == before.line && p.sub == before.sub) break;
    int h;
    txtRows(d, dir > 0 ? before.line : p.line, h);
    // a tall picture further on must not be paged past without being shown
    if (moved && moved + h > vis) { p = before; break; }
    moved += h;
  }
}

// Do not leave empty space below the last line.
static void txtFill(TextDoc &d, TextPos &p, int vis) {
  for (TextPos q = p; txtUp(d, q) && txtBelow(d, q, vis + 1) <= vis;) p = q;
}

// ----------------------------------------------------------------- chapters
// true if line i marks a chapter; `at` receives the line to jump to.
static bool txtHeading(TextDoc &d, uint32_t i, bool md, uint32_t &at) {
  const uint32_t len = txtLineLen(d, i);
  const uint8_t *p = txtBytes(d, d.off[i], len);
  if (!p || !len) return false;
  at = i;
  if ((d.mem && (p[0] == HTML_HEADING || p[0] == HTML_CHAPTER)) || (md && p[0] == '#')) return true;
  if (len < 3 || memcmp(p, "===", 3)) return false;
  for (uint32_t k = 3; k < len; k++)
    if (p[k] != '=' && p[k] != '\r' && p[k] != '\n') return true;     // === Title ===
  if (i) {                             // a row of '=' underlines the line above
    const uint32_t above = txtLineLen(d, i - 1);
    const uint8_t *q = txtBytes(d, d.off[i - 1], above);
    for (uint32_t k = 0; q && k < above; k++)
      if (q[k] > ' ') { at = i - 1; break; }
  }
  return true;
}

// The next (dir 1) or previous (dir -1) chapter from `from`. false = none.
static bool txtChapter(TextDoc &d, uint32_t from, int dir, bool md, uint32_t &target) {
  int64_t i = dir > 0 ? (int64_t)from + 1 : (int64_t)from;
  for (uint32_t n = 0;; i += dir, n++) {
    if (i < 0) return false;
    if (i >= (int64_t)txtAvail(d)) {
      if (dir < 0 || d.done || !txtEnsure(d, i) || i >= (int64_t)txtAvail(d)) return false;
    }
    if (txtHeading(d, i, md, target) && (dir > 0 ? target > from : target < from)) return true;
    if (n % 256 == 255) {
      if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) return false;
      delay(1);
    }
  }
}

// ------------------------------------------------------------------ drawing
// One pixel of extra stroke for the light theme, skipped where it would close a
// one-pixel gap (so "m", Arabic loops and teeth stay open).
static inline uint16_t boldRow(uint16_t v) { return v | ((v >> 1) & (uint16_t)~(v << 1)); }

// `alpha` 0..16 of fg over bg.
static inline uint16_t mix565(uint16_t bg, uint16_t fg, int alpha) {
  const int r = ((bg >> 11) * (16 - alpha) + (fg >> 11) * alpha) >> 4;
  const int g = (((bg >> 5) & 63) * (16 - alpha) + ((fg >> 5) & 63) * alpha) >> 4;
  const int b = ((bg & 31) * (16 - alpha) + (fg & 31) * alpha) >> 4;
  return (r << 11) | (g << 5) | b;
}

// Glyphs at the current text size. Each screen pixel takes the share of the
// font pixels under it, so 1x and 2x are exact and the middle size stays even.
static void cvCells(const Canvas &c, int x, int y, const uint16_t *s, int n, bool arabic,
                    uint16_t color, uint16_t bg, bool bold) {
  const int sw = arabic ? AR_W : FONT_W, sh = arabic ? AR_H : FONT_H;
  const int w = TXT_W[arabic][txtSize], h = TXT_H[arabic][txtSize];
  for (int i = 0; i < n && x < SCR_W; i++, x += w) {
    const uint16_t ch = s[i];
    const uint8_t *g = arabic ? arGlyph(ch) : FONT6X12[(ch >= 32 && ch <= 126 ? ch : '?') - 32];
    uint16_t rows[16];
    for (int r = 0; r < sh; r++) {
      rows[r] = (uint16_t)g[r] << 8;
      if (bold) rows[r] = boldRow(rows[r]);
    }
    for (int dy = 0; dy < h; dy++) {
      const int yy = y + dy - c.y;
      if (yy < 0 || yy >= c.h) continue;
      uint16_t *p = c.px + (size_t)yy * c.w;
      const int y0 = dy * sh, y1 = y0 + sh;              // in 1/h font pixels
      for (int dx = 0; dx < w; dx++) {
        const int xx = x + dx - c.x;
        if (xx < 0 || xx >= c.w) continue;
        const int x0 = dx * sw, x1 = x0 + sw;            // in 1/w font pixels
        int lit = 0;
        for (int fy = y0 / h; fy * h < y1; fy++) {
          const int cover = min(y1, (fy + 1) * h) - max(y0, fy * h);
          for (int fx = x0 / w; fx * w < x1; fx++)
            if (rows[fy] & (0x8000 >> fx)) lit += cover * (min(x1, (fx + 1) * w) - max(x0, fx * w));
        }
        if (lit) p[xx] = mix565(bg, color, lit * 16 / (sw * sh));
      }
    }
  }
}

static bool xlHas(int len, const char *what) {
  for (int i = 0; i < len; i++) {
    int k = 0;
    while (what[k] && i + k < len && txtXl[i + k] == (uint8_t)what[k]) k++;
    if (!what[k]) return true;
  }
  return false;
}

static void txtSizeText(char *out, size_t cap, uint32_t b) {
  if (b < 1024) snprintf(out, cap, "%luB", (unsigned long)b);
  else if (b < 1024 * 1024) snprintf(out, cap, "%.1fK", b / 1024.0f);
  else snprintf(out, cap, "%.1fM", b / 1048576.0f);
}

static int txtArea() { return txtBars ? 204 : SCR_H - 4; }

// Draws one page into fb[0] and sends it in one transfer (no flicker).
// Returns how far the widest visible line can be scrolled sideways.
static int txtImgX, txtImgY, txtImgW, txtImgH;     // the outlined picture

static int txtRender(TextDoc &d, const TextPos &top, int hcol, const char *name) {
  //                                   dark     green    paper
  static const uint16_t bgs[]   = {C_BLACK, C_BLACK, 0xFF9B};
  static const uint16_t fgs[]   = {0xDEFB,  0x47E8,  C_BLACK};
  static const uint16_t heads[] = {C_CYAN,  C_WHITE, C_NAVY};
  static const uint16_t errs[]  = {0xFA8A,  0xFA8A,  0xA000};
  static const uint16_t warns[] = {C_YELLOW, C_YELLOW, 0x8A00};
  static const uint16_t rules[] = {0x31A6,  0x1A43,  0xC618};     // subtle dividers
  const Canvas c = {fb[0], 0, 0, SCR_W, SCR_H, true};   // the reader has its own themes
  const uint16_t bg = bgs[txtTheme], rule = rules[txtTheme];
  cvFill(c, 0, 0, SCR_W, SCR_H, bg);

  const int first = txtBars ? 18 : 2, end = first + txtArea();
  const bool bold = txtTheme == 2;
  const bool md = hasExt(name, ".md"), log = hasExt(name, ".log");
  uint32_t line = top.line, lastEnd = 0;
  int y = first, sub = top.sub, longest = 0;
  bool room = true;
  txtShownImage = -1;
  while (room && line < txtAvail(d)) {
    const int img = imageAt(d, line);
    if (img >= 0) {
      int h = imageH(d, img);
      const EpubImage &im = d.book->images[img];
      if (h) {
        if (y + h > end) break;
        const int x = (SCR_W - im.w) / 2, iy = y + 4;
        const uint16_t *px = thumbGet(d, img);
        if (txtShownImage < 0) {       // the one Cross opens
          txtShownImage = img;
          txtImgX = x; txtImgY = iy; txtImgW = im.w; txtImgH = im.h;
          cvFill(c, x - 3, iy - 3, im.w + 6, im.h + 6, T_ACC);
          cvFill(c, x - 1, iy - 1, im.w + 2, im.h + 2, bg);
        }
        for (int row = 0; px && row < im.h; row++)
          memcpy(c.px + (size_t)(iy + row) * SCR_W + x, px + (size_t)row * im.w, im.w * 2);
        if (!im.alt.empty()) {
          const std::string cap = fitText(im.alt, SCR_W - 2 * TXT_MARGIN, false, 0);
          cvUtf8(c, (SCR_W - textW(cap, false)) / 2, iy + im.h + 3, cap, fgs[txtTheme], false);
        }
      } else {                         // cannot be decoded
        h = TXT_H[0][txtSize] + TXT_GAP[txtSize];
        if (y + h > end) break;
        static const char *what = "[Image]";
        uint16_t cells[8];
        for (int i = 0; i < 7; i++) cells[i] = what[i];
        cvCells(c, TXT_MARGIN, y, cells, 7, false, warns[txtTheme], bg, bold);
      }
      y += h;
      lastEnd = line + 1 < d.n ? d.off[line + 1] : d.size;
      line++;
      sub = 0;
      continue;
    }
    const int len = txtExpand(d, line);
    const int h = txtLineH(d, len), cols = txtColsNow(), cw = TXT_W[txtArabic][txtSize];
    longest = max(longest, len - cols);
    uint16_t color = fgs[txtTheme];
    bool heading = d.mem && d.off[line] < d.outLen && d.mem[d.off[line]] == HTML_HEADING;
    if (heading || (md && len && txtXl[0] == '#')) { color = heads[txtTheme]; heading = true; }
    if (log) {
      if (xlHas(len, "ERR") || xlHas(len, "FAIL") || xlHas(len, "E (")) color = errs[txtTheme];
      else if (xlHas(len, "WARN") || xlHas(len, "W (")) color = warns[txtTheme];
    }
    int at = 0, skip = sub;
    do {
      int from = at, stop;
      if (txtWrap) {
        stop = txtBreak(len, at, at);
      } else {
        from = min(hcol, len);
        stop = min(from + cols, len);
        at = len;
      }
      if (skip > 0) { skip--; continue; }
      if (y + h > end) { room = false; break; }
      int n = stop - from;
      if (d.mem && !len) {
        cvFill(c, SCR_W / 2 - 16, y + h / 2, 32, 1, rule);       // paragraph break
      } else if (!txtArabic) {
        cvCells(c, TXT_MARGIN, y, txtXl + from, n, false, color, bg, bold);
      } else {
        uint16_t out[(SCR_W - 2 * TXT_MARGIN) / 8];
        while (n && txtXl[from + n - 1] == ' ') n--;
        arVisual(txtXl + from, n, txtRtl, out);
        cvCells(c, txtRtl ? SCR_W - TXT_MARGIN - n * cw : TXT_MARGIN, y, out, n, true, color, bg, bold);
      }
      y += h;
      if (heading && at >= len) cvFill(c, TXT_MARGIN, y - 1, SCR_W - 2 * TXT_MARGIN, 1, rule);
    } while (at < len);
    lastEnd = line + 1 < d.n ? d.off[line + 1] : d.size;
    line++;
    sub = 0;
  }
  if (!d.n && d.done) cvGlyphs(c, TXT_MARGIN, first, "(empty file)", fgs[txtTheme]);

  if (txtBars) {
    char size[20], info[TXT_COLS + 1], total[16], bytes[12];
    txtSizeText(bytes, sizeof(bytes), d.bytes);
    snprintf(size, sizeof(size), "%c  %s", "SML"[txtSize], bytes);
    cvFill(c, 0, 0, SCR_W, 16, C_NAVY);
    const int menu = ps2mAlive() ? 42 : 0;             // room for the Menu button
    cvUtf8(c, 4, 0, fitText(name, 302 - menu - (int)strlen(size) * FONT_W, false, 6), C_WHITE, false);
    cvGlyphs(c, SCR_W - 4 - menu - (int)strlen(size) * FONT_W, 2, size, C_WHITE);
    if (menu) {
      cvFill(c, 282, 1, 36, 14, T_SEL);
      cvGlyphs(c, 288, 2, "Menu", C_WHITE);
    }
    snprintf(total, sizeof(total), "%lu%s", (unsigned long)txtAvail(d),
             d.full ? " max" : d.done ? "" : "+");
    unsigned pct = d.size ? (unsigned)((uint64_t)lastEnd * 100 / d.size) : 100;
    if (d.mem && !d.done) pct = pct * txtIndexed(d) / 100;       // estimate
    if (pct > 100) pct = 100;
    snprintf(info, sizeof(info), "L%lu/%s %u%% %s%s",
             (unsigned long)(d.n ? top.line + 1 : 0), total, pct,
             txtWrap ? "" : "H-SCROLL", d.bad ? " READ ERR" : "");
    cvFill(c, 0, SCR_H - 16, SCR_W, 16, C_NAVY);
    cvGlyphs(c, 4, SCR_H - 15, info, C_WHITE);
    const char *keys = txtShownImage >= 0 ? "X:view TRI:size O:exit" : "X:wrap TRI:size R3:color";
    if (strlen(info) + strlen(keys) < TXT_COLS - 2)
      cvGlyphs(c, SCR_W - 4 - (int)strlen(keys) * FONT_W, SCR_H - 15, keys, C_GRAY);
    cvFill(c, 0, SCR_H - 3, SCR_W, 3, T_LINE);                   // reading progress
    cvFill(c, 0, SCR_H - 3, SCR_W * pct / 100, 3, T_ACC);
  }
  panelPush(0, 0, fb[0], SCR_W, SCR_H);
  return longest;
}

// Next text size, keeping the first character on screen on screen.
static void txtResize(TextDoc &d, TextPos &p) {
  int offset = 0;
  if (imageAt(d, p.line) < 0 && p.sub) {
    const int len = txtExpand(d, p.line);
    for (int i = 0; i < p.sub && offset < len; i++) txtBreak(len, offset, offset);
  }
  txtSize = (txtSize + 1) % 3;
  p.sub = 0;
  if (!offset || !txtWrap) return;
  const int len = txtExpand(d, p.line);
  for (int at = 0;;) {
    txtBreak(len, at, at);
    if (at > offset || at >= len) break;
    p.sub++;
  }
}

// The pictures inside an .epub, in the zoom viewer, starting at entry `file`.
static void epubImages(const std::string &path, const char *name, TextDoc &d, int file) {
  ByteSrc zip = {d.fd, nullptr, 0, d.bytes, 0};
  std::vector<ZipPage> pages;
  const char *err = "";
  thumbFree();                       // room for full-size decoding
  if (!cbzList(zip, pages, &err)) {
    message("No pictures", err);
    waitMs(1500);
    return;
  }
  int page = 0;
  for (size_t i = 0; file >= 0 && i < pages.size(); i++)
    if (pages[i].lho == d.book->files[file].lho) page = i;
  showPages(path, name, zip, pages, page, 0);
}

// Where the gallery starts: the picture on or just below this line, else above.
static int epubNearest(TextDoc &d, uint32_t line) {
  for (uint32_t i = line; i < d.n && i < line + 12; i++)
    if (imageAt(d, i) >= 0) return d.book->images[imageAt(d, i)].file;
  for (uint32_t i = line; i-- > 0;)
    if (imageAt(d, i) >= 0) return d.book->images[imageAt(d, i)].file;
  return -1;
}

// ------------------------------------------------- search, chapters, marks
static std::string findText;         // last search
static uint32_t findLine;            // where it was found

// UTF-8 to code points for matching: lower case, harakat and newlines dropped.
static void foldUtf8(const uint8_t *p, size_t n, std::u32string &out) {
  for (size_t k = 0; k < n;) {
    const uint8_t c = p[k++];
    uint32_t cp = c;
    if (c >= 0x80) {
      int more = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : 0;
      cp = c & (0x3F >> more);
      for (; more && k < n && (p[k] & 0xC0) == 0x80; more--) cp = (cp << 6) | (p[k++] & 0x3F);
    }
    if (arIsSkipped(cp) || cp == '\r' || cp == '\n' || cp == HTML_HEADING || cp == HTML_CHAPTER) continue;
    if ((cp >= 'A' && cp <= 'Z') || (cp >= 0xC0 && cp <= 0xDE && cp != 0xD7)) cp += 32;
    else if (cp == 0x0671) cp = 0x0627;
    else if (cp == '\t') cp = ' ';
    out += (char32_t)cp;
  }
}

// First match at or after line `from`, read a line at a time. A line split for
// length is joined with the next one. false = not found, or cancelled.
static bool txtFind(TextDoc &d, const std::u32string &needle, uint32_t from, uint32_t &line,
                    size_t &col, bool &cancelled) {
  std::u32string hay;
  size_t before = 0;                 // characters of the previous line
  for (uint32_t i = from;; i++) {
    if (i >= txtAvail(d) && (d.done || !txtEnsure(d, i) || i >= txtAvail(d))) {
      cancelled = !d.done;
      return false;
    }
    if (i % 128 == 127) {
      if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) { cancelled = true; return false; }
      delay(1);
    }
    if (imageAt(d, i) >= 0) { hay.clear(); continue; }
    const uint32_t len = txtLineLen(d, i);
    const uint8_t *p = txtBytes(d, d.off[i], len);
    if (!p) return false;
    const size_t carry = hay.size();
    foldUtf8(p, len, hay);
    const size_t at = hay.find(needle);
    if (at != std::u32string::npos) {
      line = at < carry ? i - 1 : i;
      col = at < carry ? before - (carry - at) : at - carry;
      return true;
    }
    before = hay.size() - carry;
    const size_t keep = len && p[len - 1] == '\n' ? 0 : min(hay.size(), needle.size() - 1);
    hay.erase(0, hay.size() - keep);
  }
}

// ask = true: prompt for the text; else find the next match.
static void txtSearch(TextDoc &d, TextPos &pos, bool ask) {
  if (ask || findText.empty()) {
    std::string q = findText;
    if (!namePrompt("Search", "", "", q) || q.empty()) return;
    findText = q;
    ask = true;
  }
  std::u32string needle;
  foldUtf8((const uint8_t *)findText.data(), findText.size(), needle);
  if (needle.empty()) return;
  message("Searching...", "O: cancel");
  const uint32_t from = !ask && pos.line == findLine ? pos.line + 1 : pos.line;
  uint32_t line = 0;
  size_t col = 0;
  bool cancelled = false;
  bool found = txtFind(d, needle, from, line, col, cancelled);
  if (!found && !cancelled && from) found = txtFind(d, needle, 0, line, col, cancelled);   // wrap
  if (!found) {
    if (!cancelled) { message("Not found"); waitMs(1200); }
    return;
  }
  pos = {line, 0};
  findLine = line;
  if (!txtWrap) return;
  const int len = txtExpand(d, line);                // the wrapped row holding it
  for (int at = 0, next = 0; at < len; at = next, pos.sub++) {
    txtBreak(len, at, next);
    if (next > (int)col || next >= len) break;
  }
}

static void txtContents(TextDoc &d, TextPos &pos, bool md) {
  message("Reading chapters...", "O: cancel");
  if (!txtEnsure(d, UINT32_MAX)) return;
  std::vector<std::string> titles;
  std::vector<uint32_t> lines;
  int now = 0;
  for (uint32_t i = 0; i < txtAvail(d) && lines.size() < 300; i++) {
    if (i % 256 == 255) {
      if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) return;
      delay(1);
    }
    if (imageAt(d, i) >= 0) continue;
    uint32_t at = i;
    bool hit = txtHeading(d, i, md, at);
    if (!hit && !d.mem) {            // plain text: "Chapter 3", "الفصل ..."
      const uint32_t len = txtLineLen(d, i);
      const char *p = (const char *)txtBytes(d, d.off[i], len);
      hit = p && len < 80 &&
            ((len >= 8 && !strncasecmp(p, "chapter ", 8)) ||
             (len >= 10 && (!strncmp(p, "الفصل", 10) || !strncmp(p, "الباب", 10))));
    }
    if (!hit || (!lines.empty() && lines.back() >= at)) continue;
    const uint32_t len = txtLineLen(d, at);
    const char *p = (const char *)txtBytes(d, d.off[at], len);
    if (!p) continue;
    size_t a = 0, b = min(len, (uint32_t)90);
    while (b < len && b && (p[b] & 0xC0) == 0x80) b--;
    while (a < b && ((uint8_t)p[a] <= ' ' || p[a] == '#' || p[a] == '=')) a++;
    while (b > a && ((uint8_t)p[b - 1] <= ' ' || p[b - 1] == '=')) b--;
    if (at <= pos.line) now = lines.size();
    lines.push_back(at);
    titles.push_back(a < b ? std::string(p + a, b - a) : "Section " + std::to_string(lines.size()));
  }
  if (lines.empty()) { message("No chapters found"); waitMs(1200); return; }
  uint16_t k;
  do k = listPick("Chapters", titles, now, "X:go  O:back");
  while (k != PAD_CROSS && k != PAD_CIRCLE && k != PAD_SQUARE);
  if (k == PAD_CROSS) pos = {lines[now], 0};
}

// 0 search, 1 find next, 2 chapters, 3 bookmarks
static void readerAct(TextDoc &d, TextPos &pos, int act, uint64_t key, bool md) {
  if (act < 2) txtSearch(d, pos, act == 0);
  else if (act == 2) txtContents(d, pos, md);
  else {
    const int64_t to = markScreen(key, pos.line, true, false);
    if (to >= 0 && txtEnsure(d, (uint32_t)to + 40) && txtAvail(d))
      pos = {min((uint32_t)to, txtAvail(d) - 1), 0};
  }
  menuAsked = markAsked = false;
  kbKey = 0;
  keptKeys = 0;
}

static bool docLoad(TextDoc &d, const char *name, const char **err);   // Tools.h

static void viewText(const std::string &path, const char *name) {
  message("Opening...");
  const bool html = hasExt(name, ".htm") || hasExt(name, ".html") || hasExt(name, ".xhtml");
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
    uint32_t unpacked = 0;
    if (isDocName(name)) {
      docLoad(d, name, &err);        // fills d.mem, or says why not
    } else if (hasExt(name, ".epub")) {
      d.book = new EpubBook;
      if (epubOpen(d.fd, sz, *d.book, unpacked, &err)) err = nullptr;
    }
    if ((html || d.book) && !err) {  // stripping never makes the text longer
      d.memCap = d.book ? min(unpacked + (uint32_t)d.book->spine.size() * 40 + 1024, (uint32_t)HTML_MAX)
                        : min((uint32_t)sz + 16, (uint32_t)HTML_MAX);
      if (!(d.mem = (uint8_t *)heap_caps_malloc(d.memCap, MALLOC_CAP_SPIRAM))) err = "Out of PSRAM";
    }
    d.cap = min(d.book ? d.memCap / 8 + 1024 : (d.mem ? d.memCap : (uint32_t)sz) + 1,
                (uint32_t)TXT_MAX_LINES);
    if (!err && !(d.off = (uint32_t *)heap_caps_malloc((size_t)d.cap * 4, MALLOC_CAP_SPIRAM)))
      err = "Out of PSRAM";
  }
  if (err) {
    delete d.book;
    heap_caps_free(d.mem);
    if (d.fd >= 0) ::close(d.fd);
    message("Cannot read file", err);
    waitMs(2000);
    return;
  }
  if (d.mem) {
    d.srcPos = d.book ? 0 : start;
    d.srcLen = d.book ? d.book->spine.size() : sz;
    d.size = 0;
    d.brk = true;                    // the first output byte starts line 0
    d.html.newlines = 2;             // no blank lines at the top
  } else {
    d.scanned = start;
    if (start < d.size) d.off[d.n++] = start;
    else d.done = true;
  }

  txtWrap = hasExt(name, ".csv") || hasExt(name, ".xlsx") ? false : txtWrapPref;    // tables: no wrap
  const bool md = hasExt(name, ".md");
  int vis = txtArea();
  TextPos pos = {0, 0};
  const uint64_t key = resumeKey(path, fileSizeOf(path));
  const ResumeEntry *saved = ringFind(key);
  const uint32_t mark = saved ? saved->lineIndex : 0;

  // cancelled while opening: nothing is saved, the old mark stays
  keptKeys = 0;
  txtShownImage = -1;
  bool open = txtEnsure(d, mark + 40), dirty = true;
  if (open && txtAvail(d)) pos.line = min(mark, txtAvail(d) - 1);
  if (open) live = {L_TXT, key, pos.line, 0, false};
  int hcol = 0, longest = 0;
  menuAsked = markAsked = false;
  mouseFlush();
  findText.clear();
  int64_t chapter = -1;              // last chapter jumped to
  Repeat rv = {0, 0}, rh = {0, 0};
  uint32_t drawnAt = 0;

  while (open) {
    const uint16_t k = pollInput() | keptKeys;     // and presses made while decoding
    keptKeys = 0;
    if (usbLost(path) || (k & (PAD_CIRCLE | PAD_SQUARE))) break;
    const char typed = kbKey == K2_CHAR ? kbText[0] : 0;
    if (typed) kbKey = 0;
    mouseMoved();
    int tapPage = 0;
    bool tapImage = false;
    if (mouseClick()) {
      const int x = mouseX(), y = mouseY();
      if (txtBars && y < 16 && x >= 282) menuAsked = true;
      else if (txtShownImage >= 0 && x >= txtImgX && x < txtImgX + txtImgW && y >= txtImgY &&
               y < txtImgY + txtImgH)
        tapImage = true;
      else tapPage = y < SCR_H / 2 ? -1 : 1;
    }
    const int wheel = mouseWheel();
    if (wheel && txtAvail(d)) {
      const TextPos was = pos;
      if (wheel > 0) txtEnsure(d, pos.line + 60);
      txtScroll(d, pos, wheel * 3, vis);
      chapter = -1;
      if (pos.line != was.line || pos.sub != was.sub) dirty = true;
    }
    // .epub: Select (or the I key) shows the pictures inside the book
    if (d.book && ((k & PAD_SELECT) || typed == 'i' || typed == 'I')) {
      epubImages(path, name, d, epubNearest(d, pos.line));
      keptKeys = 0;
      dirty = true;
      continue;
    }
    int act = -1;                      // see readerAct()
    if (menuAsked) {
      menuAsked = false;
      int at = 0;
      if (listPick("Book", {"Search", "Find next", "Chapters", "Bookmarks"}, at, "X:select  O:back") == PAD_CROSS)
        act = at;
      dirty = true;
    } else if (markAsked) act = 3;
    else if (typed == '/' || typed == 's' || typed == 'S') act = 0;
    else if (typed == 'n' || typed == 'N') act = 1;
    else if (typed == 'c' || typed == 'C') act = 2;
    if (act >= 0) {
      readerAct(d, pos, act, key, md);
      chapter = -1;
      hcol = 0;
      dirty = true;
      continue;
    }
    const TextPos before = pos;
    const int vd = heldVertical(40);
    // the further the stick is pushed, the faster it scrolls
    const uint32_t every = (padDpad & (PAD_UP | PAD_DOWN))
                               ? 45 : 170 - min(abs((int)padSY), 127);
    const int step = repeatStep(rv, vd, 300, every);
    const int page = k & PAD_R1 ? 1 : k & PAD_L1 ? -1 : tapPage;
    if ((step || page) && txtAvail(d)) {
      if (step > 0 || page > 0) txtEnsure(d, pos.line + 60);
      if (step) txtScroll(d, pos, step, vis);
      if (page) txtPage(d, pos, page, vis);
      chapter = -1;
    }
    // L2 / R2: previous / next chapter, else top / bottom
    if ((k & (PAD_L2 | PAD_R2)) && txtAvail(d)) {
      const int dir = k & PAD_R2 ? 1 : -1;
      uint32_t target;
      if (txtChapter(d, chapter >= 0 ? (uint32_t)chapter : pos.line, dir, md, target)) {
        txtEnsure(d, target + 40);
        pos = {target, 0};
        chapter = target;
      } else if (dir < 0) {
        pos = {0, 0};
        chapter = -1;
      } else if (txtEnsure(d, UINT32_MAX)) {
        int h;
        pos.line = txtAvail(d) - 1;
        pos.sub = txtRows(d, pos.line, h) - 1;
        txtFill(d, pos, vis);
        chapter = -1;
      }
      hcol = 0;
      dirty = true;
    }
    if (((k & PAD_CROSS) || tapImage) && d.book && txtShownImage >= 0) {
      epubImages(path, name, d, d.book->images[txtShownImage].file);
      keptKeys = 0;
      dirty = true;
      continue;                      // same line as before
    }
    if (k & PAD_CROSS) {
      txtWrap = !txtWrap;
      if (!hasExt(name, ".csv")) txtWrapPref = txtWrap;
      pos.sub = 0;
      hcol = 0;
      dirty = true;
    }
    if (k & PAD_L3) { txtBars = !txtBars; vis = txtArea(); dirty = true; }
    if ((k & PAD_TRIANGLE) || typed == 'f' || typed == 'F') {
      txtResize(d, pos);
      hcol = 0;
      dirty = true;
    }
    if ((k & PAD_R3) || typed == 't' || typed == 'T') { txtTheme = (txtTheme + 1) % 3; dirty = true; }
    const int side = repeatStep(rh, txtWrap ? 0 : heldHorizontal(48), 250, 80);
    if (side) {
      const int old = hcol;
      if (side < 0) hcol = max(0, hcol - 8);
      else hcol = max(hcol, min(hcol + 8, longest));
      if (hcol != old) dirty = true;
    }
    if (pos.line != before.line || pos.sub != before.sub) dirty = true;

    if (dirty) {
      txtEnsure(d, pos.line + 40);
      if (txtAvail(d)) txtFill(d, pos, vis);
      if (!(d.bad && pos.line < mark)) live.a = pos.line;   // a read error keeps the mark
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

  saveLive();
  savePrefs();                       // the text size
  thumbFree();
  keptKeys = 0;
  delete d.book;
  heap_caps_free(d.off);
  heap_caps_free(d.mem);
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
static uint32_t cwdGen = 0;          // mount the listing belongs to
static std::vector<std::string> marks;   // full paths, all on one drive
static Clip clip;
static Space space[2];
static SpaceMem lastSpace[2];        // shown on ROOT until measured again
static uint32_t autoGen[2];          // mount already measured automatically
static bool autoTried[2];
static bool showAllFiles = false;    // also list types that cannot be opened
static uint32_t noteUntil = 0;       // a brief footer note expires then
static uint32_t prefsSaved = 0;
// hold-L3 paint select: per row, bit 0 = mark before the drag, bit 1 = mark now
static std::vector<uint8_t> dragRows;
static bool dragging = false, dragMark = false;
static int dragAnchor = 0, dragLast = 0;

// Volume, brightness and sort order survive a restart. Written only when
// changed, from the idle browser or on the way to the boot menu.
static uint32_t prefsPack() {
  return (uint32_t)volumePct | ((uint32_t)backlight << 8) | ((uint32_t)sortKey << 16) |
         ((uint32_t)sortDesc << 18) | ((uint32_t)picMode << 19) | ((uint32_t)txtSize << 21) |
         ((uint32_t)gridView << 23) | ((uint32_t)!vizOn << 24) | ((uint32_t)lightTheme << 25) |
         ((uint32_t)showSizes << 26) | ((uint32_t)((ptrSpeed + 2) & 3) << 27);   // 0 = 1x
}

static void savePrefs() {
  const uint32_t p = prefsPack();
  if (!ringStored || p == prefsSaved) return;
  prefsSaved = p;                    // a failing flash is not retried in a loop
  if (nvs_set_u32(ringNvs, "prefs", p) == ESP_OK) nvs_commit(ringNvs);
}

// false: not a settings word, nothing changed.
static bool prefsApply(uint32_t p) {
    const int vol = p & 255, light = (p >> 8) & 255, key = (p >> 16) & 3;
    if (vol > VOL_MAX || light < 16 || key > S_TYPE) return false;
      volumePct = (vol + VOL_STEP / 2) / VOL_STEP * VOL_STEP;   // old values: nearest step
      backlight = light;
      sortKey = (SortKey)key;
      sortDesc = (p >> 18) & 1;
      picMode = ((p >> 19) & 3) % PIC_MODES;
      txtSize = ((p >> 21) & 3) % 3;
      gridView = (p >> 23) & 1;
      vizOn = !((p >> 24) & 1);
      lightTheme = (p >> 25) & 1;
      showSizes = (p >> 26) & 1;
      ptrSpeed = (((p >> 27) & 3) + 1) % 4 + 1;
      ledcWrite(TFT_BL, backlight);
      return true;
}

static void loadPrefs() {
  uint32_t p = 0;
  if (ringStored && nvs_get_u32(ringNvs, "prefs", &p) == ESP_OK) prefsApply(p);
  buildPicLut();
  prefsSaved = prefsPack();
}

static Drive driveOfPath(const std::string &p) {
  return p.rfind("/usb", 0) == 0 ? DRIVE_USB : DRIVE_SD;
}

static int markIndex(const std::string &path) {
  for (size_t i = 0; i < marks.size(); i++)
    if (marks[i] == path) return i;
  return -1;
}

// left behind if power failed during a copy: listed so it can be deleted
static bool leftover(const char *n) {
  return (!strncmp(n, "~copy", 5) || !strncmp(n, "~old", 4) || !strncmp(n, "~ren", 4)) &&
         hasExt(n, ".tmp");
}

static void sizeText(char *out, size_t cap, uint64_t b) {
  if (b < 1024) snprintf(out, cap, "%uB", (unsigned)b);
  else if (b < 1048576ULL) snprintf(out, cap, "%.1fKB", b / 1024.0);
  else if (b < 1073741824ULL) snprintf(out, cap, "%.1fMB", b / 1048576.0);
  else snprintf(out, cap, "%.1fGB", b / 1073741824.0);
}

static void spaceLoad() {
  size_t len = sizeof(lastSpace);
  if (!ringStored || nvs_get_blob(ringNvs, "space", lastSpace, &len) != ESP_OK ||
      len != sizeof(lastSpace))
    memset(lastSpace, 0, sizeof(lastSpace));
}

static void spaceKeep(Drive d, const Space &s) {
  const SpaceMem now = {s.valid ? s.total : 0, s.valid ? s.freeBytes : 0};
  if (!memcmp(&now, &lastSpace[d], sizeof(now))) return;
  lastSpace[d] = now;
  if (ringStored && nvs_set_blob(ringNvs, "space", lastSpace, sizeof(lastSpace)) == ESP_OK)
    nvs_commit(ringNvs);
}

// Measures if there is no current number. This can be slow on a big drive: it
// runs once per mount, and for Properties / Info, Paste and Delete.
static const Space &spaceOf(Drive d) {
  Space &s = space[d];
  if (!s.valid || s.gen != storageGeneration(d)) {
    s.gen = storageGeneration(d);
    s.valid = storageSpace(d, s.total, s.freeBytes);
    spaceKeep(d, s);
  }
  return s;
}

// Media only: for the "No media" note on ROOT.
static bool playable(const char *n) {
  const FileKind k = kindOf(n);
  return k == K_AV || k == K_IMG || k == K_CBZ;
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

// The last measurement for this mount, or null. Never touches the drive.
static const Space *cachedSpace(Drive d) {
  const Space &s = space[d];
  return s.valid && s.gen == storageGeneration(d) ? &s : nullptr;
}

// ---------------------------------------------------------------- grid view
static Art artCache[ART_SLOTS];      // least recently used goes first
static uint32_t artClock;

static bool gridOn() { return gridView && !cwd.empty(); }
static int perPage() { return gridOn() ? GRID_PER : ROWS; }

static void artClear() {
  for (Art &a : artCache) {
    heap_caps_free(a.px);
    a = {};
  }
}

static Art *artFind(const std::string &path) {
  for (Art &a : artCache)
    if (a.path == path) {
      a.used = ++artClock;
      return &a;
    }
  return nullptr;
}

// ---------------------------------------------------------------- playlists
static std::vector<std::string> plist;   // the playlist being built

// One .m3u line to a full path; "" = comment or blank. `dir` holds the list.
static std::string m3uResolve(const std::string &dir, std::string s) {
  while (!s.empty() && (uint8_t)s.back() <= ' ') s.pop_back();
  while (!s.empty() && (uint8_t)s[0] <= ' ') s.erase(0, 1);
  if (s.empty() || s[0] == '#') return "";
  std::replace(s.begin(), s.end(), '\\', '/');
  if (s.rfind("/sd/", 0) && s.rfind("/usb/", 0))
    s = s[0] == '/' ? dir.substr(0, dir.find('/', 1)) + s : dir + "/" + s;
  std::string out;
  int depth = 0;
  for (size_t a = 1, b; a < s.size(); a = b + 1) {
    b = s.find('/', a);
    if (b == std::string::npos) b = s.size();
    const std::string part = s.substr(a, b - a);
    if (part.empty() || part == ".") continue;
    if (part == "..") {
      if (depth > 1) { out.erase(out.rfind('/')); depth--; }   // never above the drive
    } else {
      out += "/" + part;
      depth++;
    }
  }
  return out;
}

static void m3uLoad(const std::string &path, std::vector<std::string> &out) {
  out.clear();
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) return;
  std::string text;
  char buf[512];
  ssize_t r;
  while (text.size() < 64 * 1024 && (r = ::read(fd, buf, sizeof(buf))) > 0) text.append(buf, r);
  ::close(fd);
  const std::string dir = path.substr(0, path.rfind('/'));
  for (size_t a = text.compare(0, 3, "\xEF\xBB\xBF") ? 0 : 3, b; a < text.size() && out.size() < LIST_MAX; a = b + 1) {
    b = text.find('\n', a);
    if (b == std::string::npos) b = text.size();
    const std::string p = m3uResolve(dir, text.substr(a, b - a));
    if (kindOf(p.c_str()) == K_AV) out.push_back(p);
  }
}

// Entries inside the list's own folder are written relative to it.
static std::string m3uText(const std::string &dir, const std::vector<std::string> &items) {
  std::string out = "#EXTM3U\n";
  for (const std::string &p : items)
    out += (p.compare(0, dir.size() + 1, dir + "/") ? p : p.substr(dir.size() + 1)) + "\n";
  return out;
}

// ------------------------------------------------------------------- search
// Results are shown by the browser itself: entries then hold full paths and
// cwd is "?" (not a folder).
static bool searching = false;
static std::string findFrom, findFromSel, findTitle;   // where the search began
static int findFromRow = 0;
static uint32_t findGen[2];

static std::string pathOf(const Entry &e) { return searching ? e.name : cwd + "/" + e.name; }
static const char *leafName(const Entry &e) {
  return searching && e.type == E_FILE ? e.name.c_str() + e.name.rfind('/') + 1 : e.name.c_str();
}

static const char *const FIND_KINDS[] = {"All", "Video", "Audio", "Images", "Comics", "Books",
                                         "Playlists", ".mp3", ".avi", ".wav", ".cbz", ".epub",
                                         ".txt", ".jpg", ".png"};
#define FIND_KIND_N ((int)(sizeof(FIND_KINDS) / sizeof(FIND_KINDS[0])))

// `needle` is already folded by foldUtf8().
static bool searchMatch(const char *leaf, int filter, const std::u32string &needle, bool showAll) {
  const FileKind k = kindOf(leaf);
  bool ok;
  switch (filter) {
    case 0: ok = showAll || k != K_NONE; break;
    case 1: ok = hasExt(leaf, ".avi"); break;
    case 2: ok = hasExt(leaf, ".wav") || hasExt(leaf, ".mp3"); break;
    case 3: ok = k == K_IMG; break;
    case 4: ok = k == K_CBZ; break;
    case 5: ok = k == K_TXT; break;
    case 6: ok = k == K_PL; break;
    default:
      ok = hasExt(leaf, FIND_KINDS[filter]) ||
           (!strcmp(FIND_KINDS[filter], ".jpg") && hasExt(leaf, ".jpeg"));
  }
  if (!ok || needle.empty()) return ok;
  std::u32string hay;
  foldUtf8((const uint8_t *)leaf, strlen(leaf), hay);
  return hay.find(needle) != std::u32string::npos;
}

static void drawBrowser();

// ROOT and loadDir() are the only two places the listing changes. Each sets the
// path, rows and cursor together, then repaints.
static void loadRoot(int pick = 0) {
  searching = false;
  artClear();
  cwd = "";
  marks.clear();                     // marks do not survive leaving a drive
  dragging = false;
  entries = {{"[SD]", E_DRIVE, 0, 0, false}, {"[USB]", E_DRIVE, 0, 0, false}};
  sel = pick;                        // the scroll position follows sel
  drawBrowser();
}

// stat() searches the folder for each name, so this is done only for date sort.
static void loadTimes() {
  if (timesLoaded) return;
  if (entries.size() > 60) message("Reading dates...");
  for (size_t i = 0; i < entries.size(); i++) {
    Entry &e = entries[i];
    struct stat st;
    if (e.type != E_UP && stat(pathOf(e).c_str(), &st) == 0) {
      e.mtime = (uint32_t)st.st_mtime;
      e.size = (uint32_t)st.st_size;
      e.sized = true;
    }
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
    c = strcasecmp(leafName(a), leafName(b));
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

// What a name looks like in the list: the glyphs drawn, outer spaces ignored.
static std::u16string lookOf(const std::string &name) {
  std::vector<Cell> cells;
  layoutText(name, 0, cells);
  std::u16string out;
  for (const Cell &t : cells) {
    char16_t ch = t.ar || (t.ch >= 32 && t.ch <= 126) ? t.ch : u'?';
    if (t.ar) ch |= 0x8000;
    if (ch != u' ' || !out.empty()) out += ch;
  }
  while (!out.empty() && out.back() == u' ') out.pop_back();
  return out;
}

// FAT ignores case, so two rows that differ only in case are one path: keep one.
// Different names that still draw the same get a number.
static void markTwins() {
  std::vector<std::u16string> looks;
  looks.reserve(entries.size());
  size_t kept = 0;
  for (size_t i = 0; i < entries.size(); i++) {
    const std::u16string look = lookOf(entries[i].name);
    bool same = false;
    uint8_t twin = 0;
    for (size_t j = 1; j < kept && !same; j++) {
      if (!strcasecmp(entries[j].name.c_str(), entries[i].name.c_str())) same = true;
      else if (looks[j] == look && entries[j].type == entries[i].type && twin < 98) twin++;
    }
    if (same) continue;
    if (kept != i) entries[kept] = entries[i];
    entries[kept].twin = twin;
    looks.push_back(look);
    kept++;
  }
  entries.resize(kept);
}

// Reads `dir` from disk and shows it. The cursor goes to the row named `pick`,
// else to row `fallback`, else to the first item. If the folder cannot be opened
// nothing changes. `pick` is a copy because it may name a row being replaced.
static bool loadDir(const std::string &dir, const std::string pick = "", int fallback = -1) {
  DIR *d = opendir(dir.c_str());
  if (!d) return false;
  std::vector<Entry> fresh;
  bool cut = false;
  fresh.push_back({"..", E_UP, 0, 0, false});
  for (;;) {
    dirent *e = readdir(d);
    if (!e) break;
    const char *n = e->d_name;
    if (n[0] == '.' || !strcasecmp(n, "System Volume Information")) continue;
    const bool isDir = e->d_type == DT_DIR;
    if (!isDir && !showAllFiles && kindOf(n) == K_NONE && !leftover(n)) continue;
    if (fresh.size() >= MAX_ENTRIES) { cut = true; break; }
    fresh.push_back({n, (uint8_t)(isDir ? E_DIR : E_FILE), 0, 0, false});
  }
  closedir(d);

  if (!marks.empty() && driveOfPath(marks[0]) != driveOfPath(dir)) marks.clear();
  artClear();
  searching = false;
  cwd = dir;
  cwdGen = storageGeneration(driveOfPath(dir));
  entries.swap(fresh);
  listCut = cut;
  timesLoaded = false;
  dragging = false;                  // row numbers have changed
  dragRows.clear();
  markTwins();
  sortEntries();
  const int n = entries.size();
  sel = fallback >= 0 ? min(fallback, n - 1) : n > 1 ? 1 : 0;
  for (int i = 0; i < n; i++)
    if (entries[i].name == pick) sel = i;
  drawBrowser();
  return true;
}

static void composeHeader() {
  const char *src = cwd.empty() ? "ROOT" : searching ? "FIND" : cwd.rfind("/sd", 0) == 0 ? "SD" : "USB";
  std::string leaf = "/";            // only the current folder's own name
  if (!cwd.empty() && cwd.find('/', 1) != std::string::npos)
    leaf = cwd.substr(cwd.rfind('/') + 1);
  if (searching) leaf = findTitle;
  char vol[10], tail[32];
  volumeText(vol, sizeof(vol));
  char sort[8] = "";
  if (!cwd.empty()) {
    static const char *const keys[] = {"NAME", "DATE", "TYPE"};
    snprintf(sort, sizeof(sort), "%s%c", keys[sortKey], sortDesc ? 'v' : '^');
  }
  snprintf(tail, sizeof(tail), "%-5s %s BL%3d%%", sort, vol, brightShown());
  const int tailX = 316 - (int)strlen(tail) * 6;
  const Canvas c = screenCv();
  cvFill(c, 0, 0, SCR_W, 23, T_BAR);
  cvFill(c, 0, 23, SCR_W, 1, T_LINE);
  cvGlyphs(c, 4, 6, src, T_ACC);
  int room = tailX - 34 - 8;
  if (!marks.empty()) {
    char n[16];
    snprintf(n, sizeof(n), "%u sel", (unsigned)marks.size());
    room -= (int)strlen(n) * 6 + 8;
    cvGlyphs(c, tailX - 8 - (int)strlen(n) * 6, 6, n, C_YELLOW);
  }
  cvUtf8(c, 34, 4, fitText(leaf, room, false, 8), T_TEXT, false);
  cvGlyphs(c, tailX, 6, tail, T_MUTED);
}

static void spaceText(char *out, size_t cap, uint64_t b) {
  if (b < 1073741824ULL) snprintf(out, cap, "%.1f MB", b / 1048576.0);
  else snprintf(out, cap, "%.1f GB", b / 1073741824.0);
}

// One drive on the ROOT screen: name, free space and a used / free bar.
static void composeDrive(int i) {
  const Canvas c = screenCv();
  const int y = LIST_Y + 4 + i * (DRIVE_H + 6);
  const bool on = i == sel, up = storageMounted((Drive)i);
  cvFill(c, 2, y, 316, DRIVE_H, on ? T_ACC : T_LINE);
  cvFill(c, 3, y + 1, 314, DRIVE_H - 2, on ? T_SEL : T_BAR);
  cvUtf8(c, 10, y + 3, entries[i].name, up ? T_TEXT : T_MUTED, true);

  char line[48] = "not mounted", pctText[12] = "";
  uint16_t color = i == 0 ? T_OK : T_ACC;
  int fill = 0;
  if (up) {
    const Space *now = cachedSpace((Drive)i);
    const SpaceMem m = now ? SpaceMem{now->total, now->freeBytes} : lastSpace[i];
    const SpaceMem *s = &m;
    if (s->total) {
      char a[16], b[16];
      spaceText(a, sizeof(a), s->freeBytes);
      spaceText(b, sizeof(b), s->total);
      snprintf(line, sizeof(line), "%s free of %s", a, b);
      const uint64_t used = s->total > s->freeBytes ? s->total - s->freeBytes : 0;
      const unsigned pct = (unsigned)(used * 100 / s->total);
      if (pct >= 95) color = 0xF800;
      else if (pct >= 85) color = C_ORANGE;
      fill = (int)(used * 300 / s->total);
      if (used && !fill) fill = 1;
      snprintf(pctText, sizeof(pctText), "%u%% used", pct);
    } else {
      snprintf(line, sizeof(line), "Mounted. Free space unknown");
    }
  }
  cvGlyphs(c, 310 - (int)strlen(pctText) * 6, y + 7, pctText, color);
  cvGlyphs(c, 10, y + 22, line, up ? T_TEXT : T_MUTED);
  cvFill(c, 10, y + 36, 300, 7, T_LINE);             // free
  cvFill(c, 10, y + 36, fill, 7, color);             // used
}

// The part of the scroll bar between screen rows y0 and y1.
static void composeScroll(int y0, int y1) {
  const int n = entries.size(), h = ROWS * ROW_H;
  const int per = perPage();
  if (cwd.empty() || n <= per) return;
  const int first = (sel / per) * per;
  const int a = LIST_Y + first * h / n, b = LIST_Y + min(n, first + per) * h / n;
  const Canvas c = screenCv();
  cvFill(c, 317, y0, 3, y1 - y0, T_BAR);
  const int from = max(a, y0), to = min(max(b, a + 4), y1);
  if (to > from) cvFill(c, 317, from, 3, to - from, T_ACC);
}

// One grid cell: thumbnail or built-in icon, with the name under it.
static bool composeCell(int i) {
  const int k = i - (sel / GRID_PER) * GRID_PER;
  if (k < 0 || k >= GRID_PER || i >= (int)entries.size()) return false;
  const Entry &e = entries[i];
  const int x = 2 + (k % 3) * 105, y = LIST_Y + (k / 3) * GRID_H;
  const Canvas c = screenCv();
  cvFill(c, x, y, 105, GRID_H, T_BG);
  if (i == sel) {
    cvFill(c, x, y, 104, GRID_H - 1, T_ACC);
    cvFill(c, x + 2, y + 2, 100, GRID_H - 5, T_SEL);
  }
  const int bx = x + 4, by = y + 3;
  cvFill(c, bx, by, ART_W, ART_H, T_BAR);
  const std::string path = pathOf(e);
  const Art *a = e.type == E_FILE ? artFind(path) : nullptr;
  const FileKind kind = e.type == E_FILE ? kindOf(e.name.c_str()) : K_NONE;
  if (a && a->px) {
    for (int row = 0; row < a->h; row++)
      memcpy(c.px + (size_t)(by + (ART_H - a->h) / 2 + row) * SCR_W + bx + (ART_W - a->w) / 2,
             a->px + (size_t)row * a->w, a->w * 2);
  } else if (e.type != E_FILE) {                     // folder
    cvFill(c, bx + 26, by + 18, 20, 7, T_DIR);
    cvFill(c, bx + 26, by + 24, 44, 32, T_DIR);
    if (e.type == E_UP) cvGlyphs(c, bx + 42, by + 34, "..", T_BG);
  } else if (hasExt(e.name.c_str(), ".avi")) {       // play triangle
    for (int col = 0; col < 26; col++)
      cvFill(c, bx + 36 + col, by + 20 + col / 2 + 2, 1, 32 - col / 2 * 2, T_ACC);
  } else if (kind == K_AV) {                         // music note
    cvFill(c, bx + 52, by + 16, 5, 38, T_OK);
    cvFill(c, bx + 52, by + 16, 16, 8, T_OK);
    cvFill(c, bx + 36, by + 46, 21, 14, T_OK);
  } else {                                           // a page with its type
    cvFill(c, bx + 24, by + 8, 48, 56, T_LINE);
    const std::string ext = std::string(extOf(e)).substr(0, 4);
    cvUtf8(c, bx + 48 - textW(ext, true) / 2, by + 28, ext, T_TEXT, true);
  }
  if (!marks.empty() && markIndex(path) >= 0) cvFill(c, bx, by, 10, 10, T_OK);
  const std::string label = fitText(leafName(e), 98, false, 6);
  cvUtf8(c, x + 52 - textW(label, false) / 2, y + 79, label, i == sel ? C_WHITE : T_TEXT, false);
  composeScroll(y, y + GRID_H);
  return true;
}

static bool composeRow(int i) {
  if (cwd.empty()) {
    if (i < 0 || i >= (int)entries.size()) return false;
    composeDrive(i);
    return true;
  }
  if (gridView) return composeCell(i);
  int row = i - (sel / ROWS) * ROWS;
  if (row < 0 || row >= ROWS || i >= (int)entries.size()) return false;
  Entry &e = entries[i];
  std::string label = leafName(e);
  if (e.type == E_DIR) label += "/";
  // From the resume ring: time left, book line or comic page.
  char badge[32] = "";
  const FileKind kind = e.type == E_FILE ? kindOf(e.name.c_str()) : K_NONE;
  if (ring.count && (kind == K_AV || kind == K_TXT || kind == K_CBZ)) {
    const std::string path = pathOf(e);
    if (!e.sized) {                  // one stat per row, then cached
      e.size = fileSizeOf(path);
      e.sized = true;
    }
    const ResumeEntry *r = ringFind(resumeKey(path, e.size));
    if (r && kind == K_AV && r->totalSec > r->elapsedSec) {
      char t[12];
      clockText(t, sizeof(t), (r->totalSec - r->elapsedSec) * 1000);
      snprintf(badge, sizeof(badge), "-%s", t);
    } else if (r && kind == K_TXT && r->lineIndex) {
      snprintf(badge, sizeof(badge), "L%lu", (unsigned long)r->lineIndex + 1);
    } else if (r && kind == K_CBZ && r->pageIndex) {
      snprintf(badge, sizeof(badge), "p%lu", (unsigned long)r->pageIndex + 1);
    }
  }
  if (!badge[0] && e.twin) snprintf(badge, sizeof(badge), "#%u", e.twin + 1u);
  if (showSizes && e.type == E_FILE) {
    if (!e.sized) {                  // one stat per row, then cached
      e.size = fileSizeOf(pathOf(e));
      e.sized = true;
    }
    char sz[12];
    sizeText(sz, sizeof(sz), e.size);
    const size_t at = strlen(badge);
    snprintf(badge + at, sizeof(badge) - at, "%s%s", at ? " " : "", sz);
  }
  const int badgeW = strlen(badge) * 6;
  const int edge = (int)entries.size() > ROWS ? 316 : 320;     // scroll bar
  // the end is kept, so episode numbers and extensions stay readable
  label = fitText(label, badgeW ? edge - 12 - badgeW - 12 : edge - 12, true, 6);

  int y = LIST_Y + row * ROW_H;
  uint16_t fg = e.type == E_DIR || e.type == E_UP ? T_DIR : T_TEXT;
  if (e.type == E_FILE && kind == K_NONE) fg = T_MUTED;
  if (kind == K_IMG) fg = T_IMG;
  if (kind == K_TXT) fg = T_TXT;
  if (kind == K_CBZ) fg = T_CBZ;
  if (kind == K_PL) fg = C_CYAN;
  const bool on = i == sel;
  const bool marked = !marks.empty() && markIndex(pathOf(e)) >= 0;
  if (marked) fg = T_OK;
  const Canvas c = screenCv();
  cvFill(c, 0, y, SCR_W, ROW_H, T_BG);
  if (on) {                                        // card with rounded corners
    cvFill(c, 1, y, edge - 3, ROW_H, T_SEL);
    for (int k = 0; k < 4; k++)
      cvFill(c, k & 1 ? edge - 3 : 1, k & 2 ? y + ROW_H - 1 : y, 1, 1, T_BG);
  }
  if (on || marked) cvFill(c, 1, y + 2, 3, ROW_H - 4, marked ? T_OK : T_ACC);
  cvUtf8(c, 8, y, label, fg, true);
  if (badgeW) {                                    // resume position, as a badge
    cvFill(c, edge - badgeW - 10, y + 2, badgeW + 6, ROW_H - 4, on ? T_BG : T_BAR);
    cvGlyphs(c, edge - badgeW - 7, y + 3, badge, on ? T_OK : T_MUTED);
  }
  composeScroll(y, y + ROW_H);
  return true;
}

// Left: a note, else the full name of a long entry, else key hints.
// Right: what is on the clipboard and the cursor position.
static void composeFooter() {
  const Canvas c = screenCv();
  cvFill(c, 0, LIST_Y + ROWS * ROW_H, SCR_W, SCR_H - LIST_Y - ROWS * ROW_H, T_BG);
  cvFill(c, 0, LIST_Y + ROWS * ROW_H, SCR_W, 1, T_LINE);
  char right[40] = "";
  int used = 0;
  if (!clip.paths.empty())
    used = snprintf(right, sizeof(right), "%s %u  ", clip.move ? "MOVE" : "COPY",
                    (unsigned)clip.paths.size());
  if (!cwd.empty()) {
    if (sel >= 0 && sel < (int)entries.size() && entries[sel].type == E_FILE) {
      Entry &e = entries[sel];
      if (!e.sized) {
        e.size = fileSizeOf(pathOf(e));
        e.sized = true;
      }
      char sz[12];
      sizeText(sz, sizeof(sz), e.size);
      used += snprintf(right + used, sizeof(right) - used, "%s  ", sz);
    }
    snprintf(right + used, sizeof(right) - used, "%d/%d%s", sel, (int)entries.size() - 1,
             listCut ? "+" : "");
  }

  std::string text = cwd.empty() ? "X open   L2/R2 light   F10 boot menu" : "L3 mark  START menu";
  uint16_t color = T_MUTED;
  if (footNote) {
    text = footNote;
    color = C_YELLOW;
  } else if (searching && sel > 0 && sel < (int)entries.size()) {
    const std::string &p = entries[sel].name;          // which drive and folder
    const size_t root = p.rfind("/sd", 0) == 0 ? 3 : 4, slash = p.rfind('/');
    text = std::string(root == 3 ? "[SD] " : "[USB] ") +
           (slash > root ? p.substr(root, slash - root) : std::string("/"));
    color = T_TEXT;
  } else if (!cwd.empty() && sel > 0 && sel < (int)entries.size() &&
             textW(entries[sel].name, true) > 240) {
    text = entries[sel].name;
    color = T_TEXT;
  }
  const int room = 306 - (int)strlen(right) * 6;
  cvUtf8(c, 4, 224, fitText(text, room, false, 16), color, false);
  cvGlyphs(c, 316 - (int)strlen(right) * 6, 226, right, T_MUTED);
}

static void drawHeader() {
  composeHeader();
  blit(0, LIST_Y);
}

static void drawRow(int i) {
  if (!composeRow(i)) return;
  if (cwd.empty()) blit(LIST_Y + 4 + i * (DRIVE_H + 6), DRIVE_H);
  else if (gridView) blit(LIST_Y + (i % GRID_PER) / 3 * GRID_H, GRID_H);
  else blit(LIST_Y + (i % ROWS) * ROW_H, ROW_H);
}

static void drawFooter() {
  composeFooter();
  blit(LIST_Y + ROWS * ROW_H, SCR_H - LIST_Y - ROWS * ROW_H);
}

// The whole browser screen into fb[0], without showing it.
static void composeBrowser() {
  cvFill(screenCv(), 0, 0, SCR_W, SCR_H, T_BG);
  composeHeader();
  const int per = perPage(), first = (sel / per) * per;
  for (int i = first; i < first + per; i++) composeRow(i);
  composeScroll(LIST_Y, LIST_Y + ROWS * ROW_H);
  composeFooter();
}

static void drawBrowser() {
  mouseFlush();
  searchAsked = false;
  footNote = nullptr;
  noteUntil = 0;
  if (cwd.empty()) {
    if (!storageMounted(DRIVE_SD) && !storageMounted(DRIVE_USB))
      footNote = "No SD or USB drive found";
    else if (playableDir(DRIVE_SD).empty() && playableDir(DRIVE_USB).empty())
      footNote = "No media in /videos or /";
  } else if (entries.size() <= 1) {
    footNote = "No folders or files here";
  }
  composeBrowser();
  blit(0, SCR_H);
}

// A picture for one file: image, first comic page, early video frame or cover.
// Uses ioBuf, jpegSlot[0] and fb[1], all idle while the browser is up.
static uint16_t *artMake(const std::string &path, int &w, int &h) {
  const char *p = path.c_str();
  uint16_t *px = nullptr;
  if (hasExt(p, ".mp3")) return coverLoad(p, ART_W, ART_H, w, h);
  if (hasExt(p, ".avi")) {
    AviStream v;
    if (v.open(p, ioBuf, IO_BUF_SZ) && v.isMjpeg && v.width <= 320 && v.height <= 240) {
      uint32_t size;
      AviStream::Type t;
      for (int n = 0; n < 200 && (t = v.next(size)) != AviStream::END; n++) {
        if (t != AviStream::VIDEO || !size || size > JPEG_SLOT_SZ) continue;
        Shot s = {};
        if (v.read(jpegSlot[0], size) == size && decode({0, size, v.index}, 1, s))
          px = shrinkPic(fb[1], s.w, s.h, ART_W, ART_H, w, h);
        break;
      }
    }
    v.close();
    return px;
  }
  const int fd = ::open(p, O_RDONLY);
  const off_t sz = fd >= 0 ? lseek(fd, 0, SEEK_END) : -1;
  if (sz > 0) {
    ByteSrc src = {fd, nullptr, 0, (uint32_t)sz, 0};
    const char *err = "";
    bool ok = false;
    jpgFitW = ART_W;
    jpgFitH = ART_H;
    if (hasExt(p, ".cbz")) {
      std::vector<ZipPage> pages;
      ok = cbzList(src, pages, &err) && !pages.empty() && cbzLoad(src, pages[0], &err);
    } else {
      ok = loadPicture(src, &err);
    }
    jpgFitW = jpgFitH = 0;
    if (ok) {
      px = shrinkPic(imgBuf, imgW, imgH, ART_W, ART_H, w, h);
      imgFree();
    }
  }
  if (fd >= 0) ::close(fd);
  return px;
}

static uint16_t artKept;             // pressed while a thumbnail was decoding
static uint8_t artKey;               // and typed

// Loads missing thumbnails of the page on screen for about 50 ms, or until
// there is input.
static void artStep() {
  if (!gridOn()) return;
  const uint32_t began = millis();
  const int first = (sel / GRID_PER) * GRID_PER;
  for (int i = first; i < first + GRID_PER && i < (int)entries.size(); i++) {
    if (entries[i].type != E_FILE) continue;
    const char *n = entries[i].name.c_str();
    const FileKind kind = kindOf(n);
    if (!(kind == K_IMG || kind == K_CBZ || hasExt(n, ".avi") || hasExt(n, ".mp3"))) continue;
    const std::string path = pathOf(entries[i]);
    if (artFind(path)) continue;
    int w = 0, h = 0;
    decodeYields = true;
    keptKeys = 0;
    uint16_t *px = artMake(path, w, h);
    decodeYields = false;
    artKept |= keptKeys;
    keptKeys = 0;
    if (!px && (artKept || startTapped)) return;     // interrupted: again later
    Art *slot = &artCache[0];
    for (Art &a : artCache)
      if (a.used < slot->used) slot = &a;
    heap_caps_free(slot->px);
    *slot = {path, px, w, h, ++artClock};            // null px: keep the icon
    drawRow(i);
    if (millis() - began >= 50) return;
    const uint16_t k = pollInput();
    artKey = kbKey;
    if (k || artKey || startTapped || mMoved || mLeft || mWheel) { artKept |= k; return; }
  }
}

// Back to the folder the search was started from.
static void searchLeave() {
  const std::string from = findFrom, pick = findFromSel;
  searching = false;
  marks.clear();
  if (from.empty()) loadRoot(findFromRow);
  else if (!loadDir(from, pick)) loadRoot();
}

static void goUp() {
  if (searching) { searchLeave(); return; }
  if (cwd.empty()) return;
  size_t slash = cwd.rfind('/');
  if (slash == 0) {                              // at /sd or /usb
    loadRoot(cwd == "/sd" ? DRIVE_SD : DRIVE_USB);
  } else {
    const std::string child = cwd.substr(slash + 1), parent = cwd.substr(0, slash);
    if (!loadDir(parent, child)) loadRoot();
  }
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

static PlayResult playPath(const std::string &path, const char *name) {
  if (kindOf(name) == K_IMG) return viewImage(path, name);
  if (hasExt(name, ".wav")) return playWav(path, name);
  if (!hasExt(name, ".mp3")) return playAvi(path, name);
  coverPx = coverLoad(path.c_str(), 80, 80, coverW, coverH);
  keptKeys = 0;
  const PlayResult r = playMp3(path, name);
  heap_caps_free(coverPx);
  coverPx = nullptr;
  return r;
}

// Plays a playlist in its own order. R1 / L1 wrap round; playing on by itself
// stops after the last item.
static void playQueue(const std::vector<std::string> q, int i) {
  const int n = q.size();
  int dir = 1, bad = 0;
  bool wrap = false;
  artClear();
  while (i >= 0 && i < n) {
    if (usbLost(q[i])) break;
    struct stat st;
    if (stat(q[i].c_str(), &st)) {                   // missing: pass over it
      if (++bad >= n) { message("Playlist", "No files found"); waitMs(1500); break; }
    } else {
      const PlayResult r = playPath(q[i], q[i].c_str() + q[i].rfind('/') + 1);
      if (r == PLAY_BAD) {
        const uint16_t k = waitMs(2500);
        if ((k & (PAD_CIRCLE | PAD_SQUARE)) || ++bad >= n) break;
        if (k & PAD_R1) dir = 1;
        if (k & PAD_L1) dir = -1;
      } else {
        bad = 0;
        if (r == PLAY_DONE && playMode == MODE_REPEAT) continue;
        if (r != PLAY_DONE && r != PLAY_NEXT && r != PLAY_PREV) break;
        dir = r == PLAY_PREV ? -1 : 1;
        wrap = r != PLAY_DONE;
      }
    }
    i += dir;
    if (wrap) i = (i + n) % n;
  }
}

// Plays/shows row, then follows R1/L1 to neighbours of the same kind. A video
// that ends on its own goes back to the browser on the same row, unless
// REPEAT 1 is on.
static void playFrom(int row) {
  int dir = 1, bad = 0;

  while (row >= 0) {
    sel = row;
    const std::string name = leafName(entries[row]);
    const std::string path = pathOf(entries[row]);
    if (usbLost(path)) break;
    const FileKind kind = kindOf(name.c_str());
    int files = 0;
    for (const auto &e : entries)
      files += e.type == E_FILE && kindOf(e.name.c_str()) == kind;

    const PlayResult r = playPath(path, name.c_str());
    if (r == PLAY_BAD) {
      uint16_t k = 0;
      if (kind == K_IMG) {             // the reason stays up until a button
        while (!(k & (PAD_CIRCLE | PAD_SQUARE | PAD_R1 | PAD_L1)) && !usbLost(path)) k = waitMs(100);
        if (usbLost(path)) break;
      } else {
        k = waitMs(2500);
      }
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

static void flashNote(const char *text) {
  footNote = text;
  noteUntil = (millis() + 2000) | 1;
  drawFooter();
}

static void openSelected() {
  if (entries.empty()) return;
  const Entry e = entries[sel];
  if (e.type == E_UP) { goUp(); return; }
  if (e.type == E_FILE) {
    const FileKind kind = kindOf(e.name.c_str());
    if (kind == K_NONE) {
      flashNote("Unsupported type (START for actions)");
      return;
    }
    artClear();                        // PSRAM back for the players and viewers
    if (kind == K_PL) {
      std::vector<std::string> q;
      m3uLoad(pathOf(e), q);
      if (q.empty()) { flashNote("No playable entries"); return; }
      playQueue(q, 0);
      drawBrowser();
      return;
    }
    if (kind == K_TXT || kind == K_CBZ) {
      if (kind == K_TXT) viewText(pathOf(e), leafName(e));
      else viewComic(pathOf(e), leafName(e));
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
  if (!loadDir(dir)) {
    message("Cannot read folder");
    waitMs(1500);
    drawBrowser();
  }
}

// ------------------------------------------------------------ file actions
// Forgets marks, clipboard and listing that belong to a drive that was pulled
// or swapped. Returns true if the screen has to be redrawn.
static bool stale(Drive d, uint32_t gen) {
  return !storageMounted(d) || storageGeneration(d) != gen;
}

static bool dropStale() {
  if (!clip.paths.empty() && stale(clip.drive, clip.gen)) clip.paths.clear();
  if (searching) {                   // keep the results of the other drive
    const size_t was = entries.size();
    for (size_t i = entries.size(); i-- > 1;) {
      const Drive d = driveOfPath(entries[i].name);
      if (stale(d, findGen[d])) entries.erase(entries.begin() + i);
    }
    if (entries.size() == was) return false;
    marks.clear();
    dragging = false;
    sel = min(sel, (int)entries.size() - 1);
    artClear();
    return true;
  }
  if (cwd.empty() || !stale(driveOfPath(cwd), cwdGen)) return false;
  loadRoot();
  return true;
}

// Marks every row from the anchor to the cursor with dragMark and puts rows
// that have left that span back as they were.
static void dragApply() {
  const int lo = min(dragAnchor, sel), hi = max(dragAnchor, sel);
  const int from = min(lo, min(dragAnchor, dragLast)), to = max(hi, max(dragAnchor, dragLast));
  for (int i = from; i <= to; i++) {
    if (entries[i].type == E_UP) continue;
    const bool want = i >= lo && i <= hi ? dragMark : (dragRows[i] & 1) != 0;
    if (want == ((dragRows[i] & 2) != 0)) continue;
    const std::string path = pathOf(entries[i]);
    if (searching && driveOfPath(path) != driveOfPath(pathOf(entries[dragAnchor]))) continue;
    const int m = markIndex(path);
    if (want && m < 0) marks.push_back(path);
    if (!want && m >= 0) marks.erase(marks.begin() + m);
    dragRows[i] ^= 2;
  }
  dragLast = sel;
}

static void dragDraw(int old) {
  if (sel / perPage() != old / perPage()) {
    drawBrowser();
  } else {
    drawHeader();                    // only rows the cursor crossed can differ
    for (int i = min(old, sel); i <= max(old, sel); i++) drawRow(i);
  }
  footNote = dragMark ? "Marking: move, then release L3" : "Unmarking: move, then release L3";
  drawFooter();
}

static void dragBegin() {
  if (cwd.empty() || entries.empty() || entries[sel].type == E_UP) return;
  if (searching && !marks.empty() && driveOfPath(marks[0]) != driveOfPath(entries[sel].name))
    marks.clear();
  dragRows.assign(entries.size(), 0);
  if (!marks.empty())
    for (size_t i = 1; i < entries.size(); i++)
      if (markIndex(pathOf(entries[i])) >= 0) dragRows[i] = 3;
  dragAnchor = dragLast = sel;
  dragMark = !(dragRows[sel] & 1);   // the first row decides for the whole drag
  dragging = true;
  dragApply();
  dragDraw(sel);
}

// Cursor keys while L3 is held. No wrap-around, so the span stays obvious.
static void dragKeys(uint16_t k) {
  const int n = entries.size(), old = sel;
  const int step = gridOn() ? 3 : 1;
  if (k & PAD_UP)    sel = max(0, sel - step);
  if (k & PAD_DOWN)  sel = min(n - 1, sel + step);
  if (k & PAD_LEFT)  sel = max(0, sel - 1);          // grid only: see loop()
  if (k & PAD_RIGHT) sel = min(n - 1, sel + 1);
  if (k & PAD_L1)    sel = max(0, sel - perPage());
  if (k & PAD_R1)    sel = min(n - 1, sel + perPage());
  if (sel == old) return;
  dragApply();
  dragDraw(old);
}

static void dragFinish() {
  dragging = false;
  footNote = nullptr;
  drawFooter();
}

// Hidden files must not stay marked, or Delete would act on things off screen.
static void toggleShowAll() {
  const std::string keep = entries[sel].name;
  const int old = sel;
  showAllFiles = !showAllFiles;
  if (!showAllFiles)
    for (size_t i = marks.size(); i-- > 0;) {
      const char *leaf = marks[i].c_str() + marks[i].rfind('/') + 1;
      struct stat st;
      if (kindOf(leaf) == K_NONE && !leftover(leaf) && stat(marks[i].c_str(), &st) == 0 &&
          !S_ISDIR(st.st_mode))
        marks.erase(marks.begin() + i);
    }
  if (!loadDir(cwd, keep, old)) loadRoot();
}

// A boxed list. Returns the chosen row, or -1 for Circle / Square.
// `all` (may be null) is a Triangle toggle: "do the same for the rest".
static int popup(const char *title, const char *note, const char *const *items, int n,
                 bool *all) {
  const int vis = min(n, 10);
  const int h = 40 + vis * 18 + (all ? 12 : 0), y = (SCR_H - h) / 2;
  const Canvas cv = screenCv();
  if (popupPlain) cvFill(cv, 0, 0, SCR_W, SCR_H, T_BG);
  else {
    composeBrowser();
    // Blank whole rows behind the box, so no half letters show beside it.
    int top = y - 4, bottom = y + h + 4;
    const int listEnd = LIST_Y + ROWS * ROW_H;
    top = top < LIST_Y ? 0 : LIST_Y + (top - LIST_Y) / ROW_H * ROW_H;
    bottom = bottom >= listEnd ? SCR_H : LIST_Y + (bottom - LIST_Y + ROW_H - 1) / ROW_H * ROW_H;
    if (gridOn()) { top = LIST_Y; bottom = listEnd; }  // no half cells beside the box
    cvFill(cv, 0, top, SCR_W, bottom - top, T_BG);
  }
  cvFill(cv, 12, y, 296, h, T_ACC);
  cvFill(cv, 13, y + 1, 294, h - 2, T_BAR);
  cvUtf8(cv, 22, y + 3, fitText(title, 276, true, 0), T_TEXT, true);
  cvUtf8(cv, 22, y + 20, fitText(note, 276, false, 8), T_ACC, false);
  cvFill(cv, 18, y + 36, 284, 1, T_LINE);
  int at = 0, skip = 0;
  bool dirty = true, first = true;
  mouseFlush();
  Repeat r = {0, 0};
  r.last = heldVertical(64);         // a held direction does not move at once
  r.next = millis() + REPEAT_FIRST;
  for (;;) {
    if (dirty) {
      skip = constrain(skip, max(0, at - vis + 1), at);  // hovering never scrolls
      for (int i = skip; i < skip + vis; i++) {
        const int iy = y + 38 + (i - skip) * 18;
        cvFill(cv, 18, iy, 284, 18, i == at ? T_SEL : T_BAR);
        if (i == at) cvFill(cv, 18, iy + 2, 3, 14, T_ACC);
        cvUtf8(cv, 26, iy, items[i], i == at ? C_WHITE : T_TEXT, true);
      }
      if (all) {
        cvFill(cv, 18, y + h - 13, 284, 12, T_BAR);
        cvGlyphs(cv, 20, y + h - 13, *all ? "Triangle: apply to all remaining [X]"
                                          : "Triangle: apply to all remaining [ ]", T_MUTED);
      }
      if (first) blit(0, SCR_H);
      else blit(y, h);
      first = false;
      dirty = false;
    }
    const uint16_t k = pollInput();
    if (k & (PAD_CIRCLE | PAD_SQUARE)) return -1;
    if (k & PAD_CROSS) return at;
    const int under = popupHit(mouseX(), mouseY(), y, skip, vis);
    if (mouseMoved() && under >= 0 && under != at) { at = under; dirty = true; }
    const int wheel = mouseWheel();
    if (wheel) { at = constrain(at + wheel, 0, n - 1); dirty = true; }
    if (mouseClick()) {
      if (under >= 0) return under;
      if (all && mouseY() >= y + h - 13 && mouseY() < y + h) { *all = !*all; dirty = true; }
    }
    if (all && (k & PAD_TRIANGLE)) { *all = !*all; dirty = true; }
    const int step = repeatStep(r, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY);
    if (step) { at = (at + step + n) % n; dirty = true; }
    delay(5);
  }
}

// Error or result banner; stays until a button is pressed.
static void banner(uint16_t color, const char *a, const char *b) {
  const Canvas c = screenCv();
  cvFill(c, 0, 70, SCR_W, 100, color);
  cvUtf8(c, 8, 80, fitText(a, 300, true, 0), C_WHITE, true);
  cvUtf8(c, 8, 110, fitText(b, 300, true, 4), C_WHITE, true);
  cvGlyphs(c, 8, 152, "Press X or O", T_TEXT);
  blit(70, 100);
  mouseFlush();
  while (!(pollInput() & (PAD_CROSS | PAD_CIRCLE | PAD_SQUARE)) && !mouseClick()) delay(10);
}

static const char *fsText(FsResult r) {
  switch (r) {
    case FS_EXISTS:    return "Name already exists";
    case FS_SAME:      return "Source is this folder";
    case FS_INTO_SELF: return "Folder into itself";
    case FS_TYPE:      return "File/folder name clash";
    case FS_LIMIT:     return "Path too long or deep";
    case FS_NO_SPACE:  return "Not enough free space";
    case FS_PROTECTED: return "Write protected";
    case FS_GONE:      return "Drive was unplugged";
    case FS_VERIFY:    return "Copy failed the check";
    case FS_KEPT:      return "Copied; original kept";
    case FS_CANCELLED: return "Cancelled";
    default:           return "Read/write error";
  }
}

static const char *jobTitle = "";
static uint32_t jobDrawn = 0;
static bool jobBytes = true;         // done / total are bytes, not items

static void jobScreen(const char *title, bool bytes) {
  jobTitle = title;
  jobBytes = bytes;
  jobDrawn = 0;
  screenFill(C_BLACK);
  curDirect();
  gfx->fillRect(0, 30, SCR_W, 34, 0xA000);
  gfx->setTextSize(2);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(10, 39);
  gfx->print(jobTitle);
  gfx->setTextSize(1);
  gfx->setCursor(10, 210);
  gfx->print("Circle: cancel");
}

static bool jobTick(FsJob &job) {
  if (pollInput() & PAD_CIRCLE) return false;
  if (menuWanted) return false;
  if (!jobDrawn || millis() - jobDrawn > 250) {
    jobDrawn = millis() | 1;
    const unsigned pct = job.total ? (unsigned)(min(job.done, job.total) * 100 / job.total) : 0;
    curDirect();
    gfx->fillRect(0, 108, SCR_W, 74, C_BLACK);
    cvFill(screenCv(), 0, 82, SCR_W, 24, C_BLACK);
    cvUtf8(screenCv(), 10, 85, fitText(job.name, 300, true, 8), C_WHITE, true);
    blit(82, 24);
    gfx->setTextSize(2);
    gfx->setTextColor(C_WHITE);
    gfx->setCursor(10, 116);
    gfx->printf("%u%%", pct);
    gfx->setCursor(10, 144);
    char a[12], b[12];
    if (jobBytes) {
      sizeText(a, sizeof(a), job.done);
      sizeText(b, sizeof(b), job.total);
      gfx->printf("%s / %s", a, b);
    } else {
      gfx->printf("%u / %u items", (unsigned)job.done, (unsigned)job.total);
    }
    gfx->drawRect(10, 170, 300, 8, C_GRAY);
    gfx->fillRect(11, 171, 298 * pct / 100, 6, C_GREEN);
  }
  delay(1);
  return true;
}

static bool keepMeasuring() {
  static uint32_t n = 0;
  if (++n % 8 == 0) delay(1);
  return !(pollInput() & (PAD_CIRCLE | PAD_SQUARE));
}

// The marked items, or the highlighted one. Items inside a marked folder are
// left out, so nothing is handled twice.
static std::vector<std::string> targets() {
  std::vector<std::string> all = marks, out;
  if (all.empty() && !cwd.empty() && !entries.empty() && entries[sel].type != E_UP)
    all.push_back(pathOf(entries[sel]));
  for (const std::string &p : all) {
    bool inside = false;
    for (const std::string &q : all)
      inside |= p.size() > q.size() && p[q.size()] == '/' && p.compare(0, q.size(), q) == 0;
    if (!inside) out.push_back(p);
  }
  return out;
}

static const char *leafOf(const std::string &p) { return p.c_str() + p.rfind('/') + 1; }

// Re-reads the folder (or the nearest one that still exists) after a change.
static void refresh(const std::string &select) {
  const int old = sel;
  const Drive d = driveOfPath(cwd);
  std::string dir = cwd;
  space[DRIVE_SD].valid = space[DRIVE_USB].valid = false;
  marks.clear();
  if (searching) {                   // drop what was moved or deleted
    struct stat st;
    for (size_t i = entries.size(); i-- > 1;)
      if (stat(entries[i].name.c_str(), &st)) entries.erase(entries.begin() + i);
    sel = constrain(old, 0, (int)entries.size() - 1);
    artClear();
    drawBrowser();
    return;
  }
  if (stale(d, cwdGen)) { loadRoot(); return; }
  while (!loadDir(dir, select, old)) {
    const size_t slash = dir.rfind('/');
    if (slash == 0) { loadRoot(); return; }
    dir.resize(slash);
  }
}

static void beginWrite() { writing = true; menuWanted = false; }

static void endWrite() {
  if (ringDirty) ringSave();
  writing = false;
  if (menuWanted) { menuWanted = false; backToMenu(); }
}

// Drops clipboard entries whose source no longer exists (moved or deleted).
static void pruneClip() {
  struct stat st;
  std::vector<std::string> left;
  for (const std::string &p : clip.paths)
    if (stat(p.c_str(), &st) == 0) left.push_back(p);
  clip.paths = left;
}

// After a Paste or Delete, so ROOT has current numbers.
static void measureSpace(Drive d) {
  if (menuWanted || !storageMounted(d)) return;
  message("Reading free space...");
  spaceOf(d);
}

static void pasteClip() {
  const std::string dst = cwd;
  const bool move = clip.move;
  if (stale(clip.drive, clip.gen)) {
    banner(0xA000, "Paste failed", "Source drive changed");
    clip.paths.clear();
    return;
  }
  const Drive to = driveOfPath(dst), from = clip.drive;
  message("Checking...", "O: cancel");
  FsStats need = {};
  for (const std::string &p : clip.paths) {
    const FsResult r = fsMeasure(p, need, keepMeasuring);
    if (r == FS_CANCELLED) return;
    if (r != FS_OK) { banner(0xA000, fsText(r), leafOf(p)); return; }
  }
  if (!move || clip.drive != to) {             // a rename needs no room
    uint64_t total = 0, avail = 0;
    if (!storageSpace(to, total, avail)) { banner(0xA000, "Paste failed", "Cannot read drive"); return; }
    if (need.needed > avail) {
      char a[12], b[12], line[40];
      sizeText(a, sizeof(a), need.needed);
      sizeText(b, sizeof(b), avail);
      snprintf(line, sizeof(line), "need %s, free %s", a, b);
      banner(0xA000, "Not enough free space", line);
      return;
    }
  }

  FsJob job = {ioBuf, IO_BUF_SZ, 0, need.bytes, 0, "", jobTick, ringMoved};
  const char *title = "WRITING - DO NOT UNPLUG";
  FsClash same = CLASH_ASK;            // chosen "for all remaining"
  FsResult r = FS_OK;
  std::string failed;
  beginWrite();
  jobScreen(title, true);
  for (const std::string &p : clip.paths) {
    r = fsPaste(p, dst, move, same, job);
    if (r == FS_EXISTS) {
      static const char *const opts[] = {"Auto-rename", "Skip", "Overwrite / merge", "Cancel all"};
      static const FsClash act[] = {CLASH_RENAME, CLASH_SKIP, CLASH_OVERWRITE};
      bool all = false;
      const int c = popup("Name already exists", leafOf(p), opts, 4, &all);
      if (c < 0 || c == 3) {
        r = FS_CANCELLED;
      } else {
        if (all) same = act[c];
        jobScreen(title, true);
        r = fsPaste(p, dst, move, act[c], job);
      }
    }
    if (r != FS_OK) { failed = leafOf(p); break; }
    if (ringDirty) ringSave();
  }
  writing = false;                     // nothing is open any more
  if (menuWanted) {}                   // leaving for the boot menu: no banner
  else if (r != FS_OK) banner(0xA000, fsText(r), failed.c_str());
  else if (job.skipped) banner(C_NAVY, "Done", "Some items skipped");
  if (move) pruneClip();               // keep only what is still to be moved
  refresh("");
  measureSpace(to);
  if (move && from != to) measureSpace(from);
  endWrite();
}

static void deleteItems(const std::vector<std::string> &items) {
  message("Checking...", "O: cancel");
  FsStats s = {};
  for (const std::string &p : items) {
    const FsResult r = fsMeasure(p, s, keepMeasuring);
    if (r == FS_CANCELLED) return;
    if (r != FS_OK) { banner(0xA000, fsText(r), leafOf(p)); return; }
  }
  char title[32], note[64];
  snprintf(title, sizeof(title), "Delete %u file%s?", (unsigned)s.files, s.files == 1 ? "" : "s");
  if (items.size() == 1)
    snprintf(note, sizeof(note), "%.30s (%u folders)", leafOf(items[0]), (unsigned)s.dirs);
  else
    snprintf(note, sizeof(note), "%u items, %u folders, hidden files too",
             (unsigned)items.size(), (unsigned)s.dirs);
  static const char *const opts[] = {"Cancel", "Confirm Delete"};
  if (popup(title, note, opts, 2, nullptr) != 1) return;

  FsJob job = {nullptr, 0, 0, (uint64_t)s.files + s.dirs, 0, "", jobTick, ringMoved};
  FsResult r = FS_OK;
  beginWrite();
  jobScreen("DELETING - DO NOT UNPLUG", false);
  for (const std::string &p : items) {
    r = fsDelete(p, job);
    if (ringDirty) ringSave();
    if (r != FS_OK) break;
  }
  writing = false;
  if (r != FS_OK && !menuWanted) banner(0xA000, fsText(r), job.name.c_str());
  pruneClip();
  const Drive d = driveOfPath(items[0]);
  refresh("");
  measureSpace(d);
  endWrite();
}

static void properties(const std::vector<std::string> &items) {
  const bool root = cwd.empty();
  if (searching && items.empty()) return;            // ".." is not a folder here
  const Drive d = root ? (Drive)sel : driveOfPath(searching ? items[0] : cwd);
  FsStats s = {};
  struct stat st = {};
  std::vector<std::string> list = items;
  if (list.empty() && !root) list.push_back(cwd);      // ".." = this folder
  message("Reading...", "O: cancel");
  for (const std::string &p : list) {
    const FsResult r = fsMeasure(p, s, keepMeasuring);
    if (r == FS_CANCELLED) return;
    if (r != FS_OK) { banner(0xA000, fsText(r), leafOf(p)); return; }
  }
  const Canvas cv = screenCv();
  cvFill(cv, 0, 0, SCR_W, SCR_H, C_BLACK);
  int y = 8;
  auto line = [&](const std::string &text) {
    cvUtf8(cv, 6, y, text, C_WHITE, false);
    y += 16;
  };
  char buf[64], a[12], b[12];
  if (list.size() == 1) {
    const std::string &p = list[0];
    const bool isDir = stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
    line("Path:");
    for (size_t from = 0, to = 0; from < p.size() && y < 110; from = to) {
      while (to < p.size() && textW(p.substr(from, utf8Next(p, to) - from), false) <= 306)
        to = utf8Next(p, to);
      line(p.substr(from, to - from));
    }
    const char *dot = strrchr(leafOf(p), '.');
    snprintf(buf, sizeof(buf), "Type: %s %s", isDir ? "folder" : "file",
             !isDir && dot ? dot + 1 : "");
    line(buf);
    time_t t = st.st_mtime;
    struct tm tmv;
    if (localtime_r(&t, &tmv) && tmv.tm_year > 80)
      strftime(buf, sizeof(buf), "Modified: %Y-%m-%d %H:%M", &tmv);
    else
      snprintf(buf, sizeof(buf), "Modified: not set");
    line(buf);
  } else if (!list.empty()) {
    snprintf(buf, sizeof(buf), "%u marked items", (unsigned)list.size());
    line(buf);
  }
  if (!list.empty()) {
    sizeText(a, sizeof(a), s.bytes);
    snprintf(buf, sizeof(buf), "Size: %s", a);
    line(buf);
    const unsigned self = list.size() == 1 && S_ISDIR(st.st_mode) ? 1 : 0;
    snprintf(buf, sizeof(buf), "Contains: %u files, %u folders", (unsigned)s.files,
             (unsigned)s.dirs - self);
    line(buf);
  }
  y += 8;
  const Space &sp = spaceOf(d);
  if (sp.valid) {
    sizeText(a, sizeof(a), sp.freeBytes);
    sizeText(b, sizeof(b), sp.total);
    snprintf(buf, sizeof(buf), "%s drive: %s free of %s", d == DRIVE_SD ? "SD" : "USB", a, b);
    line(buf);
  } else {
    line("Drive space: not available");
  }
  cvGlyphs(cv, 6, 224, "X or O: back", C_WHITE);
  blit(0, SCR_H);
  mouseFlush();
  while (!(pollInput() & (PAD_CROSS | PAD_CIRCLE | PAD_SQUARE)) && !mouseClick()) delay(10);
}

// ------------------------------------------------------------------- names
static const char *nameProblem(const std::string &n) {
  if (n.empty()) return "Name is empty";
  if (n.size() > 255) return "Name is too long";
  if (n[0] == '.') return "Cannot start with a dot";
  if (n[0] == ' ') return "Cannot start with space";
  if (n.back() == '.' || n.back() == ' ') return "No dot/space at the end";
  for (const char ch : n)
    if ((uint8_t)ch < 32 || ch == 127 || strchr("\\/:*?\"<>|", ch)) return "Not allowed \\/:*?\"<>|";
  if (!strcasecmp(n.c_str(), "System Volume Information")) return "Reserved name";
  return nullptr;
}

// The on-screen keys, one UTF-8 character each.
static std::vector<std::string> promptKeys(bool caps) {
  std::string all;
  if (ps2Arabic) {
    all = "ابتثجحخدذرزسشصضطظعغفقكلمنهويةىءأإآئؤ";
    all += caps ? "٠١٢٣٤٥٦٧٨٩" : "0123456789";
    all += "_-. ";
  } else {
    all = "abcdefghijklmnopqrstuvwxyz0123456789_-.() ";
    if (caps)
      for (char &ch : all) ch = toupper((uint8_t)ch);
  }
  std::vector<std::string> keys;
  for (size_t i = 0; i < all.size();) {
    const size_t next = utf8Next(all, i);
    keys.push_back(all.substr(i, next - i));
    i = next;
  }
  return keys;
}

// One key of the on-screen keyboard. row == number of letter rows: the bottom
// row. Returns the key's rectangle.
static CurRect oskKey(const Canvas &c, const std::vector<std::string> &keys, bool caps, int row, int col,
                      bool on) {
  const int rows = (keys.size() + 9) / 10;
  if (row < rows) {
    const int i = row * 10 + col, kx = 5 + col * 31, ky = 64 + row * 24;
    if (i >= (int)keys.size()) return {0, 0, 0, 0};
    cvFill(c, kx, ky, 29, 22, on ? C_WHITE : T_SEL);
    const std::string label = keys[i] == " " ? "SP" : keys[i];
    cvUtf8(c, kx + (29 - textW(label, true)) / 2, ky + 2, label, on ? C_BLACK : C_WHITE, true);
    return {kx, ky, 29, 22};
  }
  static const char *const fn[OSK_FN] = {"EN/AR", "Caps", "<-", "->", "Bksp", "OK", "Cancel"};
  const int kx = OSK_FN_X[col], ky = 64 + rows * 24 + 2, kw = oskFnW(col);
  cvFill(c, kx, ky, kw, 22, on ? C_WHITE : col == 1 && caps ? C_DKGRN : T_SEL);
  cvUtf8(c, kx + (kw - textW(fn[col], false)) / 2, ky + 3, fn[col], on ? C_BLACK : C_WHITE, false);
  return {kx, ky, kw, 22};
}

// Moves the highlight: only the two keys involved are sent to the panel.
static void oskHover(const std::vector<std::string> &keys, bool caps, int row0, int col0, int row1,
                     int col1) {
  static uint16_t box[60 * 22];
  for (int i = 0; i < 2; i++) {
    const CurRect r = oskKey(screenCv(), keys, caps, i ? row1 : row0, i ? col1 : col0, i);
    for (int y = 0; y < r.h; y++)
      memcpy(box + y * r.w, fb[0] + (size_t)(r.y + y) * SCR_W + r.x, r.w * 2);
    if (r.w) panelPush(r.x, r.y, box, r.w, r.h);
  }
}

static void drawPrompt(const char *title, const std::string &text, size_t cur, bool osk,
                       bool caps, int row, int col) {
  const Canvas c = screenCv();
  cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
  cvFill(c, 0, 0, SCR_W, 23, T_BAR);
  cvUtf8(c, 6, 3, title, T_ACC, true);
  cvUtf8(c, 290, 3, ps2Arabic ? "AR" : "EN", C_YELLOW, true);

  cvFill(c, 4, 29, 312, 28, T_LINE);
  cvFill(c, 5, 30, 310, 26, T_BAR);
  std::vector<Cell> cells;
  const int at = layoutText(text, cur, cells);
  int width = 0, cursorX = 0;
  for (size_t i = 0; i < cells.size(); i++) {
    if ((int)i < at) cursorX += 12;
    width += 12;
  }
  int x = textRtl(text) ? 308 - width : 10;          // Arabic names hug the right
  if (x + cursorX < 10) x = 10 - cursorX;            // keep the cursor in view
  if (x + cursorX > 308) x = 308 - cursorX;
  for (const Cell &t : cells) {
    if (x >= 7 && x <= 301) cvCell(c, x, 34, t, C_WHITE, true);
    x += 12;
  }
  cvFill(c, x - width + cursorX - 1, 33, 2, 20, C_YELLOW);

  if (!osk) {
    cvGlyphs(c, 40, 90, "Type on the keyboard", C_WHITE);
    cvGlyphs(c, 40, 110, "Enter: OK      Esc: cancel", C_GRAY);
    cvGlyphs(c, 40, 126, "Alt+Shift or F12: EN / AR", C_GRAY);
    cvGlyphs(c, 40, 142, "Any pad button: on-screen keys", C_GRAY);
  } else {
    const std::vector<std::string> keys = promptKeys(caps);
    const int n = keys.size(), rows = (n + 9) / 10;
    for (int i = 0; i < n; i++)
      oskKey(c, keys, caps, i / 10, i % 10, row == i / 10 && col == i % 10);
    for (int i = 0; i < OSK_FN; i++) oskKey(c, keys, caps, rows, i, row == rows && col == i);
    cvGlyphs(c, 4, 214, "Or just type on a PS/2 keyboard", C_GRAY);
    cvGlyphs(c, 2, 227, "[]:erase L1/R1:cursor TRI:EN/AR START:ok O:cancel", C_GRAY);
  }
  blit(0, SCR_H);
}

// The byte position one step to the left or right of `cur` as seen on screen,
// also where Arabic and Latin are mixed.
static size_t caretStep(const std::string &s, size_t cur, bool left) {
  std::vector<Cell> cells;
  const int at = layoutText(s, cur, cells);
  size_t best = cur, bestFar = 0;
  int bestAt = 0;
  for (size_t p = 0;; p = utf8Next(s, p)) {
    const int v = layoutText(s, p, cells);
    if (left ? v < at : v > at) {
      const size_t far = p > cur ? p - cur : cur - p;
      if (best == cur || (left ? v > bestAt : v < bestAt) || (v == bestAt && far < bestFar)) {
        best = p;
        bestAt = v;
        bestFar = far;
      }
    }
    if (p >= s.size()) break;
  }
  return best;
}

// Edits `name` for an entry of `dir`. `original` is empty for a new folder.
// Returns false on cancel, or when a rename changes nothing.
static bool namePrompt(const char *title, const std::string &dir, const std::string &original,
                       std::string &name) {
  enum Act { NA_NONE, NA_OK, NA_CANCEL, NA_INSERT, NA_ERASE, NA_DEL, NA_LEFT, NA_RIGHT, NA_HOME, NA_END };
  std::string text = name;
  size_t cur = text.size();
  struct stat st;
  const size_t dot = text.rfind('.');
  if (!original.empty() && dot != std::string::npos && dot &&
      !(stat((dir + "/" + original).c_str(), &st) == 0 && S_ISDIR(st.st_mode)))
    cur = dot;                       // just before ".ext"
  bool osk = !ps2Present() || ps2mAlive(), caps = false, dirty = true, result = false;
  mouseFlush();
  int row = 0, col = 0;
  Repeat rv = {heldVertical(64), millis() + REPEAT_FIRST}, rh = {heldHorizontal(64), millis() + REPEAT_FIRST};
  // Only typing, erasing and caret keys repeat; OK, Cancel, EN/AR and Caps never.
  // id: 0x100 + key held by the mouse, 0x200 + key held by Cross, 0x300.. pad.
  Hold hold = {0, 0};
  Act holdAct = NA_NONE;
  std::string holdIns;
  Ps2Event e;
  while (ps2Next(e)) {}              // nothing typed earlier belongs here
  typing = true;
  startTapped = false;
  std::vector<std::string> keys;     // built once per layout, not on every pass
  int layout = -1;
  auto keysNow = [&]() -> const std::vector<std::string> & {
    const int want = (ps2Arabic ? 2 : 0) | (caps ? 1 : 0);
    if (want != layout) { keys = promptKeys(caps); layout = want; }
    return keys;
  };
  for (;;) {
    if (dirty) { drawPrompt(title, text, cur, osk, caps, row, col); dirty = false; }
    if (driveOfPath(dir) == DRIVE_USB && storageUsbRemoved()) break;
    Act act = NA_NONE;
    std::string ins;
    uint16_t k = pollInput();
    bool clicked = false;
    {                                                // hover highlights, click types
      const bool moved = mouseMoved(), click = mouseClick();
      mouseWheel();
      int r = 0, c = 0;
      if (click && !osk) {
        osk = dirty = true;
      } else if ((moved || click) && osk &&
                 oskHit(mouseX(), mouseY(), keysNow().size(), r, c)) {
        if (r != row || c != col) {
          if (click || dirty) dirty = true;
          else oskHover(keysNow(), caps, row, col, r, c);
          row = r;
          col = c;
        }
        if (click) { k |= PAD_CROSS; clicked = true; }
      }
    }
    bool typed = ps2Present() && ps2Next(e);
    // A slow redraw must not leave queued repeats running on after the release.
    while (typed && e.repeat && ps2Pending()) typed = ps2Next(e);
    if (k || typed) hold.id = 0;
    if (typed) {
      osk = false;
      dirty = true;
      switch (e.key) {
        case K2_CHAR:  act = NA_INSERT; ins = e.text; break;
        case K2_ENTER: if (!e.repeat) act = NA_OK; break;
        case K2_ESC:   act = NA_CANCEL; break;
        case K2_BKSP:  act = NA_ERASE; break;
        case K2_DEL:   act = NA_DEL; break;
        case K2_LEFT:  act = NA_LEFT; break;
        case K2_RIGHT: act = NA_RIGHT; break;
        case K2_HOME:  act = NA_HOME; break;
        case K2_END:   act = NA_END; break;
        default: break;
      }
    }
    const int v = repeatStep(rv, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY);
    const int h = repeatStep(rh, heldHorizontal(64), REPEAT_FIRST, REPEAT_EVERY);
    if (startTapped) { startTapped = false; act = NA_OK; }
    else if (k & PAD_CIRCLE) act = NA_CANCEL;
    else if (k & (PAD_SQUARE | PAD_L1 | PAD_R1)) {
      const int which = k & PAD_SQUARE ? 0 : k & PAD_L1 ? 1 : 2;
      const uint16_t bit = which == 0 ? PAD_SQUARE : which == 1 ? PAD_L1 : PAD_R1;
      act = which == 0 ? NA_ERASE : which == 1 ? NA_LEFT : NA_RIGHT;
      if (padHeld & bit) { holdArm(hold, 0x300 + which); holdAct = act; holdIns.clear(); }
    }
    else if (k & PAD_TRIANGLE) { ps2Arabic = !ps2Arabic; dirty = true; }
    else if (v || h || (k & PAD_CROSS)) {
      dirty = true;
      if (!osk) {
        osk = true;                  // the first press only brings the keys up
      } else {
        const std::vector<std::string> &keys = keysNow();
        const int n = keys.size(), rows = (n + 9) / 10;
        if (v) {
          const bool fromFn = row == rows;
          row = (row + v + rows + 1) % (rows + 1);
          if (row == rows && !fromFn) col = oskFnAt(5 + col * 31 + 14);      // stay underneath
          else if (row != rows && fromFn) col = (OSK_FN_X[col] + oskFnW(col) / 2 - 5) / 31;
        }
        const int len = row == rows ? OSK_FN : min(10, n - row * 10);
        col = h ? (min(col, len - 1) + h + len) % len : min(col, len - 1);
        if ((k & PAD_CROSS) && !v && !h) {
          if (row < rows) { act = NA_INSERT; ins = keys[row * 10 + col]; }
          else if (col == 0) ps2Arabic = !ps2Arabic;
          else if (col == 1) caps = !caps;
          else act = col == 2 ? NA_LEFT : col == 3 ? NA_RIGHT : col == 4 ? NA_ERASE
                   : col == 5 ? NA_OK : NA_CANCEL;
          if (act == NA_INSERT || act == NA_ERASE || act == NA_LEFT || act == NA_RIGHT) {
            const int key = row * 16 + col;
            if (clicked) holdArm(hold, 0x100 + key);
            else if (padHeld & PAD_CROSS) holdArm(hold, 0x200 + key);
            holdAct = act;
            holdIns = ins;
          }
        }
      }
    }
    // the key grids differ in size between languages
    const int count = keysNow().size(), rows = (count + 9) / 10;
    row = min(row, rows);
    col = min(col, (row == rows ? OSK_FN : min(10, count - row * 10)) - 1);

    if (act == NA_NONE && hold.id) {
      const int key = hold.id & 255;
      int down = 0, r = 0, c = 0;
      if (hold.id < 0x200) {                          // only while still over that key
        if (mHeld && oskHit(mouseX(), mouseY(), count, r, c) && r * 16 + c == key) down = hold.id;
      } else if (hold.id < 0x300) {
        if ((padHeld & PAD_CROSS) && row * 16 + col == key) down = hold.id;
      } else if (padHeld & (key == 0 ? PAD_SQUARE : key == 1 ? PAD_L1 : PAD_R1)) {
        down = hold.id;
      }
      if (holdDue(hold, down)) { act = holdAct; ins = holdIns; }
    }

    if (act != NA_NONE) dirty = true;
    if (act == NA_CANCEL) break;
    if (act == NA_INSERT && text.size() + ins.size() <= 255) {
      text.insert(cur, ins);
      cur += ins.size();
    } else if (act == NA_ERASE && cur) {
      const size_t from = utf8Prev(text, cur);
      text.erase(from, cur - from);
      cur = from;
    } else if (act == NA_DEL && cur < text.size()) {
      text.erase(cur, utf8Next(text, cur) - cur);
    } else if (act == NA_LEFT || act == NA_RIGHT) {
      // every arrow moves the way it points on screen, also in Arabic
      cur = caretStep(text, cur, act == NA_LEFT);
    } else if (act == NA_HOME) {
      cur = 0;
    } else if (act == NA_END) {
      cur = text.size();
    } else if (act == NA_OK) {
      if (dir.empty()) { name = text; result = true; break; }   // free text
      if (!original.empty() && text == original) break;
      const char *problem = nameProblem(text);
      const std::string full = dir + "/" + text;
      if (!problem && full.size() > 500) problem = "Path is too long";
      if (!problem && stat(full.c_str(), &st) == 0 &&
          (original.empty() || strcasecmp(text.c_str(), original.c_str())))
        problem = "Name already exists";
      if (!problem) { name = text; result = true; break; }
      typing = false;
      banner(0xA000, problem, text.c_str());
      typing = true;
    }
    delay(5);
  }
  typing = false;
  startTapped = false;
  kbKey = 0;
  return result;
}

static const char *pendingNote = nullptr;   // shown after the next full redraw

// Rewrites a stored path if it is, or lies inside, the renamed entry.
static void repath(std::string &p, const std::string &from, const std::string &to) {
  if (p.compare(0, from.size(), from) == 0 && (p.size() == from.size() || p[from.size()] == '/'))
    p = to + p.substr(from.size());
}

static void renameItem(const std::string path) {
  const size_t slash = path.rfind('/');
  const std::string dir = path.substr(0, slash), original = path.substr(slash + 1);
  std::string name = original;
  if (!namePrompt("Rename", dir, original, name)) return;
  const std::string to = dir + "/" + name;
  const std::string keep = entries[sel].name;
  const int old = sel;
  FsJob job = {nullptr, 0, 0, 0, 0, "", nullptr, ringMoved};
  beginWrite();
  const FsResult r = fsRename(path, name, job);
  if (ringDirty) ringSave();
  writing = false;
  if (r != FS_OK) {
    banner(0xA000, "Rename failed", fsText(r));
  } else {
    for (std::string &p : marks) repath(p, path, to);
    for (std::string &p : clip.paths) repath(p, path, to);
    repath(cwd, path, to);
    space[driveOfPath(to)].valid = false;
  }
  if (searching) {
    if (r == FS_OK) {
      for (Entry &en : entries)
        if (en.name == path) { en.name = to; en.sized = false; }
      resort();
    }
    artClear();
    drawBrowser();
    endWrite();
    return;
  }
  const bool here = r == FS_OK && cwd == dir;
  if (!loadDir(cwd, here ? name : keep, old)) {
    loadRoot();
  } else {
    if (here) {
      // a new extension may have hidden it: hidden files are never left marked
      if (entries[sel].name != name) {
        const int m = markIndex(to);
        if (m >= 0) marks.erase(marks.begin() + m);
        pendingNote = "Renamed (now hidden: unsupported type)";
      }
    }
  }
  endWrite();
}

static void newFolder() {
  std::string name = fsNextFolderName(cwd);
  if (!namePrompt("New folder", cwd, "", name)) return;
  beginWrite();
  const FsResult r = fsNewFolder(cwd, name);
  writing = false;
  if (r != FS_OK) banner(0xA000, "New folder failed", fsText(r));
  refresh(name);
  endWrite();
}

static void showPendingNote() {
  if (pendingNote) flashNote(pendingNote);
  pendingNote = nullptr;
}

// Walks the drives with a stack of its own. Stops on O / Esc / right click,
// keeping what was found.
static void findScan(const std::vector<std::string> &roots, int filter, const std::u32string &needle,
                     std::vector<Entry> &out, bool &cut) {
  std::vector<std::pair<std::string, uint8_t>> todo;
  for (size_t i = roots.size(); i-- > 0;) todo.push_back({roots[i], 1});
  uint32_t shown = millis() - 1000, seen = 0;
  bool stop = false;
  while (!todo.empty() && !stop) {
    const std::pair<std::string, uint8_t> at = todo.back();
    todo.pop_back();
    DIR *d = opendir(at.first.c_str());
    if (!d) continue;
    for (;;) {
      if (!(seen++ % 16)) {
        if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) { stop = true; break; }
        if (usbLost(at.first)) break;
        if (millis() - shown > 250) {
          shown = millis();
          char line[48];
          snprintf(line, sizeof(line), "Scanning... %u found   O/Esc: stop", (unsigned)out.size());
          const Canvas c = screenCv();
          cvFill(c, 0, 96, SCR_W, 48, T_BAR);
          cvGlyphs(c, 8, 114, line, T_TEXT);
          blit(96, 48);
          delay(1);
        }
      }
      dirent *e = readdir(d);
      if (!e) break;
      const char *n = e->d_name;
      if (n[0] == '.' || !strcasecmp(n, "System Volume Information")) continue;
      const bool isDir = e->d_type == DT_DIR;
      if (!isDir && !searchMatch(n, filter, needle, showAllFiles)) continue;
      const std::string path = at.first + "/" + n;
      if (path.size() > 500) continue;
      if (isDir) {
        if (at.second < FIND_DEPTH && todo.size() < 1024) todo.push_back({path, (uint8_t)(at.second + 1)});
        else cut = true;
      } else {
        if (out.size() >= MAX_ENTRIES) { cut = stop = true; break; }
        out.push_back({path, E_FILE, 0, 0, false});
      }
    }
    closedir(d);
  }
}

// Asks where, what and which name, then shows the matches in the browser.
static void searchStart() {
  searchAsked = false;
  const bool sd = storageMounted(DRIVE_SD), usb = storageMounted(DRIVE_USB);
  if (!sd && !usb) {
    message("No drive to search");
    waitMs(1500);
    drawBrowser();
    return;
  }
  std::vector<std::string> scopes;
  if (sd && usb) scopes.push_back("Both drives");
  if (sd) scopes.push_back("SD only");
  if (usb) scopes.push_back("USB only");
  int s = 0, f = 0;
  const std::vector<std::string> kinds(FIND_KINDS, FIND_KINDS + FIND_KIND_N);
  std::string query;
  if (listPick("Search: where", scopes, s, "X:select  O:back") != PAD_CROSS ||
      listPick("Search: what", kinds, f, "X:select  O:back") != PAD_CROSS ||
      !namePrompt("Name contains (empty: all)", "", "", query)) {
    drawBrowser();
    return;
  }
  std::vector<std::string> roots;
  if (scopes[s] != "USB only" && sd) roots.push_back("/sd");
  if (scopes[s] != "SD only" && usb) roots.push_back("/usb");
  if (!searching) {
    findFrom = cwd;
    findFromRow = sel;
    findFromSel = !cwd.empty() && sel < (int)entries.size() ? entries[sel].name : "";
  }
  std::u32string needle;
  foldUtf8((const uint8_t *)query.data(), query.size(), needle);
  findGen[DRIVE_SD] = storageGeneration(DRIVE_SD);
  findGen[DRIVE_USB] = storageGeneration(DRIVE_USB);
  std::vector<Entry> found = {{"..", E_UP, 0, 0, false}};
  std::vector<Entry> hits;
  bool cut = false;
  findScan(roots, f, needle, hits, cut);
  found.insert(found.end(), hits.begin(), hits.end());
  searching = true;
  cwd = "?";
  findTitle = "Search: " + kinds[f] + (query.empty() ? "" : " " + query);
  entries.swap(found);
  marks.clear();
  dragging = timesLoaded = false;
  listCut = cut;
  artClear();
  sel = 0;
  sortEntries();
  sel = entries.size() > 1 ? 1 : 0;
  drawBrowser();
}

// Keys with no pad equivalent. Returns true if the key was used up.
static bool browserKey(uint8_t key) {
  const int n = entries.size();
  if (key == K2_CHAR) {
    if (!strcmp(kbText, "+") || !strcmp(kbText, "=") || !strcmp(kbText, "-")) return false;
    if (!strcmp(kbText, " ")) {
      dragBegin();                   // same as a tap on L3
      if (dragging) dragFinish();
      return true;
    }
    if (!strcmp(kbText, "/")) { searchStart(); return true; }
    const size_t len = strlen(kbText);               // jump to the next such name
    for (int i = 1; i <= n; i++) {
      const int at = (sel + i) % n;
      if (strncasecmp(leafName(entries[at]), kbText, len)) continue;
      sel = at;
      drawBrowser();
      break;
    }
    return true;
  }
  if (key == K2_HOME || key == K2_END) {
    sel = key == K2_HOME ? min(cwd.empty() ? 0 : 1, n - 1) : n - 1;
    drawBrowser();
    return true;
  }
  if (cwd.empty()) return true;
  const std::vector<std::string> t = targets();
  if (key == K2_DEL && !t.empty()) deleteItems(t);
  else if (key == K2_F2 && t.size() == 1) renameItem(t[0]);
  else return true;
  drawBrowser();
  showPendingNote();
  return true;
}

// Writes a new .m3u8 in the current folder. Never replaces a file.
static void savePlaylist() {
  std::string name = "Playlist";
  if (!namePrompt("Save playlist", cwd, "", name)) return;
  if (!hasExt(name.c_str(), ".m3u8") && !hasExt(name.c_str(), ".m3u")) name += ".m3u8";
  const std::string path = cwd + "/" + name;
  struct stat st;
  beginWrite();
  const FsResult r = name.size() > 255 ? FS_LIMIT : !stat(path.c_str(), &st) ? FS_EXISTS
                                     : fsWriteText(path, m3uText(cwd, plist));
  writing = false;
  if (r != FS_OK) banner(0xA000, "Save failed", fsText(r));
  refresh(name);
  endWrite();
}

// The playlist queue: play, reorder, remove, save, clear.
static void playlistScreen() {
  int at = 0;
  for (;;) {
    std::vector<std::string> rows;
    for (size_t i = 0; i < plist.size(); i++)
      rows.push_back(std::to_string(i + 1) + ". " + leafOf(plist[i]));
    const int n = plist.size();
    int saveRow = -1, clearRow = -1;
    if (n && !cwd.empty() && !searching) { saveRow = rows.size(); rows.push_back("Save as .m3u8 here"); }
    if (n) { clearRow = rows.size(); rows.push_back("Clear the queue"); }
    const uint16_t k = listPick("Playlist queue", rows, at, "X:play L1/R1:move []:remove O:back",
                                "^vX", 0, n);
    if (k == PAD_CIRCLE) return;
    if (at == saveRow) {
      if (k == PAD_CROSS) savePlaylist();
    } else if (at == clearRow) {
      int yes = 0;
      if (k == PAD_CROSS &&
          listPick("Clear the queue?", {"No", "Yes, clear it"}, yes, "X:select  O:back") == PAD_CROSS && yes)
        plist.clear();
    } else if (at < n) {
      if (k == PAD_CROSS) { playQueue(plist, at); return; }
      if (k == PAD_L1 && at > 0) { std::swap(plist[at], plist[at - 1]); at--; }
      else if (k == PAD_R1 && at + 1 < n) { std::swap(plist[at], plist[at + 1]); at++; }
      else if (k == PAD_SQUARE) plist.erase(plist.begin() + at);
    }
  }
}

// ------------------------------------------------------------------ settings
static std::string backupPath(Drive d, int n) {
  std::string p = d == DRIVE_USB ? "/usb/avibackup" : "/sd/avibackup";
  if (n > 1) p += "-" + std::to_string(n);
  return p + ".txt";
}

// The drive for a backup; -1 = none or cancelled.
static int backupDrive() {
  const bool sd = storageMounted(DRIVE_SD), usb = storageMounted(DRIVE_USB);
  if (sd && usb) {
    static const char *const names[] = {"SD card", "USB drive"};
    popupPlain = true;
    const int c = popup("Backup drive", "avibackup.txt", names, 2, nullptr);
    popupPlain = false;
    return c < 0 ? -1 : c == 0 ? DRIVE_SD : DRIVE_USB;
  }
  return sd ? DRIVE_SD : usb ? DRIVE_USB : -1;
}

// Settings, bookmarks and the playlist queue. Never replaces an older backup.
static void backupExport() {
  const int d = backupDrive();
  if (d < 0) return;
  std::string out = BACKUP_HEAD;
  char line[24];
  snprintf(line, sizeof(line), "prefs %08lx\n", (unsigned long)prefsPack());
  out += line;
  nvs_iterator_t it = nullptr;
  esp_err_t more = ringStored ? nvs_entry_find(RESUME_PART, RESUME_NS, NVS_TYPE_BLOB, &it) : ESP_FAIL;
  while (more == ESP_OK) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);
    MarkSet s;
    size_t len = sizeof(s);
    if (backupMarkName(info.key) && nvs_get_blob(ringNvs, info.key, &s, &len) == ESP_OK)
      backupMark(out, info.key, &s, len);
    more = nvs_entry_next(&it);
  }
  nvs_release_iterator(it);
  for (const std::string &p : plist) out += "list " + p + "\n";
  backupClose(out);
  std::string path;
  struct stat st;
  for (int n = 1; n <= 99 && path.empty(); n++)
    if (stat(backupPath((Drive)d, n).c_str(), &st)) path = backupPath((Drive)d, n);
  beginWrite();
  const FsResult r = path.empty() ? FS_LIMIT : fsWriteText(path, out);
  writing = false;
  if (r != FS_OK) banner(0xA000, "Export failed", fsText(r));
  else banner(0x0320, "Backup written", path.c_str());
  endWrite();
}

// Takes the newest backup. Bookmarks are merged, settings and queue replaced.
static void backupImport() {
  const int d = backupDrive();
  if (d < 0) return;
  std::string path;
  struct stat st;
  for (int n = 1; n <= 99 && !stat(backupPath((Drive)d, n).c_str(), &st); n++) path = backupPath((Drive)d, n);
  if (path.empty()) {
    banner(0xA000, "No backup found", backupPath((Drive)d, 1).c_str());
    return;
  }
  static const char *const yes[] = {"Cancel", "Import"};
  popupPlain = true;
  const int c = popup("Replace settings and queue?", path.c_str(), yes, 2, nullptr);
  popupPlain = false;
  if (c != 1) return;
  std::string text;
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    char buf[512];
    ssize_t r;
    while (text.size() < 512 * 1024 && (r = ::read(fd, buf, sizeof(buf))) > 0) text.append(buf, r);
    ::close(fd);
  }
  Backup b;
  if (!backupParse(text, b) || !prefsApply(b.prefs)) {
    banner(0xA000, "Backup damaged", "Nothing was changed");
    return;
  }
  buildPicLut();
  artClear();
  if (!cwd.empty()) resort();        // the sort order may have changed
  int skipped = 0;
  for (const BackupMark &m : b.marks) {
    const MarkSet *s = (const MarkSet *)m.blob.data();
    MarkSet copy = {};
    const bool sized = m.blob.size() >= 8 && m.blob.size() <= sizeof(copy);
    if (sized) memcpy(&copy, s, m.blob.size());
    nvs_stats_t room;                // the same floor as marksSave()
    if (!ringStored || !sized || copy.magic != MARK_MAGIC || copy.n > MARK_MAX ||
        m.blob.size() != 8 + copy.n * sizeof(Mark) ||
        nvs_get_stats(RESUME_PART, &room) != ESP_OK || room.free_entries < 200 ||
        nvs_set_blob(ringNvs, m.name.c_str(), &copy, m.blob.size()) != ESP_OK)
      skipped++;
  }
  if (ringStored) nvs_commit(ringNvs);
  plist.clear();
  for (const std::string &p : b.list)
    if (kindOf(p.c_str()) == K_AV && plist.size() < LIST_MAX) plist.push_back(p);
  savePrefs();
  char note[48];
  snprintf(note, sizeof(note), "%u bookmarked files, %d skipped", (unsigned)b.marks.size(), skipped);
  banner(0x0320, "Backup imported", note);
}

static void settingsDialog() {
  enum { R_SIZES, R_POINTER, R_BRIGHT, R_VOLUME, R_THEME, R_EXPORT, R_IMPORT, R_DARK, R_CLOSE, R_COUNT };
  static const char *const names[R_COUNT] = {"File sizes in list", "Pointer speed", "Brightness", "Volume",
      "Theme", "Export backup...", "Import backup...", "Screen off (F9)", "Close"};
  int at = 0;
  bool dirty = true;
  mouseFlush();
  Repeat rv = {heldVertical(64), millis() + REPEAT_FIRST}, rh = {heldHorizontal(64), millis() + REPEAT_FIRST};
  for (;;) {
    if (dirty) {
      const Canvas c = screenCv();
      cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
      cvFill(c, 0, 0, SCR_W, 23, T_BAR);
      cvUtf8(c, 6, 3, "Settings", T_ACC, true);
      for (int i = 0; i < R_COUNT; i++) {
        const int y = 28 + i * 21;
        if (i == at) {
          cvFill(c, 2, y, 316, 20, T_SEL);
          cvFill(c, 2, y + 2, 3, 16, T_ACC);
        }
        cvUtf8(c, 10, y + 1, names[i], T_TEXT, true);
        char v[16] = "";
        if (i == R_SIZES) snprintf(v, sizeof(v), "%s", showSizes ? "On" : "Off");
        if (i == R_POINTER) snprintf(v, sizeof(v), "%d.%dx", ptrSpeed / 2, ptrSpeed % 2 * 5);
        if (i == R_BRIGHT) snprintf(v, sizeof(v), "%d%%", brightShown());
        if (i == R_VOLUME) snprintf(v, sizeof(v), "%d%%", volumePct);
        if (i == R_THEME) snprintf(v, sizeof(v), "%s", lightTheme ? "Light" : "Dark");
        if (v[0]) {
          cvGlyphs(c, 226, y + 4, "<", T_MUTED);
          cvGlyphs(c, 268 - (int)strlen(v) * 3, y + 4, v, T_ACC);
          cvGlyphs(c, 304, y + 4, ">", T_MUTED);
        }
      }
      cvGlyphs(c, 6, 224, "Left/Right: change   Cross: select   O: close", T_MUTED);
      blit(0, SCR_H);
      dirty = false;
    }
    uint16_t k = pollInput();
    const bool moved = mouseMoved(), click = mouseClick();
    const int wheel = mouseWheel(), hit = (mouseY() - 28) / 21;
    int change = repeatStep(rh, heldHorizontal(64), REPEAT_FIRST, REPEAT_EVERY);
    const int v = repeatStep(rv, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY);
    if (v) { at = (at + v + R_COUNT) % R_COUNT; dirty = true; }
    if ((moved || click) && mouseY() >= 28 && hit < R_COUNT && hit != at) { at = hit; dirty = true; }
    const bool value = at <= R_THEME;
    if (click && mouseY() >= 28 && hit < R_COUNT) {
      if (!value) k |= PAD_CROSS;
      else change = mouseX() >= 214 && mouseX() < 248 ? -1 : 1;
    }
    if (wheel && value) change = -wheel;
    if (k & (PAD_CIRCLE | PAD_SQUARE | PAD_START)) break;
    if ((k & PAD_CROSS) && value) change = 1;
    if (change && value) {
      const int step = change > 0 ? 1 : -1;
      if (at == R_SIZES) showSizes = !showSizes;
      if (at == R_POINTER) ptrSpeed = constrain(ptrSpeed + step, 1, 4);
      if (at == R_BRIGHT) adjustBrightness(step > 0 ? PAD_R2 : PAD_L2);
      if (at == R_VOLUME) {
        muted = false;
        volumePct = constrain(volumePct + step * VOL_STEP, 0, VOL_MAX);
      }
      if (at == R_THEME) lightTheme = !lightTheme;
      dirty = true;
    } else if (k & PAD_CROSS) {
      if (at == R_CLOSE) break;
      if (at == R_DARK) screenSleep();
      if (at == R_EXPORT) backupExport();
      if (at == R_IMPORT) backupImport();
      mouseFlush();
      dirty = true;
    }
    delay(5);
  }
  savePrefs();
}

#define TOOLS_UI
#include "Tools.h"                // editor, calculator, Mines, format, documents

static void actionMenu() {
  enum Act { A_COPY, A_MOVE, A_RENAME, A_PASTE, A_NEW, A_SHOW, A_ALL, A_CLEAR, A_INFO, A_DEL, A_CANCEL,
             A_VIEW, A_ADD, A_LOAD, A_LIST, A_FIND,
             A_SETTINGS, A_DARK, A_TOOLS };
  const char *items[20];
  Act acts[20];
  char queue[40];
  int n = 0;
  auto add = [&](const char *text, Act a) { items[n] = text; acts[n++] = a; };
  const std::vector<std::string> t = targets();
  if (!t.empty()) {
    add("Copy to clipboard", A_COPY);
    add("Move to clipboard", A_MOVE);
    if (t.size() == 1) add("Rename", A_RENAME);
  }
  bool audio = false;
  for (const std::string &p : t) audio |= kindOf(p.c_str()) == K_AV;
  if (audio) add("Add to playlist queue", A_ADD);
  if (t.size() == 1 && kindOf(t[0].c_str()) == K_PL) add("Load into playlist queue", A_LOAD);
  if (!plist.empty()) {
    snprintf(queue, sizeof(queue), "Playlist queue (%u): order/save", (unsigned)plist.size());
    add(queue, A_LIST);
  }
  add("Search files", A_FIND);
  if (!cwd.empty()) add(gridView ? "View: Grid" : "View: List", A_VIEW);
  if (searching) {
    if (!marks.empty()) add("Clear marks", A_CLEAR);
  } else if (!cwd.empty()) {
    if (!clip.paths.empty()) add("Paste here", A_PASTE);
    add("New folder", A_NEW);
    add(showAllFiles ? "Show all files: ON" : "Show all files: OFF", A_SHOW);
    if (entries.size() > 1) add("Select all", A_ALL);
    if (!marks.empty()) add("Clear marks", A_CLEAR);
  }
  add("Properties / Info", A_INFO);
  if (!t.empty()) add("Delete", A_DEL);
  add("Tools", A_TOOLS);
  add("Settings (F8)", A_SETTINGS);
  add("Screen off (F9)", A_DARK);
  add("Cancel", A_CANCEL);

  char note[64] = "";
  if (!marks.empty()) snprintf(note, sizeof(note), "%u marked", (unsigned)marks.size());
  else if (!t.empty()) snprintf(note, sizeof(note), "%.46s", leafOf(t[0]));
  const int c = popup("Actions", note, items, n, nullptr);
  switch (c < 0 ? A_CANCEL : acts[c]) {
    case A_COPY:
    case A_MOVE:
      clip.paths = t;
      clip.move = acts[c] == A_MOVE;
      clip.drive = driveOfPath(t[0]);
      clip.gen = storageGeneration(clip.drive);
      marks.clear();
      break;
    case A_PASTE: pasteClip(); break;
    case A_NEW: newFolder(); break;
    case A_RENAME: renameItem(t[0]); break;
    case A_SHOW: toggleShowAll(); break;
    case A_ALL:
      marks.clear();
      for (const Entry &e : entries)
        if (e.type != E_UP) marks.push_back(cwd + "/" + e.name);
      break;
    case A_CLEAR: marks.clear(); break;
    case A_INFO: properties(t); break;
    case A_DEL: deleteItems(t); break;
    case A_VIEW:
      gridView = !gridView;
      artClear();
      break;
    case A_ADD:
      for (const std::string &p : t)
        if (kindOf(p.c_str()) == K_AV && plist.size() < LIST_MAX) plist.push_back(p);
      marks.clear();
      pendingNote = "Added to playlist queue";
      break;
    case A_LOAD:
      m3uLoad(t[0], plist);
      playlistScreen();
      break;
    case A_LIST: playlistScreen(); break;
    case A_FIND: searchStart(); break;
    case A_SETTINGS: settingsDialog(); break;
    case A_DARK: screenSleep(); break;
    case A_TOOLS: toolsMenu(); break;
    default: break;
  }
  drawBrowser();
  showPendingNote();
}

// Redraws after sel moved away from `old`.
static void selMoved(int old) {
  if (sel == old) return;
  if (!cwd.empty() && sel / perPage() != old / perPage()) {
    drawBrowser();
  } else {
    drawRow(old);
    drawRow(sel);
    drawFooter();
  }
}

// Hover selects, left opens the selected item, wheel moves 3. true = used.
static bool browserMouse() {
  const bool moved = mouseMoved(), click = mouseClick();
  const int wheel = mouseWheel(), n = entries.size(), old = sel;
  if (!n || (!moved && !click && !wheel)) return false;
  if (wheel) {
    sel = wheelStep(sel, wheel, cwd.empty() ? 1 : 3, n);
    selMoved(old);
    return true;
  }
  const int i = browserHit(mouseX(), mouseY(), n, cwd.empty(), gridOn(), sel);
  if (i < 0) return false;
  if (moved) { sel = i; selMoved(old); }
  if (click) {
    if (i == sel) openSelected();
    else { sel = i; selMoved(old); }
  }
  return click || sel != old;
}

// Once per mount. The screen is drawn first (with the remembered numbers), so
// only the wait itself is visible.
static void autoSpace() {
  for (int i = 0; i < 2; i++) {
    const Drive d = (Drive)i;
    if (!storageMounted(d)) { autoTried[i] = false; continue; }
    if (autoTried[i] && autoGen[i] == storageGeneration(d)) continue;
    autoTried[i] = true;
    autoGen[i] = storageGeneration(d);
    const char *keep = footNote;
    footNote = "Reading free space...";
    drawFooter();
    mousePumpStart();
    spaceOf(d);
    mousePumpStop();
    footNote = keep;
    if (cwd.empty()) { composeBrowser(); blit(0, SCR_H); }
    else drawFooter();
  }
}

// -------------------------------------------------------------------- main
// Copy / delete walk folders recursively, so the default 8 KB is too tight.
// Keep this down here: the macro expands to a function, and Arduino puts its
// generated prototypes above the first one, which must come after the types.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);
void setup() {
  Serial.begin(115200);
  pinMode(BTN_BOOT, INPUT_PULLUP);
  padBegin();
  ps2Begin();
  ps2mBegin();
  if (!gfx->begin(TFT_SPI_HZ)) Serial.println("gfx begin failed");
  screenFill(C_BLACK);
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
  shadow = (uint16_t *)heap_caps_malloc(FB_BYTES, MALLOC_CAP_SPIRAM);   // for the cursor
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
  xTaskCreatePinnedToCore(displayTask, "display", 8192, nullptr, 2, nullptr, 0);

  // Drawn through fb[0], not gfx->, so that the arrow can show over it.
  cvFill(screenCv(), 0, 0, SCR_W, SCR_H, T_BG);
  cvGlyphs(screenCv(), 10, 100, "Checking SD card and USB drive...", T_TEXT);
  blit(0, SCR_H);
  mousePumpStart();
  storageBegin(3000);
  mousePumpStop();
  ringLoad();
  loadPrefs();
  spaceLoad();
  loadRoot();                          // always, however many drives are mounted
  if (!ringStored) {
    footNote = "Resume not saved: nvs_apps failed";
    drawFooter();
  }
}

void loop() {
  const bool mountChange = storagePoll();
  if (dropStale() || mountChange) {
    if ((cwd.rfind("/usb", 0) == 0 && !storageMounted(DRIVE_USB)) ||
             (cwd.rfind("/sd", 0) == 0 && !storageMounted(DRIVE_SD))) loadRoot();
    drawBrowser();
  }
  if (!dragging) autoSpace();

  if (noteUntil && (int32_t)(millis() - noteUntil) >= 0) {
    noteUntil = 0;
    footNote = nullptr;
    drawFooter();
  }

  static Repeat scroll = {0, 0}, side = {0, 0};
  static uint32_t lastKey = 0;
  uint16_t k = pollInput() & ~(PAD_UP | PAD_DOWN | PAD_LEFT | PAD_RIGHT | PAD_START);
  k |= artKept & ~(PAD_LEFT | PAD_RIGHT | PAD_START);
  artKept = 0;
  if (startTapped) { startTapped = false; k |= PAD_START; }
  if (menuAsked) { menuAsked = false; k |= PAD_START; }   // middle click: Actions
  const int step = repeatStep(scroll, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY);   // hold to scroll
  if (step) k = (k & ~(PAD_UP | PAD_DOWN)) | (step < 0 ? PAD_UP : PAD_DOWN);
  const int across = repeatStep(side, gridOn() ? heldHorizontal(64) : 0, REPEAT_FIRST, REPEAT_EVERY);
  if (across) k |= across < 0 ? PAD_LEFT : PAD_RIGHT;
  if (dragging && !(padHeld & PAD_L3)) dragFinish();
  const uint8_t key = kbKey ? kbKey : artKey;
  kbKey = artKey = 0;
  if (searchAsked) {                 // Ctrl+F
    searchAsked = false;
    if (!dragging) { searchStart(); lastKey = millis(); return; }
  }
  if (ps2SettingsAt) {               // F8; a press made during playback is stale
    const bool fresh = millis() - ps2SettingsAt < 400;
    ps2SettingsAt = 0;
    if (fresh && !dragging) {
      settingsDialog();
      drawBrowser();
      lastKey = millis();
      return;
    }
  }
  if (!dragging && browserMouse()) {
    lastKey = millis();
    return;
  }
  if (key && !dragging && browserKey(key)) {
    lastKey = millis();
    startTapped = false;
    return;
  }
  if (!k) {
    if (millis() - lastKey > 3000) savePrefs();
    if (!dragging && millis() - lastKey > 150) artStep();
    delay(5);
    return;
  }
  lastKey = millis();
  if (!dragging && (k & PAD_L3)) dragBegin();
  if (dragging) { dragKeys(k); return; }   // other buttons wait for the release

  const int n = entries.size(), old = sel;
  if (k & PAD_CROSS) { openSelected(); startTapped = false; return; }
  if (k & PAD_START) { actionMenu(); startTapped = false; return; }
  if (k & (PAD_CIRCLE | PAD_SQUARE)) { goUp(); return; }
  if ((k & (PAD_TRIANGLE | PAD_SELECT)) && !cwd.empty()) {
    if (k & PAD_TRIANGLE) sortKey = (SortKey)((sortKey + 1) % 3);
    else sortDesc = !sortDesc;
    resort();
    drawBrowser();
    return;
  }
  const int per = perPage();
  if (n) {
    const int up = gridOn() ? 3 : 1;
    if (k & PAD_UP)    sel = (sel + 3 * n - up) % n;
    if (k & PAD_DOWN)  sel = (sel + up) % n;
    if (k & PAD_LEFT)  sel = (sel + n - 1) % n;
    if (k & PAD_RIGHT) sel = (sel + 1) % n;
    if (k & PAD_L1)    sel = max(0, sel - per);
    if (k & PAD_R1)    sel = min(n - 1, sel + per);
  }
  if (k & (PAD_R2 | PAD_L2)) {
    const int was = backlight;
    adjustBrightness(k);
    if (backlight != was) drawHeader();    // no redraw at the limits
  }
  if (sel != old) {
    if (sel / per != old / per) drawBrowser();
    else { drawRow(old); drawRow(sel); drawFooter(); }
  }
}
