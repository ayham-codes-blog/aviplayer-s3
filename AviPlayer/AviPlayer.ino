// MJPEG + PCM AVI and WAV player for ESP32-S3-N16R8.
// Based on the idea of moononournation/aviPlayer.
//
// Core 0: reader task (video), audio task, display task
// Core 1: loop() = browser, controller, JPEG decode + A/V sync, WAV reading
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <dirent.h>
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

#include "PinsStorage.h"
#include "AviDemux.h"
#include "WavFile.h"
#include "Ps1Pad.h"
#include "Storage.h"

#define VIDEO_DIR     "/videos"
#define JPEG_SLOTS    24
#define JPEG_SLOT_SZ  (64 * 1024)
#define FB_BYTES      (320 * 240 * 2)
#define AUDIO_BUF_SZ  (64 * 1024)
#define IO_BUF_SZ     (32 * 1024)
#define WAV_CHUNK     4096
#define OSD_FRAMES    40
#define BAR_H         12
#define ROWS          11
#define ROW_H         18
#define LIST_Y        28
#define MAX_ENTRIES   500

#define C_BLACK  0x0000
#define C_WHITE  0xFFFF
#define C_GRAY   0x8410
#define C_YELLOW 0xFFE0
#define C_NAVY   0x0010
#define C_GREEN  0x07E0

static Arduino_DataBus *bus = new Arduino_ESP32SPIDMA(
    TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED /* MISO */);
#if TFT_IS_ST7789
static Arduino_GFX *gfx = new Arduino_ST7789(bus, TFT_RST, TFT_ROTATION, true /* IPS */);
#else
static Arduino_GFX *gfx = new Arduino_ILI9341(bus, TFT_RST, TFT_ROTATION, false /* IPS */);
#endif

enum PlayResult { PLAY_CONTINUE, PLAY_STOP, PLAY_NEXT, PLAY_PREV, PLAY_DONE, PLAY_BAD };

struct Frame { int slot; uint32_t len; uint32_t index; };   // slot -1 = end
struct Shot {
  int fb;
  int16_t x, y;
  uint16_t w, h;
  bool fresh;                        // first frame of a file
  char bar[54];                      // overlay text, empty = none
};

static uint8_t *jpegSlot[JPEG_SLOTS];
static uint16_t *fb[2];
static uint8_t *ioBuf, *audioStore;
static StaticStreamBuffer_t audioCtl;
static StreamBufferHandle_t audioSB;
static QueueHandle_t freeQ, readyQ, fbFreeQ, showQ;
static jpeg_dec_handle_t jpeg;
static AviDemux avi;
static WavFile wav;

static volatile bool abortFile, readerDone;
static volatile bool audioRun, audioPaused, audioEof, audioIdle = true;
static volatile int volumePct = 100;       // 0..150
static int backlight = 208;                // 16..255

static i2s_chan_handle_t tx;
static portMUX_TYPE clockMux = portMUX_INITIALIZER_UNLOCKED;
static int64_t audioT0;                    // 0 = DMA not running
static uint64_t audioSamples;              // sample frames handed to I2S
static int64_t audioHoldUs;                // clock value while DMA is stopped
static uint32_t audioRate = 22050;
static uint16_t audioCh = 1;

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
// (short press = next file, hold 1.5 s = boot menu).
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
    if (downAt && millis() - downAt > 30 && millis() - downAt < 1500) tap = PAD_RIGHT;
    downAt = 0;
  }

  uint16_t held = padRead();
  const uint16_t combo = PAD_START | PAD_SELECT | PAD_L1 | PAD_R1;
  if ((held & combo) == combo) backToMenu();
  uint16_t pressed = held & ~prev;
  prev = held;
  if (held & PAD_SELECT) return tap;     // Select is only used for the combo
  return pressed | tap;
}

// delay() that keeps the controller alive; returns what was pressed.
static uint16_t waitMs(uint32_t ms) {
  uint16_t k = 0;
  uint32_t t = millis();
  while (millis() - t < ms) { k |= pollInput(); delay(5); }
  return k;
}

static int volumeShown() { return volumePct; }
static int brightShown() { return backlight * 100 / 255; }

// Volume / brightness keys. Returns true if something changed.
static bool adjustLevels(uint16_t k) {
  bool changed = false;
  if (k & PAD_UP)   { volumePct = min(150, volumePct + 10); changed = true; }
  if (k & PAD_DOWN) { volumePct = max(0, volumePct - 10); changed = true; }
  if (k & (PAD_R2 | PAD_L2)) {
    backlight = constrain(backlight + ((k & PAD_R2) ? 24 : -24), 16, 255);
    ledcWrite(TFT_BL, backlight);
    changed = true;
  }
  return changed;
}

static PlayResult actionFor(uint16_t k) {
  if (k & (PAD_CIRCLE | PAD_SQUARE)) return PLAY_STOP;
  if (k & (PAD_RIGHT | PAD_R1)) return PLAY_NEXT;
  if (k & (PAD_LEFT | PAD_L1)) return PLAY_PREV;
  return PLAY_CONTINUE;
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

static void drawBar(const char *text) {
  gfx->fillRect(0, 0, 320, BAR_H, C_NAVY);
  gfx->setTextSize(1);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(2, 2);
  gfx->print(text);
}

static void barText(char *out, size_t cap, const char *name) {
  snprintf(out, cap, "%-30.30s VOL%3d%% BL%3d%%", name, volumeShown(), brightShown());
}

// ------------------------------------------------------------------- audio
static bool audioOpen(uint32_t rate) {
  i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  ch.dma_desc_num = 6;
  ch.dma_frame_num = 512;
  ch.auto_clear = true;              // silence on underrun
  if (i2s_new_channel(&ch, &tx, nullptr) != ESP_OK) return false;

  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                     I2S_SLOT_MODE_STEREO);
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
  sc.gpio_cfg.ws = (gpio_num_t)I2S_LRC;
  sc.gpio_cfg.dout = (gpio_num_t)I2S_DOUT;
  sc.gpio_cfg.din = I2S_GPIO_UNUSED;
  return i2s_channel_init_std_mode(tx, &sc) == ESP_OK;
}

// Audio task only. The i2s_std equivalent of i2s_zero_dma_buffer(): leaves the
// channel disabled with silent DMA buffers. (The legacy driver that owns that
// function cannot be linked alongside i2s_std.)
static void zeroDma(bool enabled) {
  static const uint8_t zeros[512] = {0};
  if (!enabled) i2s_channel_enable(tx);      // enable + disable rewinds preload
  i2s_channel_disable(tx);
  size_t loaded;
  do {
    loaded = 0;
    i2s_channel_preload_data(tx, zeros, sizeof(zeros), &loaded);
  } while (loaded == sizeof(zeros));
  i2s_channel_enable(tx);
  i2s_channel_disable(tx);
}

// Time for the 6 x 512 frame DMA ring to play out, plus a margin.
static uint32_t dmaDrainMs() { return 3072UL * 1000 / audioRate + 60; }

static uint64_t samplesFed() {
  portENTER_CRITICAL(&clockMux);
  uint64_t n = audioSamples;
  portEXIT_CRITICAL(&clockMux);
  return n;
}

static void audioTask(void *) {
  alignas(4) static uint8_t in[1028];
  static int16_t out[1024];          // 512 stereo frames
  bool on = false, loaded = false;   // DMA running / holds preloaded data
  size_t carry = 0;
  uint64_t base = 0;                 // audioSamples when preloading began

  auto start = [&]() {
    i2s_channel_enable(tx);
    on = true;
    portENTER_CRITICAL(&clockMux);
    audioT0 = esp_timer_get_time() - (int64_t)(base * 1000000ULL / audioRate);
    portEXIT_CRITICAL(&clockMux);
  };

  for (;;) {
    if (!audioRun || audioPaused) {
      if (on || loaded) { zeroDma(on); on = loaded = false; }
      portENTER_CRITICAL(&clockMux);
      audioT0 = 0;
      audioHoldUs = (int64_t)(audioSamples * 1000000ULL / audioRate);
      portEXIT_CRITICAL(&clockMux);
      if (!audioRun) carry = 0;
      audioIdle = true;
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    audioIdle = false;
    const size_t frameBytes = 2 * audioCh;
    size_t n = carry + xStreamBufferReceive(audioSB, in + carry, 1024 - carry,
                                            pdMS_TO_TICKS(10));
    size_t frames = n / frameBytes;
    if (!frames) {
      carry = n;
      if (audioEof && loaded && !on) start();    // clip shorter than the DMA
      continue;
    }
    const int16_t *src = (const int16_t *)in;
    const int vol = volumePct;
    for (size_t i = 0; i < frames; i++) {
      int32_t v = audioCh == 2 ? (src[2 * i] + src[2 * i + 1]) >> 1 : src[i];
      v = v * vol / 100;
      v = constrain(v, -32768, 32767);
      out[2 * i] = out[2 * i + 1] = (int16_t)v;
    }
    carry = n - frames * frameBytes;
    if (carry) memmove(in, in + n - carry, carry);

    // after an underrun, move the clock origin so video does not race ahead
    portENTER_CRITICAL(&clockMux);
    if (audioT0) {
      int64_t now = esp_timer_get_time();
      int64_t fed = (int64_t)(audioSamples * 1000000ULL / audioRate);
      if (now - audioT0 > fed) audioT0 = now - fed;
    }
    portEXIT_CRITICAL(&clockMux);

    const uint8_t *p = (const uint8_t *)out;
    size_t bytes = frames * 4, done = 0;
    if (!on) {                       // fill DMA before starting the clock
      if (!loaded) base = audioSamples;
      size_t got = 0;
      i2s_channel_preload_data(tx, p, bytes, &got);
      loaded = true;
      done = got;
      if (got == bytes) {            // room left: keep preloading
        portENTER_CRITICAL(&clockMux);
        audioSamples += frames;
        portEXIT_CRITICAL(&clockMux);
        continue;
      }
      start();
    }
    size_t written = 0;
    i2s_channel_write(tx, p + done, bytes - done, &written, portMAX_DELAY);
    portENTER_CRITICAL(&clockMux);
    audioSamples += frames;
    portEXIT_CRITICAL(&clockMux);
  }
}

// Stop the audio task and wait until it has silenced the DMA buffers.
static void audioStop() {
  audioIdle = false;                 // wait for a fresh acknowledgement
  audioRun = false;
  while (!audioIdle) delay(2);
  audioPaused = false;
}

static void audioPause(bool pause) {
  if (pause) {
    audioIdle = false;
    audioPaused = true;
    while (audioRun && !audioIdle) delay(2);
  } else {
    audioPaused = false;
  }
}

// Only call while audio is stopped. Set audioRun afterwards to start.
static void audioPrepare(uint32_t rate, uint16_t channels) {
  audioRate = rate;
  audioCh = channels;
  i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(rate);
  i2s_channel_reconfig_std_clock(tx, &clk);
  xStreamBufferReset(audioSB);
  audioSamples = 0;
  audioT0 = 0;
  audioHoldUs = 0;
  audioEof = false;
  audioPaused = false;
}

// ----------------------------------------------------------------- display
static void displayTask(void *) {
  static char drawn[54] = "";
  Shot s;
  for (;;) {
    xQueueReceive(showQ, &s, portMAX_DELAY);
    if (s.fresh) drawn[0] = 0;
    int skip = 0;                    // frame rows hidden behind the overlay
    if (s.bar[0]) {
      if (strcmp(s.bar, drawn)) { drawBar(s.bar); strcpy(drawn, s.bar); }
      if (s.y < BAR_H) skip = BAR_H - s.y;
    } else if (drawn[0]) {
      if (s.y > 0) gfx->fillRect(0, 0, 320, BAR_H, C_BLACK);   // letterboxed
      drawn[0] = 0;
    }
    // RGB565 little-endian, row stride = decoded width * 2
    if (skip < s.h)
      gfx->draw16bitRGBBitmap(s.x, s.y + skip, fb[s.fb] + (size_t)skip * s.w,
                              s.w, s.h - skip);
    xQueueSend(fbFreeQ, &s.fb, portMAX_DELAY);
  }
}

static void displayWaitIdle() {
  while (uxQueueMessagesWaiting(fbFreeQ) < 2) delay(2);
}

// ------------------------------------------------------------------ reader
static void readerTask(void *) {
  uint32_t size, index = 0;
  AviDemux::Type type;
  static uint8_t chunk[4096];
  const bool wantAudio = avi.hasAudio;

  while (!abortFile && (type = avi.next(size)) != AviDemux::END) {
    if (type == AviDemux::VIDEO) {
      uint32_t i = index++;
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
  readerDone = true;
  Frame end = {-1, 0, 0};
  xQueueSend(readyQ, &end, portMAX_DELAY);
  vTaskDelete(nullptr);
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

static PlayResult playAvi(const std::string &path, const char *name) {
  if (!avi.open(path.c_str(), ioBuf, IO_BUF_SZ) || !avi.isMjpeg ||
      avi.width > 320 || avi.height > 240) {
    avi.close();
    message("Unsupported file", "Need MJPEG <=320x240");
    return PLAY_BAD;
  }
  const bool sound = avi.hasAudio;
  if (sound && (avi.audioFormat != 1 || avi.channels < 1 || avi.channels > 2 ||
                avi.bits != 16 || avi.sampleRate < 8000 || avi.sampleRate > 48000)) {
    avi.close();
    message("Unsupported audio", "Need pcm_s16le");
    return PLAY_BAD;
  }
  if (sound) audioPrepare(avi.sampleRate, avi.channels);
  else xStreamBufferReset(audioSB);

  // reset the pipeline (reader and audio are both stopped at this point)
  xQueueReset(freeQ);
  xQueueReset(readyQ);
  for (int i = 0; i < JPEG_SLOTS; i++) xQueueSend(freeQ, &i, 0);
  abortFile = false;
  readerDone = false;
  gfx->fillScreen(C_BLACK);
  xTaskCreatePinnedToCore(readerTask, "reader", 6144, nullptr, 3, nullptr, 0);

  // prebuffer
  uint32_t start = millis();
  while (!readerDone && uxQueueMessagesWaiting(readyQ) < 8 &&
         xStreamBufferSpacesAvailable(audioSB) > 8192 && millis() - start < 2000)
    delay(2);

  audioRun = sound;
  int64_t wallT0 = esp_timer_get_time();   // start of the silent-video clock
  int64_t audioSince = wallT0;             // last audio (re)start
  int osd = OSD_FRAMES;
  bool fresh = true;
  PlayResult result = PLAY_CONTINUE;
  uint32_t shown = 0, dropped = 0;

  auto clockUs = [&]() -> int64_t {
    int64_t now = esp_timer_get_time();
    if (!sound) return now - wallT0;
    portENTER_CRITICAL(&clockMux);
    int64_t t0 = audioT0;
    int64_t fed = (int64_t)(audioSamples * 1000000ULL / audioRate);
    int64_t hold = audioHoldUs;
    portEXIT_CRITICAL(&clockMux);
    if (!t0) {                       // DMA still filling, or no audio data at all
      int64_t stalled = now - audioSince - 1000000;
      return hold + (stalled > 0 ? stalled : 0);
    }
    int64_t wall = now - t0;
    if (wall <= fed) return wall;
    // audio ran dry: hold briefly, then carry on by wall time
    return wall - fed <= 300000 ? fed : wall - 300000;
  };

  auto stopWith = [&](PlayResult r) { result = r; abortFile = true; };

  auto pauseHere = [&]() {
    int64_t from = esp_timer_get_time();
    audioPause(true);
    displayWaitIdle();
    char title[40], bar[54];
    snprintf(title, sizeof(title), "|| %s", name);
    barText(bar, sizeof(bar), title);
    drawBar(bar);
    while (result == PLAY_CONTINUE) {
      uint16_t k = pollInput();
      PlayResult a = actionFor(k);
      if (a != PLAY_CONTINUE) stopWith(a);
      else if (k & (PAD_CROSS | PAD_START)) break;
      else if (adjustLevels(k)) { barText(bar, sizeof(bar), title); drawBar(bar); }
      if (storageUsbRemoved() && path.rfind("/usb", 0) == 0) stopWith(PLAY_STOP);
      delay(10);
    }
    int64_t now = esp_timer_get_time();
    wallT0 += now - from;
    audioSince = now;
    if (result == PLAY_CONTINUE) audioPause(false);
    osd = OSD_FRAMES;
    fresh = true;
  };

  auto service = [&]() {
    if (result != PLAY_CONTINUE) return;
    if (storageUsbRemoved() && path.rfind("/usb", 0) == 0) { stopWith(PLAY_STOP); return; }
    uint16_t k = pollInput();
    PlayResult a = actionFor(k);
    if (a != PLAY_CONTINUE) stopWith(a);
    else if (k & (PAD_CROSS | PAD_START)) pauseHere();
    else if (adjustLevels(k)) osd = OSD_FRAMES;
  };

  for (;;) {
    service();
    Frame f;
    if (xQueueReceive(readyQ, &f, pdMS_TO_TICKS(15)) != pdTRUE) continue;
    if (f.slot < 0) break;
    if (abortFile) { xQueueSend(freeQ, &f.slot, 0); continue; }   // drain
    int64_t due = (int64_t)f.index * avi.usPerFrame;

    // too late and another frame is waiting: skip to catch up
    if (clockUs() > due + 2 * (int64_t)avi.usPerFrame && uxQueueMessagesWaiting(readyQ)) {
      dropped++;
      xQueueSend(freeQ, &f.slot, 0);
      continue;
    }
    int target;
    xQueueReceive(fbFreeQ, &target, portMAX_DELAY);
    Shot s = {};
    bool ok = decode(f, target, s);
    xQueueSend(freeQ, &f.slot, 0);
    if (!ok) { xQueueSend(fbFreeQ, &target, 0); continue; }

    uint32_t waitStart = millis();
    while (clockUs() < due && millis() - waitStart < 500 + avi.usPerFrame / 1000) {
      if (due - clockUs() > 2000) vTaskDelay(1);
    }
    s.fresh = fresh;
    fresh = false;
    if (osd > 0) { barText(s.bar, sizeof(s.bar), name); osd--; }
    xQueueSend(showQ, &s, portMAX_DELAY);
    shown++;
  }

  if (result == PLAY_CONTINUE) {
    result = PLAY_DONE;
    if (sound) {                     // let the tail of the audio play
      audioEof = true;
      uint32_t t = millis();
      while (!xStreamBufferIsEmpty(audioSB) && millis() - t < 3000) delay(5);
      delay(dmaDrainMs());
    }
  }
  audioStop();
  displayWaitIdle();
  avi.close();
  Serial.printf("%s: %lu shown, %lu dropped\n", path.c_str(),
                (unsigned long)shown, (unsigned long)dropped);
  return result;
}

// --------------------------------------------------------------------- wav
static void wavLine(int y, const char *text, uint16_t color) {
  gfx->setTextSize(2);
  gfx->setTextColor(color, C_BLACK);     // opaque: no flicker on redraw
  gfx->setCursor(10, y);
  gfx->printf("%-25.25s", text);
}

static void wavStatus(uint32_t elapsed, uint32_t total, bool paused) {
  char t[32];
  snprintf(t, sizeof(t), "%lu:%02lu / %lu:%02lu", (unsigned long)(elapsed / 60),
           (unsigned long)(elapsed % 60), (unsigned long)(total / 60),
           (unsigned long)(total % 60));
  wavLine(112, t, C_WHITE);
  int w = total ? (int)((uint64_t)elapsed * 300 / total) : 0;
  gfx->fillRect(10, 138, w, 6, C_GREEN);
  gfx->fillRect(10 + w, 138, 300 - w, 6, C_GRAY);
  snprintf(t, sizeof(t), "Volume     %d%%", volumeShown());
  wavLine(160, t, C_WHITE);
  snprintf(t, sizeof(t), "Brightness %d%%", brightShown());
  wavLine(184, t, C_WHITE);
  wavLine(214, paused ? "PAUSED" : "", C_YELLOW);
}

static PlayResult playWav(const std::string &path, const char *name) {
  if (!wav.open(path.c_str())) {
    wav.close();
    message("Unsupported WAV", "Need 16-bit PCM");
    return PLAY_BAD;
  }
  const uint32_t bytesPerSec = wav.rate * wav.channels * 2;
  const uint32_t total = wav.dataBytes / bytesPerSec;
  audioPrepare(wav.rate, wav.channels);

  gfx->fillScreen(C_BLACK);
  wavLine(14, "Now playing", C_GREEN);
  gfx->setTextColor(C_WHITE);
  size_t len = strlen(name);
  for (size_t i = 0, row = 0; i < len && row < 3; i += 25, row++) {
    gfx->setCursor(10, 40 + row * 20);
    gfx->printf("%.25s", name + i);
  }

  audioRun = true;
  PlayResult result = PLAY_CONTINUE;
  bool paused = false, redraw = true;
  size_t have = 0, sent = 0;
  uint32_t lastDraw = 0, shownSec = 0, eofAt = 0;

  while (result == PLAY_CONTINUE) {
    uint16_t k = pollInput();
    result = actionFor(k);
    if (k & (PAD_CROSS | PAD_START)) {
      paused = !paused;
      audioPause(paused);
      redraw = true;
    }
    if (adjustLevels(k)) redraw = true;
    if (storageUsbRemoved() && path.rfind("/usb", 0) == 0) result = PLAY_STOP;
    if (result != PLAY_CONTINUE) break;

    if (paused) {
      delay(10);
    } else if (!eofAt) {
      if (sent == have) {
        have = wav.read(ioBuf, WAV_CHUNK);
        sent = 0;
        if (!have) { audioEof = true; eofAt = millis() | 1; }
      }
      if (sent < have)
        sent += xStreamBufferSend(audioSB, ioBuf + sent, have - sent, pdMS_TO_TICKS(10));
    } else {
      if (!xStreamBufferIsEmpty(audioSB)) eofAt = millis() | 1;
      else if (millis() - eofAt > dmaDrainMs()) result = PLAY_DONE;
      delay(10);
    }

    uint32_t sec = (uint32_t)(samplesFed() / audioRate);
    if (redraw || (sec != shownSec && millis() - lastDraw > 250)) {
      wavStatus(sec < total ? sec : total, total, paused);
      shownSec = sec;
      lastDraw = millis();
      redraw = false;
    }
  }
  audioStop();
  wav.close();
  return result;
}

// ----------------------------------------------------------------- browser
enum EntryType { E_UP, E_DIR, E_FILE, E_DRIVE };
struct Entry { std::string name; uint8_t type; };

static std::string cwd;              // "" = virtual ROOT
static std::vector<Entry> entries;
static int sel = 0;

static bool hasExt(const char *n, const char *ext) {
  size_t len = strlen(n);
  return len > 4 && strcasecmp(n + len - 4, ext) == 0;
}
static bool playable(const char *n) { return hasExt(n, ".avi") || hasExt(n, ".wav"); }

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
  entries = {{"[SD]", E_DRIVE}, {"[USB]", E_DRIVE}};
  sel = 0;
}

static bool loadDir(const std::string &dir) {
  DIR *d = opendir(dir.c_str());
  if (!d) return false;
  cwd = dir;
  entries.clear();
  entries.push_back({"..", E_UP});
  while (entries.size() < MAX_ENTRIES) {
    dirent *e = readdir(d);
    if (!e) break;
    const char *n = e->d_name;
    if (n[0] == '.' || !strcasecmp(n, "System Volume Information")) continue;
    if (e->d_type == DT_DIR) entries.push_back({n, E_DIR});
    else if (playable(n)) entries.push_back({n, E_FILE});
  }
  closedir(d);
  std::sort(entries.begin() + 1, entries.end(), [](const Entry &a, const Entry &b) {
    if (a.type != b.type) return a.type < b.type;      // folders first
    return strcasecmp(a.name.c_str(), b.name.c_str()) < 0;
  });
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
  char line[54];
  snprintf(line, sizeof(line), "%-4s %-26s VOL%3d%% BL%3d%%", src, path.c_str(),
           volumeShown(), brightShown());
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
  if (label.size() > 26) label = label.substr(0, 25) + "~";
  int y = LIST_Y + row * ROW_H;
  uint16_t fg = e.type == E_DIR || e.type == E_UP ? C_YELLOW : C_WHITE;
  uint16_t bg = C_BLACK;
  if (i == sel) { bg = C_WHITE; fg = C_BLACK; }
  gfx->fillRect(0, y, 320, ROW_H, bg);
  gfx->setTextSize(2);
  gfx->setTextColor(fg);
  gfx->setCursor(4, y + 1);
  gfx->print(label.c_str());
}

static void drawBrowser() {
  gfx->fillScreen(C_BLACK);
  drawHeader();
  int first = (sel / ROWS) * ROWS;
  for (int i = first; i < first + ROWS; i++) drawRow(i);
  const char *status = nullptr;
  if (cwd.empty()) {
    if (!storageMounted(DRIVE_SD) && !storageMounted(DRIVE_USB))
      status = "No SD or USB drive found";
    else if (playableDir(DRIVE_SD).empty() && playableDir(DRIVE_USB).empty())
      status = "No .avi/.wav in /videos or /";
  } else if (entries.size() <= 1) {
    status = "No folders, .avi or .wav here";
  }
  if (status) {
    gfx->setTextSize(1);
    gfx->setTextColor(C_YELLOW);
    gfx->setCursor(4, 228);
    gfx->print(status);
  }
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

// Next file row in direction dir, or -1.
static int nextFile(int from, int dir, bool wrap) {
  int n = entries.size(), i = from;
  for (int steps = 0; steps < n; steps++) {
    i += dir;
    if (i < 0 || i >= n) {
      if (!wrap) return -1;
      i = (i + n) % n;
    }
    if (entries[i].type == E_FILE) return i;
  }
  return -1;
}

static void playFrom(int row) {
  int dir = 1;
  while (row >= 0) {
    sel = row;
    if (cwd.rfind("/usb", 0) == 0 && storageUsbRemoved()) break;
    const std::string name = entries[row].name;
    const std::string path = cwd + "/" + name;
    PlayResult r = hasExt(name.c_str(), ".wav") ? playWav(path, name.c_str())
                                                : playAvi(path, name.c_str());
    if (r == PLAY_BAD) {
      PlayResult a = actionFor(waitMs(2500));
      if (a == PLAY_STOP) break;
      if (a == PLAY_NEXT) dir = 1;
      if (a == PLAY_PREV) dir = -1;
      row = nextFile(row, dir, false);
    } else if (r == PLAY_NEXT || r == PLAY_PREV) {
      dir = r == PLAY_NEXT ? 1 : -1;
      row = nextFile(row, dir, true);
    } else if (r == PLAY_DONE) {
      dir = 1;
      row = nextFile(row, dir, false);           // stop after the last file
    } else {
      break;
    }
  }
  drawBrowser();
}

static void openSelected() {
  if (entries.empty()) return;
  const Entry e = entries[sel];
  if (e.type == E_UP) { goUp(); return; }
  if (e.type == E_FILE) { playFrom(sel); return; }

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
  if (!audioOpen(22050)) fatal("I2S");

  xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 2, nullptr, 0);

  message("Checking SD card", "and USB drive...");
  storageBegin(3000);
  startScreen();
  drawBrowser();
}

void loop() {
  if (storagePoll()) {
    if (autoPick) startScreen();
    else if (cwd.rfind("/usb", 0) == 0 && !storageMounted(DRIVE_USB)) loadRoot();
    drawBrowser();
  }

  uint16_t k = pollInput();
  if (!k) { delay(5); return; }
  autoPick = false;

  const int n = entries.size(), old = sel;
  if (k & (PAD_CROSS | PAD_START)) { openSelected(); return; }
  if (k & (PAD_CIRCLE | PAD_TRIANGLE)) { goUp(); return; }
  if (n) {
    if (k & PAD_UP)   sel = (sel + n - 1) % n;
    if (k & PAD_DOWN) sel = (sel + 1) % n;
    if (k & PAD_L1)   sel = max(0, sel - ROWS);
    if (k & PAD_R1)   sel = min(n - 1, sel + ROWS);
  }
  if (k & (PAD_R2 | PAD_L2)) { adjustLevels(k & (PAD_R2 | PAD_L2)); drawHeader(); }
  if (sel != old) {
    if (sel / ROWS != old / ROWS) drawBrowser();
    else { drawRow(old); drawRow(sel); }
  }
}
