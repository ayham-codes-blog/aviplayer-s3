// MJPEG + mono 16-bit PCM AVI player for ESP32-S3-N16R8.
// Based on the idea of moononournation/aviPlayer.
//
// Core 0: reader task (SD/USB), audio task, display task
// Core 1: loop() = JPEG decode + A/V sync
#include <Arduino.h>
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

#include "PINS_CUSTOM_S3.h"
#include "AviDemux.h"
#include "Storage.h"

#define VIDEO_DIR     "/videos"
#define VOLUME        180            // 0..256
#define JPEG_SLOTS    24
#define JPEG_SLOT_SZ  (64 * 1024)
#define AUDIO_BUF_SZ  (64 * 1024)    // ~1.5 s of 22050 Hz mono
#define IO_BUF_SZ     (32 * 1024)

struct Frame { int slot; uint32_t len; uint32_t index; };   // slot -1 = end
struct Shot  { int fb; int16_t x, y; uint16_t w, h; };

static uint8_t *jpegSlot[JPEG_SLOTS];
static uint16_t *fb[2];
static uint8_t *ioBuf, *audioStore;
static StaticStreamBuffer_t audioCtl;
static StreamBufferHandle_t audioSB;
static QueueHandle_t freeQ, readyQ, fbFreeQ, showQ;
static jpeg_dec_handle_t jpeg;
static AviDemux avi;

static volatile bool abortFile, readerDone, audioRun, audioIdle = true;
static i2s_chan_handle_t tx;
static portMUX_TYPE clockMux = portMUX_INITIALIZER_UNLOCKED;
static int64_t audioT0;              // 0 = not started
static uint64_t audioSamples;

// ------------------------------------------------------------------ screen
static void message(const char *a, const char *b = "") {
  gfx->fillScreen(0x0000);
  gfx->setTextColor(0xFFFF);
  gfx->setTextSize(2);
  gfx->setCursor(10, 90);  gfx->print(a);
  gfx->setCursor(10, 130); gfx->print(b);
}

static void fatal(const char *why) {
  message("Stopped:", why);
  for (;;) delay(1000);
}

static void backToMenu() {
  const esp_partition_t *p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "boot-menu");
  if (!p) p = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "launcher");
  if (p && esp_ota_set_boot_partition(p) == ESP_OK) {
    ESP.restart();                   // no drawing: display task may be busy
  }
}

// BOOT: short press = next video, hold 1.5 s = boot menu
static bool checkButton() {
  static uint32_t downAt = 0;
  bool down = digitalRead(BTN_BOOT) == LOW;
  if (down) {
    if (!downAt) downAt = millis() | 1;
    else if (millis() - downAt > 1500) { backToMenu(); downAt = millis() | 1; }
    return false;
  }
  bool tap = downAt && millis() - downAt > 30 && millis() - downAt < 1500;
  downAt = 0;
  return tap;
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

static uint32_t audioRate = 22050;

// Media time in microseconds, driven by the audio that has really played.
static int64_t audioClock() {
  portENTER_CRITICAL(&clockMux);
  int64_t t0 = audioT0;
  uint64_t n = audioSamples;
  portEXIT_CRITICAL(&clockMux);
  if (!t0) return 0;
  int64_t wall = esp_timer_get_time() - t0;
  int64_t fed = (int64_t)(n * 1000000ULL / audioRate);
  return wall < fed ? wall : fed;
}

static void audioTask(void *) {
  alignas(4) static uint8_t in[1026];
  static int16_t out[1024];          // 512 stereo frames
  bool on = false;
  size_t carry = 0;
  for (;;) {
    if (!audioRun) {
      if (on) { i2s_channel_disable(tx); on = false; }
      carry = 0;
      audioIdle = true;
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    audioIdle = false;
    size_t n = carry + xStreamBufferReceive(audioSB, in + carry, 1024 - carry,
                                            pdMS_TO_TICKS(10));
    size_t samples = n / 2;
    if (!samples) { carry = n; continue; }
    const int16_t *src = (const int16_t *)in;
    for (size_t i = 0; i < samples; i++) {
      int16_t v = (int16_t)(((int32_t)src[i] * VOLUME) >> 8);
      out[2 * i] = out[2 * i + 1] = v;
    }
    carry = n & 1;
    if (carry) in[0] = in[n - 1];

    // after an underrun, move the clock origin so video does not race ahead
    portENTER_CRITICAL(&clockMux);
    if (audioT0) {
      int64_t now = esp_timer_get_time();
      int64_t fed = (int64_t)(audioSamples * 1000000ULL / audioRate);
      if (now - audioT0 > fed) audioT0 = now - fed;
    }
    portEXIT_CRITICAL(&clockMux);

    const uint8_t *p = (const uint8_t *)out;
    size_t bytes = samples * 4, done = 0;
    if (!on) {                       // fill DMA before starting the clock
      size_t loaded = 0;
      i2s_channel_preload_data(tx, p, bytes, &loaded);
      done = loaded;
      if (loaded == bytes) {         // room left: keep preloading
        portENTER_CRITICAL(&clockMux);
        audioSamples += samples;
        portEXIT_CRITICAL(&clockMux);
        continue;
      }
      i2s_channel_enable(tx);
      on = true;
      portENTER_CRITICAL(&clockMux);
      audioT0 = esp_timer_get_time();
      portEXIT_CRITICAL(&clockMux);
    }
    size_t written = 0;
    i2s_channel_write(tx, p + done, bytes - done, &written, portMAX_DELAY);
    portENTER_CRITICAL(&clockMux);
    audioSamples += samples;
    portEXIT_CRITICAL(&clockMux);
  }
}

// ----------------------------------------------------------------- display
static void displayTask(void *) {
  Shot s;
  for (;;) {
    xQueueReceive(showQ, &s, portMAX_DELAY);
    gfx->draw16bitBeRGBBitmap(s.x, s.y, fb[s.fb], s.w, s.h);
    xQueueSend(fbFreeQ, &s.fb, portMAX_DELAY);
  }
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
    }
  }
  Frame end = {-1, 0, 0};
  xQueueSend(readyQ, &end, portMAX_DELAY);
  readerDone = true;
  vTaskDelete(nullptr);
}

// ------------------------------------------------------------------ player
static bool decode(const Frame &f, int target, Shot &s) {
  jpeg_dec_io_t io = {};
  jpeg_dec_header_info_t info = {};
  io.inbuf = jpegSlot[f.slot];
  io.inbuf_len = f.len;
  if (jpeg_dec_parse_header(jpeg, &io, &info) != JPEG_ERR_OK) return false;
  if (info.width > gfx->width() || info.height > gfx->height()) return false;
  io.outbuf = (uint8_t *)fb[target];
  if (jpeg_dec_process(jpeg, &io) != JPEG_ERR_OK) return false;
  s.fb = target;
  s.w = info.width;
  s.h = info.height;
  s.x = (gfx->width() - s.w) / 2;
  s.y = (gfx->height() - s.h) / 2;
  return true;
}

static void play(const std::string &path) {
  if (!avi.open(path.c_str(), ioBuf, IO_BUF_SZ) || !avi.isMjpeg ||
      avi.width > 320 || avi.height > 240) {
    message("Unsupported file", "Need MJPEG <=320x240");
    avi.close(); delay(2500); return;
  }
  if (avi.hasAudio && (avi.audioFormat != 1 || avi.channels != 1 || avi.bits != 16 ||
                       avi.sampleRate < 8000 || avi.sampleRate > 48000)) {
    message("Unsupported audio", "Need mono pcm_s16le");
    avi.close(); delay(2500); return;
  }
  const bool sound = avi.hasAudio;
  if (sound) {
    audioRate = avi.sampleRate;
    i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(audioRate);
    i2s_channel_reconfig_std_clock(tx, &clk);   // channel is disabled here
  }

  // reset the pipeline (reader and audio are both stopped at this point)
  xQueueReset(freeQ);
  xQueueReset(readyQ);
  for (int i = 0; i < JPEG_SLOTS; i++) xQueueSend(freeQ, &i, 0);
  xStreamBufferReset(audioSB);
  audioT0 = 0;
  audioSamples = 0;
  abortFile = readerDone = false;
  gfx->fillScreen(0x0000);
  xTaskCreatePinnedToCore(readerTask, "reader", 6144, nullptr, 3, nullptr, 0);

  // prebuffer
  uint32_t start = millis();
  while (!readerDone && uxQueueMessagesWaiting(readyQ) < 8 &&
         xStreamBufferSpacesAvailable(audioSB) > 8192 && millis() - start < 2000)
    delay(2);

  audioRun = sound;
  int64_t wallT0 = esp_timer_get_time();
  uint32_t shown = 0, dropped = 0, lastIndex = 0;

  auto clockUs = [&]() -> int64_t {
    if (!sound) return esp_timer_get_time() - wallT0;
    // if the audio track ends early, keep the video moving on wall time
    if (readerDone && xStreamBufferIsEmpty(audioSB) && audioClock() > 0)
      return esp_timer_get_time() - audioT0;
    return audioClock();
  };

  for (;;) {
    Frame f;
    xQueueReceive(readyQ, &f, portMAX_DELAY);
    if (f.slot < 0) break;
    if (abortFile) { xQueueSend(freeQ, &f.slot, 0); continue; }   // drain
    if (checkButton() || storageUsbRemoved()) abortFile = true;
    lastIndex = f.index;
    int64_t due = (int64_t)f.index * avi.usPerFrame;

    // too late and another frame is waiting: skip to catch up
    if (clockUs() > due + 2 * (int64_t)avi.usPerFrame && uxQueueMessagesWaiting(readyQ)) {
      dropped++;
      xQueueSend(freeQ, &f.slot, 0);
      continue;
    }
    int target;
    xQueueReceive(fbFreeQ, &target, portMAX_DELAY);
    Shot s;
    bool ok = decode(f, target, s);
    xQueueSend(freeQ, &f.slot, 0);
    if (!ok) { xQueueSend(fbFreeQ, &target, 0); continue; }

    uint32_t waitStart = millis();
    while (clockUs() < due && millis() - waitStart < 500) {
      if (due - clockUs() > 2000) vTaskDelay(1);
    }
    xQueueSend(showQ, &s, portMAX_DELAY);
    shown++;
  }
  float seconds = (esp_timer_get_time() - wallT0) / 1e6f;

  // let the tail of the audio play, then stop
  uint32_t t = millis();
  while (!abortFile && sound && !xStreamBufferIsEmpty(audioSB) && millis() - t < 3000) delay(5);
  if (!abortFile && sound) delay(150);
  audioIdle = false;               // wait for a fresh acknowledgement
  audioRun = false;
  while (!audioIdle) delay(2);
  while (uxQueueMessagesWaiting(fbFreeQ) < 2) delay(2);
  avi.close();

  char a[32], b[32];
  snprintf(a, sizeof(a), "%.1f FPS shown", seconds > 0 ? shown / seconds : 0);
  snprintf(b, sizeof(b), "%lu dropped / %lu", (unsigned long)dropped,
           (unsigned long)(lastIndex + 1));
  Serial.printf("%s: %s, %s\n", path.c_str(), a, b);
  message(a, b);
  delay(1500);
}

static std::vector<std::string> listVideos(const std::string &dir) {
  std::vector<std::string> out;
  DIR *d = opendir(dir.c_str());
  if (!d) return out;
  while (dirent *e = readdir(d)) {
    const char *n = e->d_name;
    size_t len = strlen(n);
    if (n[0] != '.' && len > 4 && strcasecmp(n + len - 4, ".avi") == 0)
      out.push_back(dir + "/" + n);
  }
  closedir(d);
  std::sort(out.begin(), out.end());
  return out;
}

// -------------------------------------------------------------------- main
static std::vector<std::string> videos;

void setup() {
  Serial.begin(115200);
  pinMode(BTN_BOOT, INPUT_PULLUP);
  pinMode(TFT_BL, OUTPUT);
  if (!gfx->begin(TFT_SPI_HZ)) Serial.println("gfx begin failed");
  gfx->fillScreen(0x0000);
  digitalWrite(TFT_BL, HIGH);        // backlight on at boot
  disableCore0WDT();                 // core 0 runs busy SPI transfers

  if (!psramFound()) fatal("No PSRAM (PSRAM=opi)");
  for (int i = 0; i < JPEG_SLOTS; i++)
    if (!(jpegSlot[i] = (uint8_t *)heap_caps_aligned_alloc(16, JPEG_SLOT_SZ, MALLOC_CAP_SPIRAM)))
      fatal("PSRAM alloc");
  for (int i = 0; i < 2; i++)
    if (!(fb[i] = (uint16_t *)heap_caps_aligned_alloc(16, 320 * 240 * 2, MALLOC_CAP_SPIRAM)))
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
  cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_BE;
  if (jpeg_dec_open(&cfg, &jpeg) != JPEG_ERR_OK) fatal("JPEG decoder");
  if (!audioOpen(22050)) fatal("I2S");

  xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 2, nullptr, 0);

  message("Looking for SD card", "or USB drive...");
  const char *root;
  while (!(root = storageMount(5000))) {
    message("No SD card / USB drive", "Insert FAT32 media");
    for (int i = 0; i < 100; i++) { checkButton(); delay(10); }
  }
  videos = listVideos(std::string(root) + VIDEO_DIR);
}

void loop() {
  if (videos.empty()) {
    message("No .avi files in", "/videos");
    while (!storageUsbRemoved()) { checkButton(); delay(10); }
    ESP.restart();
  }
  for (const auto &v : videos) {
    if (storageUsbRemoved()) ESP.restart();
    play(v);
  }
}
