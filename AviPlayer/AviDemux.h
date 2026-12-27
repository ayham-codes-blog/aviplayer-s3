// Minimal sequential AVI (RIFF / OpenDML) demuxer for MJPEG + PCM.
// Reads the file strictly front to back (no idx1, no seeking between
// audio and video), which is what SD-over-SPI and full-speed USB like.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>

class AviDemux {
public:
  enum Type { END, VIDEO, AUDIO };

  uint32_t usPerFrame = 0;
  uint16_t width = 0, height = 0;
  bool     isMjpeg = false;
  bool     hasAudio = false;
  uint16_t audioFormat = 0, channels = 0, bits = 0;
  uint32_t sampleRate = 0;

  // buf: caller-owned I/O buffer (32 KB, DMA-capable on the ESP32)
  bool open(const char *path, uint8_t *buf, size_t cap) {
    close();
    _buf = buf; _cap = cap; _pos = _len = 0; _left = 0; _pad = false;
    usPerFrame = 0; width = height = 0; isMjpeg = hasAudio = false;
    audioFormat = channels = bits = 0; sampleRate = 0;
    _fd = ::open(path, O_RDONLY);
    if (_fd < 0) return false;

    uint8_t h[12];
    if (!raw(h, 12) || memcmp(h, "RIFF", 4) || memcmp(h + 8, "AVI ", 4)) return false;

    uint32_t strType = 0;                  // 1 = video strh, 2 = audio strh
    for (;;) {
      if (!raw(h, 8)) return false;
      uint32_t size = le32(h + 4);
      if (!memcmp(h, "LIST", 4)) {
        uint8_t t[4];
        if (size < 4 || !raw(t, 4)) return false;
        if (!memcmp(t, "movi", 4)) return usPerFrame != 0 && width && height;
        if (!memcmp(t, "hdrl", 4) || !memcmp(t, "strl", 4)) continue;
        if (!drop(size - 4 + (size & 1))) return false;
        continue;
      }
      uint8_t d[56] = {0};
      size_t take = size < sizeof(d) ? size : sizeof(d);
      bool wanted = !memcmp(h, "avih", 4) || !memcmp(h, "strh", 4) || !memcmp(h, "strf", 4);
      if (!wanted) { if (!drop(size + (size & 1))) return false; continue; }
      if (!raw(d, take) || !drop(size - take + (size & 1))) return false;

      if (!memcmp(h, "avih", 4)) {
        usPerFrame = le32(d);
      } else if (!memcmp(h, "strh", 4)) {
        strType = !memcmp(d, "vids", 4) ? 1 : !memcmp(d, "auds", 4) ? 2 : 0;
        if (strType == 1) {
          uint32_t scale = le32(d + 20), rate = le32(d + 24);
          if (scale && rate) usPerFrame = (uint32_t)(1000000ULL * scale / rate);
        }
      } else if (strType == 1) {           // BITMAPINFOHEADER
        width = (uint16_t)le32(d + 4);
        height = (uint16_t)le32(d + 8);
        isMjpeg = !memcmp(d + 16, "MJPG", 4) || !memcmp(d + 16, "mjpg", 4);
      } else if (strType == 2) {           // WAVEFORMATEX
        audioFormat = le16(d);
        channels = le16(d + 2);
        sampleRate = le32(d + 4);
        bits = le16(d + 14);
        hasAudio = true;
      }
    }
  }

  // Returns the next audio/video chunk; read its payload with read().
  // Any unread payload is skipped automatically on the next call.
  Type next(uint32_t &size) {
    if (!drop(_left + (_pad ? 1 : 0))) return END;
    _left = 0; _pad = false;
    uint8_t h[8], t[4];
    for (;;) {
      if (!raw(h, 8)) return END;
      uint32_t s = le32(h + 4);
      if (!memcmp(h, "LIST", 4) || !memcmp(h, "RIFF", 4)) {
        if (s < 4 || !raw(t, 4)) return END;
        if (!memcmp(t, "movi", 4) || !memcmp(t, "rec ", 4) || !memcmp(t, "AVIX", 4)) continue;
        if (!drop(s - 4 + (s & 1))) return END;
        continue;
      }
      if (digit(h[0]) && digit(h[1])) {
        Type ty = END;
        if (h[2] == 'd' && (h[3] == 'c' || h[3] == 'b')) ty = VIDEO;
        else if (h[2] == 'w' && h[3] == 'b') ty = AUDIO;
        if (ty != END) { size = s; _left = s; _pad = s & 1; return ty; }
      }
      if (!drop(s + (s & 1))) return END;  // JUNK, idx1, ix##, ...
    }
  }

  // Read up to n bytes of the current chunk payload.
  size_t read(uint8_t *dst, size_t n) {
    if (n > _left) n = _left;
    if (!raw(dst, n)) return 0;
    _left -= n;
    return n;
  }

  void close() { if (_fd >= 0) ::close(_fd); _fd = -1; }

private:
  int _fd = -1;
  uint8_t *_buf = nullptr;
  size_t _cap = 0, _pos = 0, _len = 0;
  uint32_t _left = 0;
  bool _pad = false;

  static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
  static uint32_t le32(const uint8_t *p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
  }
  static bool digit(uint8_t c) { return c >= '0' && c <= '9'; }

  bool fill() {
    ssize_t r = ::read(_fd, _buf, _cap);
    if (r <= 0) return false;
    _pos = 0; _len = r;
    return true;
  }
  bool raw(uint8_t *dst, size_t n) {
    while (n) {
      if (_pos == _len && !fill()) return false;
      size_t c = _len - _pos < n ? _len - _pos : n;
      memcpy(dst, _buf + _pos, c);
      dst += c; _pos += c; n -= c;
    }
    return true;
  }
  bool drop(size_t n) {
    while (n) {
      if (_pos == _len && !fill()) return false;
      size_t c = _len - _pos < n ? _len - _pos : n;
      _pos += c; n -= c;
    }
    return true;
  }
};
