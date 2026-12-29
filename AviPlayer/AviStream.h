// Seekable AVI (MJPEG + PCM or MP3) demuxer. Same parsing as AviDemux.h, plus
// position tracking, idx1-based seeking and a chunk-hopping fallback.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include "esp_heap_caps.h"

class AviStream {
public:
  enum Type { END, VIDEO, AUDIO };

  uint32_t usPerFrame = 0, totalFrames = 0;
  uint16_t width = 0, height = 0;
  bool     isMjpeg = false, hasAudio = false;
  uint16_t audioFormat = 0, channels = 0, bits = 0;
  uint32_t sampleRate = 0;

  uint32_t index = 0;         // frame number of the last VIDEO chunk returned
  // Audio located before the read position: chunks for block-based MP3
  // (dwSampleSize 0, what FFmpeg writes for CBR and VBR), otherwise bytes.
  uint32_t audioPos = 0;
  uint32_t audioScale = 0, audioTick = 0, audioSampleSize = 0, avgBytes = 0;

  // Media time of audioPos, in microseconds.
  int64_t audioUs() const {
    if (perChunk()) return (int64_t)((uint64_t)audioPos * 1000000ULL * audioScale / audioTick);
    const uint32_t bps = audioFormat == 0x55 ? avgBytes : sampleRate * channels * 2;
    return bps ? (int64_t)((uint64_t)audioPos * 1000000ULL / bps) : 0;
  }

  bool open(const char *path, uint8_t *buf, size_t cap) {
    close();
    _buf = buf; _cap = cap; _readMax = cap;
    _bufOff = 0; _pos = _len = 0; _left = _next = 0;
    usPerFrame = totalFrames = 0; width = height = 0; isMjpeg = hasAudio = false;
    audioFormat = channels = bits = 0; sampleRate = 0;
    index = audioPos = _frame = 0;
    audioScale = audioTick = audioSampleSize = avgBytes = 0;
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
        if (!memcmp(t, "movi", 4)) {
          _moviStart = tell();
          _moviPos = _moviStart - 4;
          _moviSize = size;
          _next = _moviStart;
          return usPerFrame != 0 && width && height;
        }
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
        totalFrames = le32(d + 16);
      } else if (!memcmp(h, "strh", 4)) {
        strType = !memcmp(d, "vids", 4) ? 1 : !memcmp(d, "auds", 4) ? 2 : 0;
        if (strType == 1) {
          uint32_t scale = le32(d + 20), rate = le32(d + 24);
          if (scale && rate) usPerFrame = (uint32_t)(1000000ULL * scale / rate);
          if (le32(d + 32) > totalFrames) totalFrames = le32(d + 32);
        } else if (strType == 2) {
          audioScale = le32(d + 20);
          audioTick = le32(d + 24);
          audioSampleSize = le32(d + 44);
        }
      } else if (strType == 1) {           // BITMAPINFOHEADER
        width = (uint16_t)le32(d + 4);
        height = (uint16_t)le32(d + 8);
        isMjpeg = !memcmp(d + 16, "MJPG", 4) || !memcmp(d + 16, "mjpg", 4);
      } else if (strType == 2) {           // WAVEFORMATEX
        audioFormat = le16(d);
        channels = le16(d + 2);
        sampleRate = le32(d + 4);
        avgBytes = le32(d + 8);
        bits = le16(d + 14);
        hasAudio = true;
      }
    }
  }

  // Returns the next audio/video chunk; read its payload with read().
  Type next(uint32_t &size) {
    if (!seek(_next)) return END;      // past whatever was left unread
    _left = 0;
    uint8_t h[8], t[4];
    for (;;) {
      _hdr = tell();
      if (!raw(h, 8)) return END;
      uint32_t s = le32(h + 4);
      if (!memcmp(h, "LIST", 4) || !memcmp(h, "RIFF", 4)) {
        if (s < 4 || !raw(t, 4)) return END;
        if (!memcmp(t, "movi", 4) || !memcmp(t, "rec ", 4) || !memcmp(t, "AVIX", 4)) continue;
        if (!drop(s - 4 + (s & 1))) return END;
        continue;
      }
      Type ty = chunkType(h);
      if (ty != END) {
        size = s; _left = s;
        _next = tell() + s + (s & 1);
        if (ty == VIDEO) index = _frame++;
        else audioPos += perChunk() ? 1 : s;
        return ty;
      }
      if (!drop(s + (s & 1))) return END;  // JUNK, idx1, ix##, ...
    }
  }

  size_t read(uint8_t *dst, size_t n) {
    if (n > _left) n = _left;
    if (!raw(dst, n)) return 0;
    _left -= n;
    return n;
  }

  // Makes `target` the next video frame returned by next().
  bool seekFrame(uint32_t target) {
    if (target && !_indexTried) buildIndex();
    if (!target) return rewind();
    if (target < _count && jumpTo(target)) return true;

    // No usable index entry: hop over chunk headers instead.
    if (target < _frame) rewind();
    if (_count && _count - 1 > _frame && _count - 1 <= target) jumpTo(_count - 1);
    _readMax = 4096 < _cap ? 4096 : _cap;
    uint32_t size;
    Type t;
    bool found = false;
    while (!found && (t = next(size)) != END) found = t == VIDEO && index >= target;
    _readMax = _cap;
    if (!found) return false;
    _left = 0;
    _next = _hdr;
    _frame = index;
    return seek(_hdr);
  }

  void close() {
    if (_fd >= 0) ::close(_fd);
    _fd = -1;
    heap_caps_free(_off); heap_caps_free(_aud);
    _off = _aud = nullptr;
    _count = 0; _indexTried = false;
  }

private:
  int _fd = -1;
  uint8_t *_buf = nullptr;
  size_t _cap = 0, _readMax = 0, _pos = 0, _len = 0;
  uint32_t _bufOff = 0, _left = 0, _frame = 0, _hdr = 0, _next = 0;
  uint32_t _moviStart = 0, _moviPos = 0, _moviSize = 0;
  bool _indexTried = false;
  uint32_t *_off = nullptr, *_aud = nullptr, _count = 0;

  bool perChunk() const {
    return audioFormat == 0x55 && !audioSampleSize && audioScale && audioTick;
  }

  static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
  static uint32_t le32(const uint8_t *p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
  }
  static bool digit(uint8_t c) { return c >= '0' && c <= '9'; }
  static Type chunkType(const uint8_t *h) {
    if (!digit(h[0]) || !digit(h[1])) return END;
    if (h[2] == 'd' && (h[3] == 'c' || h[3] == 'b')) return VIDEO;
    if (h[2] == 'w' && h[3] == 'b') return AUDIO;
    return END;
  }

  uint32_t tell() const { return _bufOff + _pos; }
  bool seek(uint32_t off) {
    if (off >= _bufOff && off <= _bufOff + _len) { _pos = off - _bufOff; return true; }
    if (lseek(_fd, off, SEEK_SET) < 0) return false;
    _bufOff = off; _pos = _len = 0;
    return true;
  }
  bool rewind() {
    _frame = 0; audioPos = 0; _left = 0;
    _next = _moviStart;
    return seek(_moviStart);
  }
  bool jumpTo(uint32_t frame) {
    uint8_t h[4];
    uint32_t oldPos = tell();
    if (!seek(_off[frame]) || !raw(h, 4) || chunkType(h) != VIDEO || !seek(_off[frame])) {
      seek(oldPos);
      return false;
    }
    _frame = frame;
    _left = 0;
    _next = _off[frame];
    audioPos = _aud[frame];
    return true;
  }
  // Reads idx1 once per file, into PSRAM. Read position is restored.
  void buildIndex() {
    _indexTried = true;
    uint32_t back = tell();
    uint8_t h[16];
    if (seek(_moviPos + _moviSize + (_moviSize & 1)) && raw(h, 8) && !memcmp(h, "idx1", 4)) {
      uint32_t entries = le32(h + 4) / 16;
      uint32_t cap = entries < 400000 ? entries : 400000;
      if (totalFrames && totalFrames < cap) cap = totalFrames;
      _off = (uint32_t *)heap_caps_malloc(cap * 4, MALLOC_CAP_SPIRAM);
      _aud = (uint32_t *)heap_caps_malloc(cap * 4, MALLOC_CAP_SPIRAM);
      uint32_t base = 0, audio = 0;
      bool haveBase = false;
      for (uint32_t i = 0; _off && _aud && i < entries && _count < cap; i++) {
        if (!raw(h, 16)) break;
        Type t = chunkType(h);
        if (t == END) continue;
        uint32_t off = le32(h + 8);
        if (!haveBase) { base = off < _moviPos ? _moviPos : 0; haveBase = true; }
        if (t == VIDEO) { _off[_count] = base + off; _aud[_count] = audio; _count++; }
        else audio += perChunk() ? 1 : le32(h + 12);
      }
    }
    seek(back);
  }

  bool fill() {
    _bufOff += _len; _pos = _len = 0;
    ssize_t r = ::read(_fd, _buf, _readMax);
    if (r <= 0) return false;
    _len = r;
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
  bool drop(size_t n) { return n == 0 || seek(tell() + n); }
};
