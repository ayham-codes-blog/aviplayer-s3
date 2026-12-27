// Read-only reader for uncompressed 16-bit PCM WAV (mono or stereo).
#pragma once
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>

class WavFile {
public:
  uint16_t channels = 0;
  uint32_t rate = 0, dataBytes = 0;

  bool open(const char *path) {
    close();
    channels = 0; rate = dataBytes = _left = 0;
    _fd = ::open(path, O_RDONLY);
    if (_fd < 0) return false;
    off_t fileSize = lseek(_fd, 0, SEEK_END);
    lseek(_fd, 0, SEEK_SET);

    uint8_t h[12];
    if (!exact(h, 12) || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) return false;
    bool haveFmt = false;
    while (exact(h, 8)) {
      uint32_t size = le32(h + 4);
      off_t body = lseek(_fd, 0, SEEK_CUR);
      if (!memcmp(h, "data", 4)) {
        if (!haveFmt) return false;
        uint32_t avail = fileSize > body ? (uint32_t)(fileSize - body) : 0;
        if (size == 0 || size > avail) size = avail;   // truncated / unfinished header
        dataBytes = _left = size - size % (2 * channels);
        return dataBytes > 0;
      }
      if (!memcmp(h, "fmt ", 4)) {
        uint8_t f[40] = {0};
        size_t take = size < sizeof(f) ? size : sizeof(f);
        if (size < 16 || !exact(f, take)) return false;
        uint16_t format = le16(f);
        if (format == 0xFFFE && take >= 26) format = le16(f + 24);   // extensible
        channels = le16(f + 2);
        rate = le32(f + 4);
        if (format != 1 || le16(f + 14) != 16 || channels < 1 || channels > 2 ||
            rate < 8000 || rate > 48000) return false;
        haveFmt = true;
      }
      if (size > (uint32_t)fileSize) return false;
      if (lseek(_fd, body + size + (size & 1), SEEK_SET) < 0) return false;
    }
    return false;
  }

  // Returns 0 at the end of the data or on a read error.
  size_t read(uint8_t *dst, size_t n) {
    if (n > _left) n = _left;
    if (!n) return 0;
    ssize_t r = ::read(_fd, dst, n);
    if (r <= 0) { _left = 0; return 0; }
    _left -= r;
    return r;
  }

  void close() { if (_fd >= 0) ::close(_fd); _fd = -1; }

private:
  int _fd = -1;
  uint32_t _left = 0;

  static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
  static uint32_t le32(const uint8_t *p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
  }
  bool exact(uint8_t *dst, size_t n) { return ::read(_fd, dst, n) == (ssize_t)n; }
};
