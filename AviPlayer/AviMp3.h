// MP3 audio inside .avi: reassembles frames from 01wb payloads, decodes them
// with minimp3.h and hands mono 16-bit PCM to a sink. Chunk boundaries do not
// have to match frame boundaries.
#pragma once
#include "minimp3.h"

struct AviMp3 {
  // false = the sink gave up (file is closing)
  typedef bool (*Sink)(const uint8_t *pcm, size_t bytes);

  Mp3Dec *dec = nullptr;             // owned by the caller
  int rate = 0;                      // frames at another rate are false syncs
  bool synced = false;
  size_t have = 0;
  uint8_t buf[2048];                 // largest Layer III frame is 1441 bytes

  // Start of a file or after a seek.
  void reset() {
    have = 0;
    synced = false;
    if (dec) mp3Reset(dec);
  }

  // First frame header at the expected rate (any rate if wanted == 0); 0 = none.
  static int findRate(const uint8_t *p, size_t n) {
    Mp3Info f, g;
    for (size_t i = 0; i + 4 <= n; i++) {
      if (!mp3Header(p + i, f)) continue;
      const size_t nx = i + f.bytes;
      if (nx + 4 <= n && (!mp3Header(p + nx, g) || g.rate != f.rate)) continue;
      return f.rate;
    }
    return 0;
  }

  bool feed(const uint8_t *p, size_t n, Sink sink) {
    while (n) {
      size_t c = sizeof(buf) - have < n ? sizeof(buf) - have : n;
      memcpy(buf + have, p, c);
      have += c; p += c; n -= c;
      size_t at = 0;
      Mp3Info f, g;
      while (at + 4 <= have) {
        if (!mp3Header(buf + at, f) || f.rate != rate) { at++; synced = false; continue; }
        if (at + f.bytes > have) break;            // wait for the rest
        const size_t nx = at + f.bytes;
        // while hunting, a second header must follow if it is already here
        if (!synced && nx + 4 <= have && (!mp3Header(buf + nx, g) || g.rate != rate)) { at++; continue; }
        synced = true;
        mp3Decode(dec, buf + at, f);               // silence if the reservoir is short
        if (f.channels == 2)
          for (int i = 0; i < f.samples; i++)
            dec->pcm[i] = (int16_t)((dec->pcm[2 * i] + dec->pcm[2 * i + 1]) >> 1);
        if (!sink((const uint8_t *)dec->pcm, f.samples * sizeof(int16_t))) return false;
        at = nx;
      }
      have -= at;
      memmove(buf, buf + at, have);
    }
    return true;
  }
};
