#pragma once
// Still-picture WebP decoder: VP8 (lossy, RFC 6386), VP8L (lossless), VP8X
// with ALPH, and the first frame of an animation. Alpha is laid over white.
// VP8 is decoded one macroblock row at a time, so only VP8L and alpha need a
// buffer as large as the picture. All memory comes from WP_ALLOC.
//
// The constant tables are those of the VP8 / VP8L specifications, taken from
// libwebp. Copyright (c) 2010 Google Inc., BSD 3-clause licence:
// https://chromium.googlesource.com/webm/libwebp/+/main/COPYING
#include <stdint.h>
#include <string.h>
#ifndef WP_ALLOC
#include <esp_heap_caps.h>
#define WP_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#define WP_FREE(p)  heap_caps_free(p)
#endif

enum WpResult { WP_OK, WP_BAD, WP_MEM, WP_CANCEL };

struct WpSink {
  void *ctx;
  // The picture is w x h. Returns the shrink factor (1 = full size), or 0 to
  // give up for lack of memory.
  int (*begin)(void *ctx, int w, int h);
  // Output row y, w / factor pixels of R, G, B.
  void (*row)(void *ctx, int y, const uint8_t *rgb, int n);
  bool (*tick)(void *ctx);           // false = stop
};

static const uint8_t WP_COEF[1056] = {
  128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,
  128,128,128,128,128,128,128,128,128,253,136,254,255,228,219,128,128,128,128,128,189,129,242,255,
  227,213,255,219,128,128,128,106,126,227,252,214,209,255,255,128,128,128,1,98,248,255,236,226,
  255,255,128,128,128,181,133,238,254,221,234,255,154,128,128,128,78,134,202,247,198,180,255,219,
  128,128,128,1,185,249,255,243,255,128,128,128,128,128,184,150,247,255,236,224,128,128,128,128,
  128,77,110,216,255,236,230,128,128,128,128,128,1,101,251,255,241,255,128,128,128,128,128,170,
  139,241,252,236,209,255,255,128,128,128,37,116,196,243,228,255,255,255,128,128,128,1,204,254,
  255,245,255,128,128,128,128,128,207,160,250,255,238,128,128,128,128,128,128,102,103,231,255,211,
  171,128,128,128,128,128,1,152,252,255,240,255,128,128,128,128,128,177,135,243,255,234,225,128,
  128,128,128,128,80,129,211,255,194,224,128,128,128,128,128,1,1,255,128,128,128,128,128,128,
  128,128,246,1,255,128,128,128,128,128,128,128,128,255,128,128,128,128,128,128,128,128,128,128,
  198,35,237,223,193,187,162,160,145,155,62,131,45,198,221,172,176,220,157,252,221,1,68,47,
  146,208,149,167,221,162,255,223,128,1,149,241,255,221,224,255,255,128,128,128,184,141,234,253,
  222,220,255,199,128,128,128,81,99,181,242,176,190,249,202,255,255,128,1,129,232,253,214,197,
  242,196,255,255,128,99,121,210,250,201,198,255,202,128,128,128,23,91,163,242,170,187,247,210,
  255,255,128,1,200,246,255,234,255,128,128,128,128,128,109,178,241,255,231,245,255,255,128,128,
  128,44,130,201,253,205,192,255,255,128,128,128,1,132,239,251,219,209,255,165,128,128,128,94,
  136,225,251,218,190,255,255,128,128,128,22,100,174,245,186,161,255,199,128,128,128,1,182,249,
  255,232,235,128,128,128,128,128,124,143,241,255,227,234,128,128,128,128,128,35,77,181,251,193,
  211,255,205,128,128,128,1,157,247,255,236,231,255,255,128,128,128,121,141,235,255,225,227,255,
  255,128,128,128,45,99,188,251,195,217,255,224,128,128,128,1,1,251,255,213,255,128,128,128,
  128,128,203,1,248,255,255,128,128,128,128,128,128,137,1,177,255,224,255,128,128,128,128,128,
  253,9,248,251,207,208,255,192,128,128,128,175,13,224,243,193,185,249,198,255,255,128,73,17,
  171,221,161,179,236,167,255,234,128,1,95,247,253,212,183,255,255,128,128,128,239,90,244,250,
  211,209,255,255,128,128,128,155,77,195,248,188,195,255,255,128,128,128,1,24,239,251,218,219,
  255,205,128,128,128,201,51,219,255,196,186,128,128,128,128,128,69,46,190,239,201,218,255,228,
  128,128,128,1,191,251,255,255,128,128,128,128,128,128,223,165,249,255,213,255,128,128,128,128,
  128,141,124,248,255,255,128,128,128,128,128,128,1,16,248,255,255,128,128,128,128,128,128,190,
  36,230,255,236,255,128,128,128,128,128,149,1,255,128,128,128,128,128,128,128,128,1,226,255,
  128,128,128,128,128,128,128,128,247,192,255,128,128,128,128,128,128,128,128,240,128,255,128,128,
  128,128,128,128,128,128,1,134,252,255,255,128,128,128,128,128,128,213,62,250,255,255,128,128,
  128,128,128,128,55,93,255,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,
  128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,
  202,24,213,235,186,191,220,160,240,175,255,126,38,182,232,169,184,228,174,255,187,128,61,46,
  138,219,151,178,240,170,255,216,128,1,112,230,250,199,191,247,159,255,255,128,166,109,228,252,
  211,215,255,174,128,128,128,39,77,162,232,172,180,245,178,255,255,128,1,52,220,246,198,199,
  249,220,255,255,128,124,74,191,243,183,193,250,221,255,255,128,24,71,130,219,154,170,243,182,
  255,255,128,1,182,225,249,219,240,255,224,128,128,128,149,150,226,252,216,205,255,171,128,128,
  128,28,108,170,242,183,194,254,223,255,255,128,1,81,230,252,204,203,255,192,128,128,128,123,
  102,209,247,188,196,255,233,128,128,128,20,95,153,243,164,173,255,203,128,128,128,1,222,248,
  255,216,213,128,128,128,128,128,168,175,246,252,235,205,255,255,128,128,128,47,116,215,255,211,
  212,255,255,128,128,128,1,121,236,253,212,214,255,255,128,128,128,141,84,213,252,201,202,255,
  219,128,128,128,42,80,160,240,162,185,255,205,128,128,128,1,1,255,128,128,128,128,128,128,
  128,128,244,1,255,128,128,128,128,128,128,128,128,238,1,255,128,128,128,128,128,128,128,128,
};
static const uint8_t WP_UPDATE[1056] = {
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,176,246,255,255,255,255,255,255,255,255,255,223,241,252,255,
  255,255,255,255,255,255,255,249,253,253,255,255,255,255,255,255,255,255,255,244,252,255,255,255,
  255,255,255,255,255,234,254,254,255,255,255,255,255,255,255,255,253,255,255,255,255,255,255,255,
  255,255,255,255,246,254,255,255,255,255,255,255,255,255,239,253,254,255,255,255,255,255,255,255,
  255,254,255,254,255,255,255,255,255,255,255,255,255,248,254,255,255,255,255,255,255,255,255,251,
  255,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,253,254,
  255,255,255,255,255,255,255,255,251,254,254,255,255,255,255,255,255,255,255,254,255,254,255,255,
  255,255,255,255,255,255,255,254,253,255,254,255,255,255,255,255,255,250,255,254,255,254,255,255,
  255,255,255,255,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  217,255,255,255,255,255,255,255,255,255,255,225,252,241,253,255,255,254,255,255,255,255,234,250,
  241,250,253,255,253,254,255,255,255,255,254,255,255,255,255,255,255,255,255,255,223,254,254,255,
  255,255,255,255,255,255,255,238,253,254,254,255,255,255,255,255,255,255,255,248,254,255,255,255,
  255,255,255,255,255,249,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,253,255,255,255,255,255,255,255,255,255,247,254,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,253,254,255,255,255,255,255,255,255,255,252,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,254,254,
  255,255,255,255,255,255,255,255,253,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,254,253,255,255,255,255,255,255,255,255,250,255,255,255,255,255,255,
  255,255,255,255,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  186,251,250,255,255,255,255,255,255,255,255,234,251,244,254,255,255,255,255,255,255,255,251,251,
  243,253,254,255,254,255,255,255,255,255,253,254,255,255,255,255,255,255,255,255,236,253,254,255,
  255,255,255,255,255,255,255,251,253,253,254,254,255,255,255,255,255,255,255,254,254,255,255,255,
  255,255,255,255,255,254,254,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,254,255,255,255,255,255,255,255,255,255,254,254,255,255,255,255,255,255,255,255,
  255,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,254,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  248,255,255,255,255,255,255,255,255,255,255,250,254,252,254,255,255,255,255,255,255,255,248,254,
  249,253,255,255,255,255,255,255,255,255,253,253,255,255,255,255,255,255,255,255,246,253,253,255,
  255,255,255,255,255,255,255,252,254,251,254,254,255,255,255,255,255,255,255,254,252,255,255,255,
  255,255,255,255,255,248,254,253,255,255,255,255,255,255,255,255,253,255,254,254,255,255,255,255,
  255,255,255,255,251,254,255,255,255,255,255,255,255,255,245,251,254,255,255,255,255,255,255,255,
  255,253,253,254,255,255,255,255,255,255,255,255,255,251,253,255,255,255,255,255,255,255,255,252,
  253,254,255,255,255,255,255,255,255,255,255,254,255,255,255,255,255,255,255,255,255,255,252,255,
  255,255,255,255,255,255,255,255,249,255,254,255,255,255,255,255,255,255,255,255,255,254,255,255,
  255,255,255,255,255,255,255,255,253,255,255,255,255,255,255,255,255,250,255,255,255,255,255,255,
  255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
  255,255,254,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,
};
static const uint8_t WP_BMODE[900] = {
  231,120,48,89,115,113,120,152,112,152,179,64,126,170,118,46,70,95,175,69,143,80,85,82,
  72,155,103,56,58,10,171,218,189,17,13,152,114,26,17,163,44,195,21,10,173,121,24,80,
  195,26,62,44,64,85,144,71,10,38,171,213,144,34,26,170,46,55,19,136,160,33,206,71,
  63,20,8,114,114,208,12,9,226,81,40,11,96,182,84,29,16,36,134,183,89,137,98,101,
  106,165,148,72,187,100,130,157,111,32,75,80,66,102,167,99,74,62,40,234,128,41,53,9,
  178,241,141,26,8,107,74,43,26,146,73,166,49,23,157,65,38,105,160,51,52,31,115,128,
  104,79,12,27,217,255,87,17,7,87,68,71,44,114,51,15,186,23,47,41,14,110,182,183,
  21,17,194,66,45,25,102,197,189,23,18,22,88,88,147,150,42,46,45,196,205,43,97,183,
  117,85,38,35,179,61,39,53,200,87,26,21,43,232,171,56,34,51,104,114,102,29,93,77,
  39,28,85,171,58,165,90,98,64,34,22,116,206,23,34,43,166,73,107,54,32,26,51,1,
  81,43,31,68,25,106,22,64,171,36,225,114,34,19,21,102,132,188,16,76,124,62,18,78,
  95,85,57,50,48,51,193,101,35,159,215,111,89,46,111,60,148,31,172,219,228,21,18,111,
  112,113,77,85,179,255,38,120,114,40,42,1,196,245,209,10,25,109,88,43,29,140,166,213,
  37,43,154,61,63,30,155,67,45,68,1,209,100,80,8,43,154,1,51,26,71,142,78,78,
  16,255,128,34,197,171,41,40,5,102,211,183,4,1,221,51,50,17,168,209,192,23,25,82,
  138,31,36,171,27,166,38,44,229,67,87,58,169,82,115,26,59,179,63,59,90,180,59,166,
  93,73,154,40,40,21,116,143,209,34,39,175,47,15,16,183,34,223,49,45,183,46,17,33,
  183,6,98,15,32,183,57,46,22,24,128,1,54,17,37,65,32,73,115,28,128,23,128,205,
  40,3,9,115,51,192,18,6,223,87,37,9,115,59,77,64,21,47,104,55,44,218,9,54,
  53,130,226,64,90,70,205,40,41,23,26,57,54,57,112,184,5,41,38,166,213,30,34,26,
  133,152,116,10,32,134,39,19,53,221,26,114,32,73,255,31,9,65,234,2,15,1,118,73,
  75,32,12,51,192,255,160,43,51,88,31,35,67,102,85,55,186,85,56,21,23,111,59,205,
  45,37,192,55,38,70,124,73,102,1,34,98,125,98,42,88,104,85,117,175,82,95,84,53,
  89,128,100,113,101,45,75,79,123,47,51,128,81,171,1,57,17,5,71,102,57,53,41,49,
  38,33,13,121,57,73,26,1,85,41,10,67,138,77,110,90,47,114,115,21,2,10,102,255,
  166,23,6,101,29,16,10,85,128,101,196,26,57,18,10,102,102,213,34,20,43,117,20,15,
  36,163,128,68,1,26,102,61,71,37,34,53,31,243,192,69,60,71,38,73,119,28,222,37,
  68,45,128,34,1,47,11,245,171,62,17,19,70,146,85,55,62,70,37,43,37,154,100,163,
  85,160,1,63,9,92,136,28,64,32,201,85,75,15,9,9,64,255,184,119,16,86,6,28,
  5,64,255,25,248,1,56,8,17,132,137,255,55,116,128,58,15,20,82,135,57,26,121,40,
  164,50,31,137,154,133,25,35,218,51,103,44,131,131,123,31,6,158,86,40,64,135,148,224,
  45,183,128,22,26,17,131,240,154,14,1,209,45,16,21,91,64,222,7,1,197,56,21,39,
  155,60,138,23,102,213,83,12,13,54,192,255,68,47,28,85,26,85,85,128,128,32,146,171,
  18,11,7,63,144,171,4,4,246,35,27,10,146,174,171,12,26,128,190,80,35,99,180,80,
  126,54,45,85,126,47,87,176,51,41,20,32,101,75,128,139,118,146,116,128,85,56,41,15,
  176,236,85,37,9,62,71,30,17,119,118,255,17,18,138,101,38,60,138,55,70,43,26,142,
  146,36,19,30,171,255,97,27,20,138,45,61,62,219,1,81,188,64,32,41,20,117,151,142,
  20,21,163,112,19,12,61,195,128,48,4,24,
};
static const uint8_t WP_DCQ[128] = {
  4,5,6,7,8,9,10,10,11,12,13,14,15,16,17,17,18,19,20,20,21,21,22,22,
  23,23,24,25,25,26,27,28,29,30,31,32,33,34,35,36,37,37,38,39,40,41,42,43,
  44,45,46,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,
  67,68,69,70,71,72,73,74,75,76,76,77,78,79,80,81,82,83,84,85,86,87,88,89,
  91,93,95,96,98,100,101,102,104,106,108,110,112,114,116,118,122,124,126,128,130,132,134,136,
  138,140,143,145,148,151,154,157,
};
static const uint16_t WP_ACQ[128] = {
  4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,
  28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,
  52,53,54,55,56,57,58,60,62,64,66,68,70,72,74,76,78,80,82,84,86,88,90,92,
  94,96,98,100,102,104,106,108,110,112,114,116,119,122,125,128,131,134,137,140,143,146,149,152,
  155,158,161,164,167,170,173,177,181,185,189,193,197,201,205,209,213,217,221,225,229,234,239,245,
  249,254,259,264,269,274,279,284,
};
static const uint8_t WP_PLANE[120] = {
  24,7,23,25,40,6,39,41,22,26,38,42,56,5,55,57,21,27,54,58,37,43,72,4,
  71,73,20,28,53,59,70,74,36,44,88,69,75,52,60,3,87,89,19,29,86,90,35,45,
  68,76,85,91,51,61,104,2,103,105,18,30,102,106,34,46,84,92,67,77,101,107,50,62,
  120,1,119,121,83,93,17,31,100,108,66,78,118,122,33,47,117,123,49,63,99,109,82,94,
  0,116,124,65,79,16,32,98,110,48,115,125,81,95,64,114,126,97,111,80,113,127,96,112,
};

static inline uint32_t wpLe16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static inline uint32_t wpLe24(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16); }
static inline uint32_t wpLe32(const uint8_t *p) { return wpLe24(p) | ((uint32_t)p[3] << 24); }
static inline int wpClip(int v, int hi) { return v < 0 ? 0 : v > hi ? hi : v; }
static inline uint8_t wpByte(int v) { return (v & ~255) ? (v < 0 ? 0 : 255) : v; }
static void *wpZero(size_t n) {
  void *p = WP_ALLOC(n);
  if (p) memset(p, 0, n);
  return p;
}

// ------------------------------------------------------------- output stage
// Takes full-size RGB rows of the frame, places them on the canvas, shrinks.
struct WpOut {
  const WpSink *sink;
  int cw, ch;                        // canvas
  int fx, fy, fw, fh;                // frame inside it
  int f, ow, oh, next;               // shrink factor, output size, next row
  uint8_t *line;                     // one output row
  bool open(const WpSink &s) {
    sink = &s;
    f = s.begin(s.ctx, cw, ch);
    if (f < 1) return false;
    ow = cw / f;
    oh = ch / f;
    next = 0;
    line = (uint8_t *)WP_ALLOC((size_t)ow * 3 + 3);
    return line != nullptr;
  }
  // Emits every output row above canvas row `y` that lies outside the frame.
  void blank(int y) {
    while (next < oh && next * f < y) {
      memset(line, 255, (size_t)ow * 3);
      sink->row(sink->ctx, next++, line, ow);
    }
  }
  // Frame row y: get(x) writes pixel x as R, G, B.
  template <class Get> void row(int y, Get get) {
    const int cy = fy + y;
    blank(cy);
    if (next >= oh || next * f != cy) return;
    for (int ox = 0; ox < ow; ox++) {
      const int x = ox * f - fx;
      uint8_t *o = line + ox * 3;
      if (x < 0 || x >= fw) o[0] = o[1] = o[2] = 255;
      else get(x, o);
    }
    sink->row(sink->ctx, next++, line, ow);
  }
  void close() { blank(ch); }
};

static inline void wpOverWhite(uint8_t *o, uint32_t a) {
  if (a == 255) return;
  for (int i = 0; i < 3; i++) o[i] = (o[i] * a + 255 * (255 - a) + 127) / 255;
}

// ===================================================================== VP8L
struct WlBits {
  const uint8_t *p, *end;
  uint64_t v;
  int n;
  bool eof;
  void fill() {
    while (n <= 56 && p < end) { v |= (uint64_t)*p++ << n; n += 8; }
  }
  void drop(int k) {
    if (k > n) { eof = true; k = n; }
    v >>= k;
    n -= k;
  }
  uint32_t read(int k) {             // k <= 24
    if (n < k) fill();
    const uint32_t r = (uint32_t)v & ((1u << k) - 1);
    drop(k);
    return r;
  }
};

struct WlCode {
  uint16_t fast[256];                // (symbol << 4) | length, for codes <= 8 bits
  uint16_t count[16];
  uint16_t *sorted;                  // symbols by code length
  int single;                        // >= 0: the only symbol, takes no bits
};

static bool wlBuild(WlCode &c, const uint8_t *len, int n) {
  memset(c.fast, 0, sizeof(c.fast));
  memset(c.count, 0, sizeof(c.count));
  c.single = -1;
  int used = 0, last = 0;
  for (int i = 0; i < n; i++)
    if (len[i]) { c.count[len[i]]++; used++; last = i; }
  if (!used) { c.single = 0; return true; }
  c.sorted = (uint16_t *)WP_ALLOC(used * 2);
  if (!c.sorted) return false;
  if (used == 1) { c.single = last; return true; }
  int left = 1, offs[16] = {};
  for (int l = 1; l < 16; l++) {
    left = (left << 1) - c.count[l];
    if (left < 0) return false;
    if (l < 15) offs[l + 1] = offs[l] + c.count[l];
  }
  if (left) return false;            // incomplete
  for (int i = 0; i < n; i++)
    if (len[i]) c.sorted[offs[len[i]]++] = i;
  int code = 0, at = 0;
  for (int l = 1; l <= 8; l++) {
    for (int k = 0; k < c.count[l]; k++, code++, at++) {
      int rev = 0;
      for (int b = 0; b < l; b++) rev |= ((code >> b) & 1) << (l - 1 - b);
      for (int j = rev; j < 256; j += 1 << l) c.fast[j] = (c.sorted[at] << 4) | l;
    }
    code <<= 1;
  }
  return true;
}

static int wlSym(WlBits &b, const WlCode &c) {
  if (c.single >= 0) return c.single;
  if (b.n < 16) b.fill();
  const uint16_t e = c.fast[b.v & 255];
  if (e) { b.drop(e & 15); return e >> 4; }
  int code = 0, first = 0, index = 0;
  for (int l = 1; l < 16; l++) {
    code |= (int)b.read(1);
    const int cnt = c.count[l];
    if (code - first < cnt) return c.sorted[index + code - first];
    index += cnt;
    first = (first + cnt) << 1;
    code <<= 1;
  }
  b.eof = true;
  return 0;
}

static WpResult wlReadCode(WlBits &b, int alphabet, WlCode &c, uint8_t *len /* >= 2328 */) {
  memset(len, 0, alphabet);
  if (b.read(1)) {                   // simple code: one or two symbols
    const int two = b.read(1);
    const uint32_t s0 = b.read(b.read(1) ? 8 : 1);
    if ((int)s0 >= alphabet) return WP_BAD;
    len[s0] = 1;
    if (two) {
      const uint32_t s1 = b.read(8);
      if ((int)s1 >= alphabet) return WP_BAD;
      len[s1] = 1;
    }
  } else {
    static const uint8_t order[19] = {17, 18, 0, 1, 2, 3, 4, 5, 16, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    uint8_t cl[19] = {};
    const int num = b.read(4) + 4;
    for (int i = 0; i < num; i++) cl[order[i]] = b.read(3);
    WlCode lc = {};
    if (!wlBuild(lc, cl, 19)) { WP_FREE(lc.sorted); return WP_BAD; }
    int max = alphabet;
    if (b.read(1)) max = 2 + b.read(2 + 2 * b.read(3));
    int prev = 8, s = 0;
    WpResult r = WP_OK;
    while (s < alphabet && max-- && !b.eof) {
      const int v = wlSym(b, lc);
      if (v < 16) {
        len[s++] = v;
        if (v) prev = v;
      } else {
        const int rep = v == 16 ? 3 + b.read(2) : v == 17 ? 3 + b.read(3) : 11 + b.read(7);
        if (s + rep > alphabet) { r = WP_BAD; break; }
        const int fill = v == 16 ? prev : 0;
        for (int i = 0; i < rep; i++) len[s++] = fill;
      }
    }
    WP_FREE(lc.sorted);
    if (r != WP_OK) return r;
  }
  if (b.eof) return WP_BAD;
  return wlBuild(c, len, alphabet) ? WP_OK : WP_BAD;
}

static inline uint32_t wlPrefix(WlBits &b, int sym) {
  if (sym < 4) return sym + 1;
  const int extra = (sym - 2) >> 1;
  return ((2 + (sym & 1)) << extra) + b.read(extra) + 1;
}

static inline uint32_t wlAdd(uint32_t a, uint32_t b) {
  return (((a & 0xFF00FF00u) + (b & 0xFF00FF00u)) & 0xFF00FF00u) |
         (((a & 0x00FF00FFu) + (b & 0x00FF00FFu)) & 0x00FF00FFu);
}
static inline uint32_t wlAvg(uint32_t a, uint32_t b) { return (((a ^ b) & 0xFEFEFEFEu) >> 1) + (a & b); }

static uint32_t wlPredict(int mode, uint32_t L, const uint32_t *up) {
  const uint32_t T = up[0], TL = up[-1], TR = up[1];
  switch (mode) {
    case 1: return L;
    case 2: return T;
    case 3: return TR;
    case 4: return TL;
    case 5: return wlAvg(wlAvg(L, TR), T);
    case 6: return wlAvg(L, TL);
    case 7: return wlAvg(L, T);
    case 8: return wlAvg(TL, T);
    case 9: return wlAvg(T, TR);
    case 10: return wlAvg(wlAvg(L, TL), wlAvg(T, TR));
    case 11: {
      int d = 0;
      for (int s = 0; s < 32; s += 8) {
        const int l = (L >> s) & 255, t = (T >> s) & 255, c = (TL >> s) & 255;
        d += (t > c ? t - c : c - t) - (l > c ? l - c : c - l);
      }
      return d < 0 ? L : T;          // the neighbour closer to L + T - TL
    }
    case 12:
    case 13: {
      uint32_t r = 0;
      const uint32_t av = wlAvg(L, T);
      for (int s = 0; s < 32; s += 8) {
        const int c = (TL >> s) & 255;
        int v;
        if (mode == 12) v = (int)((L >> s) & 255) + (int)((T >> s) & 255) - c;
        else { const int a = (av >> s) & 255; v = a + (a - c) / 2; }
        r |= (uint32_t)wpByte(v) << s;
      }
      return r;
    }
    default: return 0xFF000000u;
  }
}

struct WlTransform { uint8_t type, bits; int w; uint32_t *data; };

// Decodes one entropy-coded image of w x h. `top` = the picture itself, which
// alone may use several code groups.
static WpResult wlImage(WlBits &b, int w, int h, bool top, uint32_t *out, const WpSink *sink) {
  int cacheBits = 0, hbits = 0, hw = 0, groups = 1;
  uint32_t *cache = nullptr, *huff = nullptr;
  WlCode *codes = nullptr;
  uint8_t *len = nullptr;
  WpResult res = WP_BAD;
  do {
    if (b.read(1)) {
      cacheBits = b.read(4);
      if (cacheBits < 1 || cacheBits > 11) break;
      cache = (uint32_t *)wpZero((size_t)4 << cacheBits);
      if (!cache) { res = WP_MEM; break; }
    }
    if (top && b.read(1)) {
      hbits = b.read(3) + 2;
      hw = (w + (1 << hbits) - 1) >> hbits;
      const int hh = (h + (1 << hbits) - 1) >> hbits;
      huff = (uint32_t *)WP_ALLOC((size_t)hw * hh * 4);
      if (!huff) { res = WP_MEM; break; }
      const WpResult r = wlImage(b, hw, hh, false, huff, sink);
      if (r != WP_OK) { res = r; break; }
      for (int i = 0; i < hw * hh; i++) {
        huff[i] = (huff[i] >> 8) & 0xFFFF;
        if ((int)huff[i] >= groups) groups = huff[i] + 1;
      }
      if (groups > 2600) { res = WP_MEM; break; }
    }
    codes = (WlCode *)wpZero((size_t)groups * 5 * sizeof(WlCode));
    len = (uint8_t *)WP_ALLOC(256 + 24 + 2048);
    if (!codes || !len) { res = WP_MEM; break; }
    const int green = 256 + 24 + (cacheBits ? 1 << cacheBits : 0);
    const int sizes[5] = {green, 256, 256, 256, 40};
    res = WP_OK;
    for (int i = 0; i < groups * 5 && res == WP_OK; i++) res = wlReadCode(b, sizes[i % 5], codes[i], len);
    if (res != WP_OK) break;

    const size_t total = (size_t)w * h;
    size_t at = 0, cached = 0;
    int x = 0, y = 0, polled = 0;
    const WlCode *g = codes;
    while (at < total) {
      if (huff) g = codes + 5 * huff[(y >> hbits) * hw + (x >> hbits)];
      const int s = wlSym(b, g[0]);
      size_t n = 1;
      if (s < 256) {
        const uint32_t red = wlSym(b, g[1]), blue = wlSym(b, g[2]), alpha = wlSym(b, g[3]);
        out[at] = (alpha << 24) | (red << 16) | (s << 8) | blue;
      } else if (s < 256 + 24) {
        n = wlPrefix(b, s - 256);
        const uint32_t code = wlPrefix(b, wlSym(b, g[4]));
        long dist;
        if (code > 120) dist = code - 120;
        else {
          const int v = WP_PLANE[code - 1];
          dist = (long)(v >> 4) * w + 8 - (v & 15);
          if (dist < 1) dist = 1;
        }
        if ((size_t)dist > at || n > total - at) { res = WP_BAD; break; }
        for (size_t i = 0; i < n; i++) out[at + i] = out[at + i - dist];
      } else {
        const int key = s - 256 - 24;
        if (!cache || key >= (1 << cacheBits)) { res = WP_BAD; break; }
        while (cached < at) { const uint32_t c = out[cached++]; cache[(0x1E35A7BDu * c) >> (32 - cacheBits)] = c; }
        out[at] = cache[key];
      }
      at += n;
      if (cache)
        while (cached < at) { const uint32_t c = out[cached++]; cache[(0x1E35A7BDu * c) >> (32 - cacheBits)] = c; }
      x += n;
      while (x >= w) { x -= w; y++; }
      if (b.eof) { res = WP_BAD; break; }
      if ((polled += n) >= 16384) {
        polled = 0;
        if (!sink->tick(sink->ctx)) { res = WP_CANCEL; break; }
      }
    }
  } while (false);
  if (codes)
    for (int i = 0; i < groups * 5; i++) WP_FREE(codes[i].sorted);
  WP_FREE(codes);
  WP_FREE(len);
  WP_FREE(huff);
  WP_FREE(cache);
  return res;
}

// The stream after the header: w x h pixels of ARGB into a new buffer.
static WpResult wlStream(WlBits &b, int w, int h, uint32_t **out, const WpSink *sink) {
  WlTransform t[4] = {};
  int nt = 0, seen = 0, xw = w;
  uint32_t *px = nullptr;
  WpResult res = WP_OK;
  while (res == WP_OK && b.read(1)) {
    const int type = b.read(2);
    if (seen & (1 << type)) { res = WP_BAD; break; }
    seen |= 1 << type;
    WlTransform &q = t[nt++];
    q.type = type;
    q.w = xw;
    if (type == 0 || type == 1) {
      q.bits = b.read(3) + 2;
      const int tw = (xw + (1 << q.bits) - 1) >> q.bits, th = (h + (1 << q.bits) - 1) >> q.bits;
      q.data = (uint32_t *)WP_ALLOC((size_t)tw * th * 4);
      res = q.data ? wlImage(b, tw, th, false, q.data, sink) : WP_MEM;
    } else if (type == 3) {
      const int n = b.read(8) + 1;
      q.bits = n <= 2 ? 3 : n <= 4 ? 2 : n <= 16 ? 1 : 0;
      q.data = (uint32_t *)wpZero(256 * 4);
      res = q.data ? wlImage(b, n, 1, false, q.data, sink) : WP_MEM;
      if (res == WP_OK)
        for (int i = 1; i < n; i++) q.data[i] = wlAdd(q.data[i], q.data[i - 1]);
      xw = (xw + (1 << q.bits) - 1) >> q.bits;
    }
  }
  if (res == WP_OK) {
    px = (uint32_t *)WP_ALLOC((size_t)w * h * 4 + 4);
    res = px ? wlImage(b, xw, h, true, px, sink) : WP_MEM;
  }
  for (int i = nt - 1; i >= 0 && res == WP_OK; i--) {
    const WlTransform &q = t[i];
    if (q.type == 2) {               // subtract green
      for (size_t k = 0; k < (size_t)q.w * h; k++) {
        const uint32_t c = px[k], gr = (c >> 8) & 255;
        px[k] = (c & 0xFF00FF00u) | ((c + ((gr << 16) | gr)) & 0x00FF00FFu);
      }
    } else if (q.type == 0) {        // predictor
      const int tw = (q.w + (1 << q.bits) - 1) >> q.bits;
      for (int y = 0; y < h; y++) {
        uint32_t *r = px + (size_t)y * q.w;
        for (int x = 0; x < q.w; x++) {
          uint32_t p;
          if (!y) p = x ? r[x - 1] : 0xFF000000u;
          else if (!x) p = r[-q.w];
          else p = wlPredict((q.data[(y >> q.bits) * tw + (x >> q.bits)] >> 8) & 15, r[x - 1], r + x - q.w);
          r[x] = wlAdd(r[x], p);
        }
      }
    } else if (q.type == 1) {        // cross colour
      const int tw = (q.w + (1 << q.bits) - 1) >> q.bits;
      for (int y = 0; y < h; y++) {
        uint32_t *r = px + (size_t)y * q.w;
        for (int x = 0; x < q.w; x++) {
          const uint32_t m = q.data[(y >> q.bits) * tw + (x >> q.bits)], c = r[x];
          const int8_t gr = c >> 8;
          const int red = (((c >> 16) & 255) + (((int8_t)m * gr) >> 5)) & 255;
          const int blue = ((c & 255) + (((int8_t)(m >> 8) * gr) >> 5) +
                            (((int8_t)(m >> 16) * (int8_t)red) >> 5)) & 255;
          r[x] = (c & 0xFF00FF00u) | (red << 16) | blue;
        }
      }
    } else {                         // colour indexing, last row first: in place
      const int per = 8 >> q.bits, mask = (1 << per) - 1;
      const int packed = (q.w + (1 << q.bits) - 1) >> q.bits;
      for (int y = h - 1; y >= 0; y--)
        for (int x = q.w - 1; x >= 0; x--) {
          const uint32_t c = px[(size_t)y * packed + (x >> q.bits)];
          px[(size_t)y * q.w + x] = q.data[((c >> 8) >> ((x & ((1 << q.bits) - 1)) * per)) & mask];
        }
    }
  }
  for (int i = 0; i < nt; i++) WP_FREE(t[i].data);
  if (res != WP_OK) { WP_FREE(px); px = nullptr; }
  *out = px;
  return res;
}

static WpResult wlDecode(const uint8_t *d, size_t n, WpOut &o, const WpSink &sink) {
  if (n < 5 || d[0] != 0x2F) return WP_BAD;
  WlBits b = {d + 1, d + n, 0, 0, false};
  const int w = b.read(14) + 1, h = b.read(14) + 1;
  b.read(1);
  if (b.read(3) || w != o.fw || h != o.fh) return WP_BAD;
  uint32_t *px = nullptr;
  const WpResult r = wlStream(b, w, h, &px, &sink);
  if (r != WP_OK) return r;
  if (!o.open(sink)) { WP_FREE(px); return WP_MEM; }
  for (int y = 0; y < h; y++) {
    const uint32_t *s = px + (size_t)y * w;
    o.row(y, [s](int x, uint8_t *q) {
      const uint32_t c = s[x];
      q[0] = c >> 16; q[1] = c >> 8; q[2] = c;
      wpOverWhite(q, c >> 24);
    });
  }
  o.close();
  WP_FREE(px);
  return WP_OK;
}

// The ALPH chunk: one byte per pixel.
static WpResult wpAlpha(const uint8_t *d, size_t n, int w, int h, uint8_t **out, const WpSink &sink) {
  if (n < 1) return WP_BAD;
  const int method = d[0] & 3, filter = (d[0] >> 2) & 3;
  uint8_t *a = (uint8_t *)WP_ALLOC((size_t)w * h);
  if (!a) return WP_MEM;
  WpResult r = WP_OK;
  if (method == 0) {
    if (n - 1 < (size_t)w * h) r = WP_BAD;
    else memcpy(a, d + 1, (size_t)w * h);
  } else if (method == 1) {
    WlBits b = {d + 1, d + n, 0, 0, false};
    uint32_t *px = nullptr;
    r = wlStream(b, w, h, &px, &sink);
    if (r == WP_OK)
      for (size_t i = 0; i < (size_t)w * h; i++) a[i] = px[i] >> 8;
    WP_FREE(px);
  } else r = WP_BAD;
  if (r == WP_OK && filter)
    for (int y = 0; y < h; y++) {
      uint8_t *row = a + (size_t)y * w;
      for (int x = 0; x < w; x++) {
        int p;
        if (!y) p = x ? row[x - 1] : 0;
        else if (!x) p = row[-w];
        else if (filter == 1) p = row[x - 1];
        else if (filter == 2) p = row[x - w];
        else p = wpByte(row[x - 1] + row[x - w] - row[x - w - 1]);
        row[x] += p;
      }
    }
  if (r != WP_OK) { WP_FREE(a); a = nullptr; }
  *out = a;
  return r;
}

// ====================================================================== VP8
struct WvBool {
  const uint8_t *p, *end;
  uint32_t value, range;
  int bits;                          // unread bits held below the top byte
  void init(const uint8_t *d, size_t n) {
    p = d; end = d + n; value = 0; bits = -8; range = 255;
    load();
  }
  void load() {
    while (bits < 16) { value = (value << 8) | (p < end ? *p++ : 0); bits += 8; }
  }
  int get(int prob) {
    const uint32_t split = 1 + (((range - 1) * prob) >> 8);
    int r = 0;
    if ((value >> bits) >= split) {
      r = 1;
      range -= split;
      value -= split << bits;
    } else {
      range = split;
    }
    while (range < 128) { range <<= 1; bits--; }
    if (bits < 0) load();
    return r;
  }
  uint32_t lit(int n) {
    uint32_t v = 0;
    while (n--) v = (v << 1) | get(128);
    return v;
  }
  int sig(int n) {                   // value, then sign
    const int v = lit(n);
    return get(128) ? -v : v;
  }
  int opt(int n) { return get(128) ? sig(n) : 0; }
};

struct WvMb {
  uint8_t i4, ymode, uvmode, seg, skip;
  uint8_t bmode[16];
};
struct WvNz { uint16_t y; uint8_t u, v, y2; };     // one flag bit per 4x4 block
struct WvFilter { uint8_t level, ilevel, hev, inner; };

struct WvDec {
  WvBool br, part[8];
  int w, h, mbw, mbh, nparts;
  int segEnabled, segMap, segAbs, segQ[4], segLf[4];
  int simple, level, sharp, useDelta, refDelta[4], modeDelta[4];
  uint8_t segProb[3];
  int useSkip, skipProb;
  int16_t q[4][6];                   // per segment: y dc/ac, y2 dc/ac, uv dc/ac
  uint8_t prob[4][8][3][11];
  int16_t coef[25 * 16];             // 16 Y, 4 U, 4 V, 1 Y2
  uint8_t work[32 * 26];             // one macroblock with its left and top edge
  // Per column.
  uint8_t *topModes;                 // 4 per macroblock
  WvNz *topNz;
  uint8_t *topY, *topU, *topV;       // unfiltered bottom rows of the row above
  WvFilter *filt;
  // The picture rows kept: CY / CC carried rows above the macroblock row.
  uint8_t *y, *u, *v;
  int ys, uvs;
};
#define WV_CY 8
#define WV_CC 8
#define WV_S  32                     // stride of `work`

static void wvModes(WvDec &d, WvMb &m, uint8_t *top, uint8_t *left) {
  WvBool &b = d.br;
  m.seg = 0;
  if (d.segMap) m.seg = !b.get(d.segProb[0]) ? b.get(d.segProb[1]) : 2 + b.get(d.segProb[2]);
  m.skip = d.useSkip ? b.get(d.skipProb) : 0;
  m.i4 = !b.get(145);
  if (!m.i4) {
    m.ymode = b.get(156) ? (b.get(128) ? 1 : 3) : (b.get(163) ? 2 : 0);    // DC TM V H
    memset(top, m.ymode, 4);
    memset(left, m.ymode, 4);
  } else {
    for (int y = 0; y < 4; y++) {
      for (int x = 0; x < 4; x++) {
        const uint8_t *p = WP_BMODE + (top[x] * 10 + left[y]) * 9;
        const int mode = !b.get(p[0]) ? 0 : !b.get(p[1]) ? 1 : !b.get(p[2]) ? 2
            : !b.get(p[3]) ? (!b.get(p[4]) ? 3 : !b.get(p[5]) ? 4 : 5)
            : !b.get(p[6]) ? 6 : !b.get(p[7]) ? 7 : !b.get(p[8]) ? 8 : 9;
        m.bmode[y * 4 + x] = top[x] = left[y] = mode;
      }
    }
  }
  m.uvmode = !b.get(142) ? 0 : !b.get(114) ? 2 : b.get(183) ? 1 : 3;
}

// Reads one 4x4 block from position n. Returns one past the last position read.
static int wvCoeffs(WvBool &b, const uint8_t (*prob)[3][11], int ctx, int n, const int16_t *dq, int16_t *out) {
  static const uint8_t band[17] = {0, 1, 2, 3, 6, 4, 5, 6, 6, 6, 6, 6, 6, 6, 6, 7, 0};
  static const uint8_t zig[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
  static const uint8_t cat3[] = {173, 148, 140, 0}, cat4[] = {176, 155, 140, 135, 0},
      cat5[] = {180, 157, 141, 134, 130, 0}, cat6[] = {254, 254, 243, 230, 196, 177, 153, 140, 133, 130, 129, 0};
  static const uint8_t *const cats[4] = {cat3, cat4, cat5, cat6};
  const uint8_t *p = prob[band[n]][ctx];
  for (; n < 16; n++) {
    if (!b.get(p[0])) return n;
    while (!b.get(p[1])) {
      p = prob[band[++n]][0];
      if (n == 16) return 16;
    }
    const uint8_t (*next)[11] = prob[band[n + 1]];
    int v;
    if (!b.get(p[2])) {
      v = 1;
      p = next[1];
    } else {
      if (!b.get(p[3])) {
        v = !b.get(p[4]) ? 2 : 3 + b.get(p[5]);
      } else if (!b.get(p[6])) {
        if (!b.get(p[7])) v = 5 + b.get(159);
        else { v = 7 + 2 * b.get(165); v += b.get(145); }
      } else {
        const int b1 = b.get(p[8]), cat = 2 * b1 + b.get(p[9 + b1]);
        v = 0;
        for (const uint8_t *t = cats[cat]; *t; t++) v += v + b.get(*t);
        v += 3 + (8 << cat);
      }
      p = next[2];
    }
    if (b.get(128)) v = -v;
    out[zig[n]] = v * dq[n > 0];
  }
  return 16;
}

static void wvWht(const int16_t *in, int16_t *out) {
  int t[16];
  for (int i = 0; i < 4; i++) {
    const int a0 = in[i] + in[12 + i], a1 = in[4 + i] + in[8 + i];
    const int a2 = in[4 + i] - in[8 + i], a3 = in[i] - in[12 + i];
    t[i] = a0 + a1; t[8 + i] = a0 - a1; t[4 + i] = a3 + a2; t[12 + i] = a3 - a2;
  }
  for (int i = 0; i < 4; i++, out += 64) {
    const int dc = t[i * 4] + 3;
    const int a0 = dc + t[i * 4 + 3], a1 = t[i * 4 + 1] + t[i * 4 + 2];
    const int a2 = t[i * 4 + 1] - t[i * 4 + 2], a3 = dc - t[i * 4 + 3];
    out[0] = (a0 + a1) >> 3; out[16] = (a3 + a2) >> 3; out[32] = (a0 - a1) >> 3; out[48] = (a3 - a2) >> 3;
  }
}

static void wvIdct(const int16_t *in, uint8_t *dst) {
  int t[16];
  auto m1 = [](int a) { return (int)(((int64_t)a * 20091) >> 16) + a; };   // 64-bit: damaged files
  auto m2 = [](int a) { return (int)(((int64_t)a * 35468) >> 16); };
  for (int i = 0; i < 4; i++) {
    const int a = in[i] + in[8 + i], b = in[i] - in[8 + i];
    const int c = m2(in[4 + i]) - m1(in[12 + i]), d = m1(in[4 + i]) + m2(in[12 + i]);
    t[i * 4] = a + d; t[i * 4 + 1] = b + c; t[i * 4 + 2] = b - c; t[i * 4 + 3] = a - d;
  }
  for (int i = 0; i < 4; i++, dst += WV_S) {
    const int dc = t[i] + 4;
    const int a = dc + t[8 + i], b = dc - t[8 + i];
    const int c = m2(t[4 + i]) - m1(t[12 + i]), d = m1(t[4 + i]) + m2(t[12 + i]);
    dst[0] = wpByte(dst[0] + ((a + d) >> 3));
    dst[1] = wpByte(dst[1] + ((b + c) >> 3));
    dst[2] = wpByte(dst[2] + ((b - c) >> 3));
    dst[3] = wpByte(dst[3] + ((a - d) >> 3));
  }
}

// 16x16 and 8x8 prediction. Modes: 0 DC, 1 TM, 2 V, 3 H. p[-1] and p[-WV_S]
// hold the edges.
static void wvPredBig(uint8_t *p, int size, int mode, bool hasTop, bool hasLeft) {
  const uint8_t *top = p - WV_S;
  if (mode == 0) {
    int sum = 0, n = 0;
    for (int i = 0; i < size; i++) {
      if (hasTop) sum += top[i];
      if (hasLeft) sum += p[i * WV_S - 1];
    }
    n = (hasTop + hasLeft) * size;
    const int dc = n ? (sum + n / 2) / n : 128;
    for (int y = 0; y < size; y++) memset(p + y * WV_S, dc, size);
    return;
  }
  for (int y = 0; y < size; y++) {
    uint8_t *r = p + y * WV_S;
    if (mode == 2) memcpy(r, top, size);
    else if (mode == 3) memset(r, r[-1], size);
    else
      for (int x = 0; x < size; x++) r[x] = wpByte(r[-1] + top[x] - top[-1]);
  }
}

// 4x4 prediction. Edge: X top-left, A..H above, I..L left.
static void wvPred4(uint8_t *p, int mode) {
  const uint8_t *t = p - WV_S;
  const int X = t[-1], A = t[0], B = t[1], C = t[2], D = t[3], E = t[4], F = t[5], G = t[6], H = t[7];
  const int I = p[-1], J = p[WV_S - 1], K = p[2 * WV_S - 1], L = p[3 * WV_S - 1];
#define AV3(a, b, c) ((uint8_t)(((a) + 2 * (b) + (c) + 2) >> 2))
#define AV2(a, b)    ((uint8_t)(((a) + (b) + 1) >> 1))
#define P(x, y)      p[(x) + (y) * WV_S]
  switch (mode) {
    case 0: {
      const int dc = (A + B + C + D + I + J + K + L + 4) >> 3;
      for (int y = 0; y < 4; y++) memset(p + y * WV_S, dc, 4);
      break;
    }
    case 1:
      for (int y = 0; y < 4; y++)
        for (int x = 0; x < 4; x++) P(x, y) = wpByte(P(-1, y) + t[x] - X);
      break;
    case 2:
      for (int y = 0; y < 4; y++) {
        P(0, y) = AV3(X, A, B); P(1, y) = AV3(A, B, C); P(2, y) = AV3(B, C, D); P(3, y) = AV3(C, D, E);
      }
      break;
    case 3:
      memset(p, AV3(X, I, J), 4); memset(p + WV_S, AV3(I, J, K), 4);
      memset(p + 2 * WV_S, AV3(J, K, L), 4); memset(p + 3 * WV_S, AV3(K, L, L), 4);
      break;
    case 4:                          // down-right
      P(0, 3) = AV3(J, K, L);
      P(1, 3) = P(0, 2) = AV3(I, J, K);
      P(2, 3) = P(1, 2) = P(0, 1) = AV3(X, I, J);
      P(3, 3) = P(2, 2) = P(1, 1) = P(0, 0) = AV3(A, X, I);
      P(3, 2) = P(2, 1) = P(1, 0) = AV3(B, A, X);
      P(3, 1) = P(2, 0) = AV3(C, B, A);
      P(3, 0) = AV3(D, C, B);
      break;
    case 5:                          // vertical-right
      P(0, 0) = P(1, 2) = AV2(X, A); P(1, 0) = P(2, 2) = AV2(A, B);
      P(2, 0) = P(3, 2) = AV2(B, C); P(3, 0) = AV2(C, D);
      P(0, 3) = AV3(K, J, I); P(0, 2) = AV3(J, I, X);
      P(0, 1) = P(1, 3) = AV3(I, X, A); P(1, 1) = P(2, 3) = AV3(X, A, B);
      P(2, 1) = P(3, 3) = AV3(A, B, C); P(3, 1) = AV3(B, C, D);
      break;
    case 6:                          // down-left
      P(0, 0) = AV3(A, B, C);
      P(1, 0) = P(0, 1) = AV3(B, C, D);
      P(2, 0) = P(1, 1) = P(0, 2) = AV3(C, D, E);
      P(3, 0) = P(2, 1) = P(1, 2) = P(0, 3) = AV3(D, E, F);
      P(3, 1) = P(2, 2) = P(1, 3) = AV3(E, F, G);
      P(3, 2) = P(2, 3) = AV3(F, G, H);
      P(3, 3) = AV3(G, H, H);
      break;
    case 7:                          // vertical-left
      P(0, 0) = AV2(A, B);
      P(1, 0) = P(0, 2) = AV2(B, C); P(2, 0) = P(1, 2) = AV2(C, D); P(3, 0) = P(2, 2) = AV2(D, E);
      P(0, 1) = AV3(A, B, C);
      P(1, 1) = P(0, 3) = AV3(B, C, D); P(2, 1) = P(1, 3) = AV3(C, D, E); P(3, 1) = P(2, 3) = AV3(D, E, F);
      P(3, 2) = AV3(E, F, G); P(3, 3) = AV3(F, G, H);
      break;
    case 8:                          // horizontal-down
      P(0, 0) = P(2, 1) = AV2(I, X); P(0, 1) = P(2, 2) = AV2(J, I);
      P(0, 2) = P(2, 3) = AV2(K, J); P(0, 3) = AV2(L, K);
      P(3, 0) = AV3(A, B, C); P(2, 0) = AV3(X, A, B);
      P(1, 0) = P(3, 1) = AV3(I, X, A); P(1, 1) = P(3, 2) = AV3(J, I, X);
      P(1, 2) = P(3, 3) = AV3(K, J, I); P(1, 3) = AV3(L, K, J);
      break;
    default:                         // horizontal-up
      P(0, 0) = AV2(I, J);
      P(2, 0) = P(0, 1) = AV2(J, K); P(2, 1) = P(0, 2) = AV2(K, L);
      P(1, 0) = AV3(I, J, K); P(3, 0) = P(1, 1) = AV3(J, K, L); P(3, 1) = P(1, 2) = AV3(K, L, L);
      P(3, 2) = P(2, 2) = P(0, 3) = P(1, 3) = P(2, 3) = P(3, 3) = L;
      break;
  }
#undef AV3
#undef AV2
#undef P
}

// ------------------------------------------------------------- loop filter
static inline int wvAbs(int v) { return v < 0 ? -v : v; }
static inline int wvS1(int v) { return v < -128 ? -128 : v > 127 ? 127 : v; }
static inline int wvS2(int v) { return v < -16 ? -16 : v > 15 ? 15 : v; }

// Filters `n` positions along an edge. `across` steps over it, `along` follows
// it. kind: 0 simple, 1 macroblock edge, 2 inner edge.
static void wvEdge(uint8_t *p, int across, int along, int n, int limit, int ilevel, int hev, int kind) {
  const int t = 2 * limit + 1;
  for (; n--; p += along) {
    const int p1 = p[-2 * across], p0 = p[-across], q0 = p[0], q1 = p[across];
    if (4 * wvAbs(p0 - q0) + wvAbs(p1 - q1) > t) continue;
    int p2 = 0, q2 = 0;
    bool two = kind == 0;            // adjust only the two pixels at the edge
    if (kind) {
      p2 = p[-3 * across];
      q2 = p[2 * across];
      const int p3 = p[-4 * across], q3 = p[3 * across];
      if (wvAbs(p3 - p2) > ilevel || wvAbs(p2 - p1) > ilevel || wvAbs(p1 - p0) > ilevel ||
          wvAbs(q3 - q2) > ilevel || wvAbs(q2 - q1) > ilevel || wvAbs(q1 - q0) > ilevel)
        continue;
      two = wvAbs(p1 - p0) > hev || wvAbs(q1 - q0) > hev;
    }
    if (two) {
      const int a = 3 * (q0 - p0) + wvS1(p1 - q1);
      p[-across] = wpByte(p0 + wvS2((a + 3) >> 3));
      p[0] = wpByte(q0 - wvS2((a + 4) >> 3));
    } else if (kind == 2) {
      const int a = 3 * (q0 - p0), a1 = wvS2((a + 4) >> 3), a2 = wvS2((a + 3) >> 3), a3 = (a1 + 1) >> 1;
      p[-2 * across] = wpByte(p1 + a3);
      p[-across] = wpByte(p0 + a2);
      p[0] = wpByte(q0 - a1);
      p[across] = wpByte(q1 - a3);
    } else {
      const int a = wvS1(3 * (q0 - p0) + wvS1(p1 - q1));
      const int a1 = (27 * a + 63) >> 7, a2 = (18 * a + 63) >> 7, a3 = (9 * a + 63) >> 7;
      p[-3 * across] = wpByte(p2 + a3);
      p[-2 * across] = wpByte(p1 + a2);
      p[-across] = wpByte(p0 + a1);
      p[0] = wpByte(q0 - a1);
      p[across] = wpByte(q1 - a2);
      p[2 * across] = wpByte(q2 - a3);
    }
  }
}

static void wvFilterMb(WvDec &d, int mx, int my) {
  const WvFilter &f = d.filt[mx];
  if (!f.level) return;
  const int s = d.ys, us = d.uvs, lim = 2 * f.level + f.ilevel;
  uint8_t *y = d.y + WV_CY * s + mx * 16;
  uint8_t *u = d.u + WV_CC * us + mx * 8, *v = d.v + WV_CC * us + mx * 8;
  const int il = f.ilevel, h = f.hev, mb = d.simple ? 0 : 1, in = d.simple ? 0 : 2;
  if (mx) {
    wvEdge(y, 1, s, 16, lim + 4, il, h, mb);
    if (!d.simple) { wvEdge(u, 1, us, 8, lim + 4, il, h, mb); wvEdge(v, 1, us, 8, lim + 4, il, h, mb); }
  }
  if (f.inner) {
    for (int k = 4; k < 16; k += 4) wvEdge(y + k, 1, s, 16, lim, il, h, in);
    if (!d.simple) { wvEdge(u + 4, 1, us, 8, lim, il, h, in); wvEdge(v + 4, 1, us, 8, lim, il, h, in); }
  }
  if (my) {
    wvEdge(y, s, 1, 16, lim + 4, il, h, mb);
    if (!d.simple) { wvEdge(u, us, 1, 8, lim + 4, il, h, mb); wvEdge(v, us, 1, 8, lim + 4, il, h, mb); }
  }
  if (f.inner) {
    for (int k = 4; k < 16; k += 4) wvEdge(y + k * s, s, 1, 16, lim, il, h, in);
    if (!d.simple) { wvEdge(u + 4 * us, us, 1, 8, lim, il, h, in); wvEdge(v + 4 * us, us, 1, 8, lim, il, h, in); }
  }
}

// Residuals, prediction and reconstruction of one macroblock into the planes.
static void wvMacroblock(WvDec &d, int mx, int my, const WvMb &m, WvBool &tok, WvNz &left) {
  WvNz &top = d.topNz[mx];
  memset(d.coef, 0, sizeof(d.coef));
  bool nonzero = false;
  if (!m.skip) {
    const int16_t *q = d.q[m.seg];
    int first = 0, type = 3;
    if (!m.i4) {
      int16_t dc[16] = {};
      const int n = wvCoeffs(tok, d.prob[1], top.y2 + left.y2, 0, q + 2, dc);
      top.y2 = left.y2 = n > 0;
      wvWht(dc, d.coef);
      first = 1;
      type = 0;
    }
    for (int y = 0; y < 4; y++)
      for (int x = 0; x < 4; x++) {
        int16_t *c = d.coef + (y * 4 + x) * 16;
        const int ctx = ((top.y >> x) & 1) + ((left.y >> y) & 1);
        const int n = wvCoeffs(tok, d.prob[type], ctx, first, q, c);
        const int has = n > first;
        top.y = (top.y & ~(1 << x)) | (has << x);
        left.y = (left.y & ~(1 << y)) | (has << y);
        if (n > 1 || c[0]) nonzero = true;
      }
    for (int ch = 0; ch < 2; ch++) {
      uint8_t &tn = ch ? top.v : top.u, &ln = ch ? left.v : left.u;
      for (int y = 0; y < 2; y++)
        for (int x = 0; x < 2; x++) {
          int16_t *c = d.coef + (16 + ch * 4 + y * 2 + x) * 16;
          const int n = wvCoeffs(tok, d.prob[2], ((tn >> x) & 1) + ((ln >> y) & 1), 0, q + 4, c);
          const int has = n > 0;
          tn = (tn & ~(1 << x)) | (has << x);
          ln = (ln & ~(1 << y)) | (has << y);
          if (n > 1 || c[0]) nonzero = true;
        }
    }
  } else {
    top.y = left.y = 0;
    top.u = top.v = left.u = left.v = 0;
    if (!m.i4) top.y2 = left.y2 = 0;
  }
  WvFilter &f = d.filt[mx];
  {
    int base = d.level;
    if (d.segEnabled) base = d.segAbs ? d.segLf[m.seg] : d.level + d.segLf[m.seg];
    if (d.useDelta) base += d.refDelta[0] + (m.i4 ? d.modeDelta[0] : 0);
    const int level = wpClip(base, 63);
    int il = level;
    if (d.sharp) {
      il >>= d.sharp > 4 ? 2 : 1;
      if (il > 9 - d.sharp) il = 9 - d.sharp;
    }
    f.level = level;
    f.ilevel = il < 1 ? 1 : il;
    f.hev = level >= 40 ? 2 : level >= 15 ? 1 : 0;
    f.inner = m.i4 || nonzero;
  }

  // Luma.
  uint8_t *w = d.work + WV_S + 8;
  const bool hasTop = my > 0, hasLeft = mx > 0;
  for (int plane = 0; plane < 3; plane++) {
    const int size = plane ? 8 : 16, stride = plane ? d.uvs : d.ys, carry = plane ? WV_CC : WV_CY;
    uint8_t *img = (plane == 0 ? d.y : plane == 1 ? d.u : d.v) + (size_t)carry * stride + mx * size;
    uint8_t *edge = (plane == 0 ? d.topY : plane == 1 ? d.topU : d.topV) + mx * size;
    // `edge` still holds the row above; img[-1] is the left MB, already filtered
    // on its own edges, so the left column is kept separately.
    static_assert(WV_S >= 8 + 16 + 4, "work stride");
    uint8_t *lc = d.work + WV_S * 18 + plane * 17;   // [0] top-left, [1..] left
    w[-WV_S - 1] = !hasTop ? 127 : !hasLeft ? 129 : lc[0];
    for (int i = 0; i < size; i++) w[i * WV_S - 1] = hasLeft ? lc[1 + i] : 129;
    if (hasTop) memcpy(w - WV_S, edge, size);
    else memset(w - WV_S, 127, size);

    if (plane == 0 && m.i4) {
      // The four pixels above-right serve every sub-block of the right column.
      uint8_t tr[4];
      if (!hasTop) memset(tr, 127, 4);
      else if (mx + 1 < d.mbw) memcpy(tr, edge + 16, 4);
      else memset(tr, edge[15], 4);
      for (int r = 0; r < 4; r++) memcpy(w + (r * 4 - 1) * WV_S + 16, tr, 4);
      for (int n = 0; n < 16; n++) {
        uint8_t *s = w + (n / 4) * 4 * WV_S + (n % 4) * 4;
        wvPred4(s, m.bmode[n]);
        wvIdct(d.coef + n * 16, s);
      }
    } else {
      wvPredBig(w, size, plane ? m.uvmode : m.ymode, hasTop, hasLeft);
      const int blocks = size / 4;
      const int16_t *c = d.coef + (plane ? 16 + (plane - 1) * 4 : 0) * 16;
      for (int n = 0; n < blocks * blocks; n++)
        wvIdct(c + n * 16, w + (n / blocks) * 4 * WV_S + (n % blocks) * 4);
    }
    lc[0] = edge[size - 1];          // top-left of the next macroblock
    for (int i = 0; i < size; i++) lc[1 + i] = w[i * WV_S + size - 1];
    for (int i = 0; i < size; i++) memcpy(img + (size_t)i * stride, w + i * WV_S, size);
  }
}

// The bottom rows before filtering, for the next macroblock row. Done once the
// whole row is reconstructed, so the above-right pixels stay available.
static void wvKeepEdges(WvDec &d) {
  memcpy(d.topY, d.y + (size_t)(WV_CY + 15) * d.ys, d.ys);
  memcpy(d.topU, d.u + (size_t)(WV_CC + 7) * d.uvs, d.uvs);
  memcpy(d.topV, d.v + (size_t)(WV_CC + 7) * d.uvs, d.uvs);
}

static void wvEmit(const WvDec &d, WpOut &o, int from, int to, int base, const uint8_t *alpha) {
  for (int row = from; row < to && row < d.h; row++) {
    const uint8_t *y = d.y + (size_t)(row - base * 16 + WV_CY) * d.ys;
    const size_t c = (size_t)((row >> 1) - base * 8 + WV_CC) * d.uvs;
    const uint8_t *u = d.u + c, *v = d.v + c;
    const uint8_t *a = alpha ? alpha + (size_t)row * d.w : nullptr;
    o.row(row, [=](int x, uint8_t *q) {
      const int Y = (y[x] * 19077) >> 8, U = u[x >> 1], V = v[x >> 1];
      auto clip = [](int k) { return (uint8_t)(k < 0 ? 0 : k > 16383 ? 255 : k >> 6); };
      q[0] = clip(Y + ((V * 26149) >> 8) - 14234);
      q[1] = clip(Y - ((U * 6419) >> 8) - ((V * 13320) >> 8) + 8708);
      q[2] = clip(Y + ((U * 33050) >> 8) - 17685);
      if (a) wpOverWhite(q, a[x]);
    });
  }
}

static bool wvHeader(WvDec &d, const uint8_t *data, size_t n) {
  if (n < 10 || (data[0] & 1) || memcmp(data + 3, "\x9d\x01\x2a", 3)) return false;
  const size_t first = wpLe24(data) >> 5;
  d.w = wpLe16(data + 6) & 0x3FFF;
  d.h = wpLe16(data + 8) & 0x3FFF;
  if (!d.w || !d.h || first > n - 10) return false;
  d.mbw = (d.w + 15) >> 4;
  d.mbh = (d.h + 15) >> 4;
  WvBool &b = d.br;
  b.init(data + 10, first);
  b.lit(2);                          // colour space, clamping
  memset(d.segProb, 255, 3);
  d.segEnabled = b.get(128);
  if (d.segEnabled) {
    d.segMap = b.get(128);
    const int update = b.get(128);
    if (update) {
      d.segAbs = b.get(128);
      for (int i = 0; i < 4; i++) d.segQ[i] = b.opt(7);
      for (int i = 0; i < 4; i++) d.segLf[i] = b.opt(6);
    }
    if (d.segMap)
      for (int i = 0; i < 3; i++) d.segProb[i] = b.get(128) ? b.lit(8) : 255;
  }
  d.simple = b.get(128);
  d.level = b.lit(6);
  d.sharp = b.lit(3);
  d.useDelta = b.get(128);
  if (d.useDelta && b.get(128)) {
    for (int i = 0; i < 4; i++) d.refDelta[i] = b.opt(6);
    for (int i = 0; i < 4; i++) d.modeDelta[i] = b.opt(6);
  }
  d.nparts = 1 << b.lit(2);
  const uint8_t *p = data + 10 + first, *end = data + n;
  if ((size_t)(end - p) < (size_t)(d.nparts - 1) * 3) return false;
  const uint8_t *s = p + (d.nparts - 1) * 3;
  for (int i = 0; i < d.nparts; i++) {
    size_t len = i + 1 < d.nparts ? wpLe24(p + i * 3) : (size_t)(end - s);
    if (len > (size_t)(end - s)) len = end - s;
    d.part[i].init(s, len);
    s += len;
  }
  const int base = b.lit(7), y1dc = b.opt(4), y2dc = b.opt(4), y2ac = b.opt(4), uvdc = b.opt(4), uvac = b.opt(4);
  for (int i = 0; i < 4; i++) {
    int q = base;
    if (d.segEnabled) q = d.segAbs ? d.segQ[i] : base + d.segQ[i];
    d.q[i][0] = WP_DCQ[wpClip(q + y1dc, 127)];
    d.q[i][1] = WP_ACQ[wpClip(q, 127)];
    d.q[i][2] = WP_DCQ[wpClip(q + y2dc, 127)] * 2;
    const int a2 = WP_ACQ[wpClip(q + y2ac, 127)] * 155 / 100;
    d.q[i][3] = a2 < 8 ? 8 : a2;
    d.q[i][4] = WP_DCQ[wpClip(q + uvdc, 117)];
    d.q[i][5] = WP_ACQ[wpClip(q + uvac, 127)];
  }
  b.get(128);                        // keep probabilities: one frame only
  memcpy(d.prob, WP_COEF, sizeof(d.prob));
  uint8_t *pr = &d.prob[0][0][0][0];
  for (int i = 0; i < 1056; i++)
    if (b.get(WP_UPDATE[i])) pr[i] = b.lit(8);
  d.useSkip = b.get(128);
  if (d.useSkip) d.skipProb = b.lit(8);
  return true;
}

// `planes` (host tests): full-size Y, U, V are copied there before conversion.
struct WpPlanes { uint8_t *y, *u, *v; };

static WpResult wvDecode(const uint8_t *data, size_t n, const uint8_t *alpha, WpOut &o,
                         const WpSink &sink, const WpPlanes *planes) {
  WvDec *d = (WvDec *)wpZero(sizeof(WvDec));
  if (!d) return WP_MEM;
  WpResult res = WP_BAD;
  WvMb *mbs = nullptr;
  uint8_t *mem = nullptr;
  do {
    if (!wvHeader(*d, data, n) || d->w != o.fw || d->h != o.fh) break;
    const int mbw = d->mbw;
    d->ys = mbw * 16;
    d->uvs = mbw * 8;
    const size_t yn = (size_t)d->ys * (WV_CY + 16), cn = (size_t)d->uvs * (WV_CC + 8);
    const size_t need = yn + 2 * cn + d->ys + 2 * d->uvs +
                        (size_t)mbw * (4 + sizeof(WvNz) + sizeof(WvFilter) + sizeof(WvMb));
    mem = (uint8_t *)wpZero(need + 64);
    if (!mem) { res = WP_MEM; break; }
    uint8_t *p = mem;
    d->topNz = (WvNz *)p;       p += (size_t)mbw * sizeof(WvNz);
    d->filt = (WvFilter *)p;    p += (size_t)mbw * sizeof(WvFilter);
    mbs = (WvMb *)p;            p += (size_t)mbw * sizeof(WvMb);
    d->topModes = p;            p += (size_t)mbw * 4;
    d->y = p;                   p += yn;
    d->u = p;                   p += cn;
    d->v = p;                   p += cn;
    d->topY = p;                p += d->ys;
    d->topU = p;                p += d->uvs;
    d->topV = p;
    if (!planes && !o.open(sink)) { res = WP_MEM; break; }
    res = WP_OK;
    int done = 0;                    // picture rows already handed on
    for (int my = 0; my < d->mbh; my++) {
      uint8_t leftModes[4] = {};
      for (int mx = 0; mx < mbw; mx++) wvModes(*d, mbs[mx], d->topModes + mx * 4, leftModes);
      WvNz left = {};
      for (int mx = 0; mx < mbw; mx++) wvMacroblock(*d, mx, my, mbs[mx], d->part[my & (d->nparts - 1)], left);
      wvKeepEdges(*d);
      for (int mx = 0; mx < mbw; mx++) wvFilterMb(*d, mx, my);
      // Rows the next macroblock row's filter cannot change any more.
      const int ready = my + 1 < d->mbh ? (my + 1) * 16 - 8 : d->h;
      if (planes) {
        const int cw = (d->w + 1) / 2;
        for (int r = done; r < ready && r < d->h; r++) {
          memcpy(planes->y + (size_t)r * d->w, d->y + (size_t)(r - my * 16 + WV_CY) * d->ys, d->w);
          if (!(r & 1)) {
            const size_t at = (size_t)((r >> 1) - my * 8 + WV_CC) * d->uvs;
            memcpy(planes->u + (size_t)(r >> 1) * cw, d->u + at, cw);
            memcpy(planes->v + (size_t)(r >> 1) * cw, d->v + at, cw);
          }
        }
      } else {
        wvEmit(*d, o, done, ready, my, alpha);
      }
      done = ready;
      memmove(d->y, d->y + (size_t)16 * d->ys, (size_t)WV_CY * d->ys);
      memmove(d->u, d->u + (size_t)8 * d->uvs, (size_t)WV_CC * d->uvs);
      memmove(d->v, d->v + (size_t)8 * d->uvs, (size_t)WV_CC * d->uvs);
      if (!sink.tick(sink.ctx)) { res = WP_CANCEL; break; }
    }
    if (res == WP_OK && !planes) o.close();
  } while (false);
  WP_FREE(mem);
  WP_FREE(d);
  return res;
}

// ================================================================ container
static WpResult webpDecode(const uint8_t *d, size_t n, const WpSink &sink, const WpPlanes *planes = nullptr) {
  if (n < 20 || memcmp(d, "RIFF", 4) || memcmp(d + 8, "WEBP", 4)) return WP_BAD;
  const uint8_t *img = nullptr, *alph = nullptr;
  size_t imgLen = 0, alphLen = 0;
  bool lossless = false;
  int cw = 0, ch = 0, fx = 0, fy = 0;
  size_t at = 12, end = n;
  while (!img && at + 8 <= end) {
    const uint8_t *c = d + at;
    size_t len = wpLe32(c + 4);
    if (len > end - at - 8) len = end - at - 8;       // cut short: try anyway
    const uint8_t *body = c + 8;
    if (!memcmp(c, "VP8X", 4) && len >= 10) {
      cw = wpLe24(body + 4) + 1;
      ch = wpLe24(body + 7) + 1;
    } else if (!memcmp(c, "ANMF", 4) && len >= 16) {   // first frame: look inside
      fx = wpLe24(body) * 2;
      fy = wpLe24(body + 3) * 2;
      end = at + 8 + len;
      at += 8 + 16;
      continue;
    } else if (!memcmp(c, "ALPH", 4)) {
      alph = body;
      alphLen = len;
    } else if (!memcmp(c, "VP8 ", 4) || !memcmp(c, "VP8L", 4)) {
      img = body;
      imgLen = len;
      lossless = c[3] == 'L';
    }
    at += 8 + len + (len & 1);
  }
  if (!img) return WP_BAD;
  WpOut o = {};
  if (!lossless) {
    if (imgLen < 10) return WP_BAD;
    o.fw = wpLe16(img + 6) & 0x3FFF;
    o.fh = wpLe16(img + 8) & 0x3FFF;
  } else {
    if (imgLen < 5) return WP_BAD;
    const uint32_t v = wpLe32(img + 1);
    o.fw = (v & 0x3FFF) + 1;
    o.fh = ((v >> 14) & 0x3FFF) + 1;
  }
  if (!o.fw || !o.fh) return WP_BAD;
  o.cw = cw ? cw : o.fw;
  o.ch = ch ? ch : o.fh;
  o.fx = fx;
  o.fy = fy;
  if (o.cw > 16384 || o.ch > 16384 || fx + o.fw > o.cw || fy + o.fh > o.ch) return WP_BAD;
  uint8_t *alpha = nullptr;
  WpResult r = WP_OK;
  if (!lossless && alph && !planes) r = wpAlpha(alph, alphLen, o.fw, o.fh, &alpha, sink);
  if (r == WP_OK) r = lossless ? wlDecode(img, imgLen, o, sink) : wvDecode(img, imgLen, alpha, o, sink, planes);
  WP_FREE(alpha);
  WP_FREE(o.line);
  return r;
}
