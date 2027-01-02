// Tools: scene previews, photo editor, calculator, Mines, DOCX/XLSX/PDF text
// and the drive-format dialog.
//   #include "Tools.h"                      plain logic (also builds on a PC)
//   #define TOOLS_UI + #include "Tools.h"   screens; needs the sketch's helpers
#ifndef TOOLS_LOGIC_H
#define TOOLS_LOGIC_H
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>

// ------------------------------------------------------------------ buttons
struct Btn { int16_t x, y, w, h; const char *label; };

static inline int btnAt(const Btn *b, int n, int x, int y) {
  for (int i = 0; i < n; i++)
    if (x >= b[i].x && x < b[i].x + b[i].w && y >= b[i].y && y < b[i].y + b[i].h) return i;
  return -1;
}

// The nearest button in direction (dx, dy); `cur` when there is none.
static inline int btnNav(const Btn *b, int n, int cur, int dx, int dy) {
  const int cx = b[cur].x + b[cur].w / 2, cy = b[cur].y + b[cur].h / 2;
  int best = cur, score = 1 << 30;
  for (int i = 0; i < n; i++) {
    const int ax = b[i].x + b[i].w / 2 - cx, ay = b[i].y + b[i].h / 2 - cy;
    const int along = ax * dx + ay * dy, across = abs(ax * dy) + abs(ay * dx);
    if (along <= 0) continue;
    const int s = along + 3 * across;
    if (s < score) { score = s; best = i; }
  }
  return best;
}

// Middle frame of each ninth of the video.
static inline uint32_t sceneFrame(int i, uint32_t total) {
  return (uint32_t)((uint64_t)total * (2 * i + 1) / 18);
}

// --------------------------------------------------------------- calculator
struct Calc {
  char text[24] = "0";
  double acc = 0;
  char op = 0;
  bool fresh = true, err = false, operand = false;

  void show(double v) {
    if (!isfinite(v)) { err = true; strcpy(text, "Error"); return; }
    snprintf(text, sizeof(text), "%.12g", v == 0 ? 0.0 : v);
    fresh = true;
  }
  double value() const { return strtod(text, nullptr); }
  void apply() {
    const double b = value();
    if (op == '+') show(acc + b);
    else if (op == '-') show(acc - b);
    else if (op == '*') show(acc * b);
    else if (op == '/') show(acc / b);
    op = 0;
  }
  // 0-9 . + - * / =  %  r (sqrt)  n (+/-)  c (clear)  b (backspace)
  void key(char k) {
    if (k == 'c') { *this = Calc(); return; }
    if (err) return;
    const size_t len = strlen(text);
    if ((k >= '0' && k <= '9') || k == '.') {
      if (fresh) { strcpy(text, k == '.' ? "0." : ""); fresh = false; if (k == '.') { operand = true; return; } }
      if (k == '.' && strchr(text, '.')) return;
      operand = true;
      if (!strcmp(text, "0") && k != '.') text[0] = 0;
      if (!strcmp(text, "-0") && k != '.') text[1] = 0;
      const size_t n = strlen(text);
      if (n < 15) { text[n] = k; text[n + 1] = 0; }
    } else if (k == '+' || k == '-' || k == '*' || k == '/') {
      if (op && operand) apply();
      if (err) return;
      acc = value();
      op = k;
      fresh = true;
      operand = false;
    } else if (k == '=') {
      if (op) apply();
      fresh = true;
      operand = false;
    } else if (k == '%') {           // 200 + 10 % -> 20;  200 * 10 % -> 0.1
      const double v = value() / 100;
      show(op == '+' || op == '-' ? acc * v : v);
      operand = true;
    } else if (k == 'r') {
      show(sqrt(value()));
      operand = true;
    } else if (k == 'n') {
      if (op && !operand) { strcpy(text, "-0"); fresh = false; operand = true; }
      else if (text[0] == '-') memmove(text, text + 1, len);
      else if (strcmp(text, "0")) { memmove(text + 1, text, len + 1); text[0] = '-'; }
    } else if (k == 'b' && !fresh) {
      if (len) text[len - 1] = 0;
      if (!text[0] || !strcmp(text, "-")) strcpy(text, "0");
    }
  }
};

// -------------------------------------------------------------------- mines
#define MINES_MAX (22 * 15)
enum { M_MINE = 1, M_OPEN = 2, M_FLAG = 4 };
struct Mines {
  int w = 9, h = 9, n = 10, opened = 0, flags = 0;
  bool placed = false, dead = false, won = false;
  uint8_t c[MINES_MAX] = {};

  void start(int cols, int rows, int mines) {
    *this = Mines();
    w = cols; h = rows; n = mines;
  }
  template <class F> void near(int i, F f) {
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        const int x = i % w + dx, y = i / w + dy;
        if ((dx || dy) && x >= 0 && x < w && y >= 0 && y < h) f(y * w + x);
      }
  }
  int around(int i, int bit) {
    int k = 0;
    near(i, [&](int j) { k += (c[j] & bit) != 0; });
    return k;
  }
  // The first cell and its neighbours never hold a mine.
  void place(int first, uint32_t (*rnd)()) {
    for (int left = n; left > 0;) {
      const int i = rnd() % (w * h);
      if ((c[i] & M_MINE) || (abs(i % w - first % w) <= 1 && abs(i / w - first / w) <= 1)) continue;
      c[i] |= M_MINE;
      left--;
    }
    placed = true;
  }
  void reveal(int first, uint32_t (*rnd)()) {
    if (dead || won || (c[first] & (M_OPEN | M_FLAG))) return;
    if (!placed) place(first, rnd);
    if (c[first] & M_MINE) { c[first] |= M_OPEN; dead = true; return; }
    std::vector<uint16_t> todo = {(uint16_t)first};
    while (!todo.empty()) {
      const int i = todo.back();
      todo.pop_back();
      if (c[i] & (M_OPEN | M_FLAG)) continue;
      c[i] |= M_OPEN;
      opened++;
      if (!around(i, M_MINE)) near(i, [&](int j) { if (!(c[j] & M_OPEN)) todo.push_back(j); });
    }
    won = opened == w * h - n;
  }
  void flag(int i) {
    if (dead || won || (c[i] & M_OPEN)) return;
    c[i] ^= M_FLAG;
    flags += c[i] & M_FLAG ? 1 : -1;
  }
  void chord(int i, uint32_t (*rnd)()) {
    if (!(c[i] & M_OPEN) || around(i, M_FLAG) != around(i, M_MINE)) return;
    near(i, [&](int j) { reveal(j, rnd); });
  }
};

// ------------------------------------------------------------------ drawing
struct Img { uint16_t *px; int w, h; };    // RGB565

static inline void imgDot(Img &m, int x, int y, int size, uint16_t col) {
  const int r = size / 2;
  for (int dy = -r; dy <= r; dy++)
    for (int dx = -r; dx <= r; dx++) {
      if (dx * dx + dy * dy > r * r + r) continue;
      const int px = x + dx, py = y + dy;
      if (px >= 0 && px < m.w && py >= 0 && py < m.h) m.px[py * m.w + px] = col;
    }
}
static inline void imgLine(Img &m, int x0, int y0, int x1, int y1, int size, uint16_t col) {
  const int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  for (int e = dx + dy;;) {
    imgDot(m, x0, y0, size, col);
    if (x0 == x1 && y0 == y1) return;
    const int e2 = 2 * e;
    if (e2 >= dy) { e += dy; x0 += sx; }
    if (e2 <= dx) { e += dx; y0 += sy; }
  }
}
static inline void imgRect(Img &m, int x0, int y0, int x1, int y1, int size, uint16_t col) {
  imgLine(m, x0, y0, x1, y0, size, col);
  imgLine(m, x1, y0, x1, y1, size, col);
  imgLine(m, x1, y1, x0, y1, size, col);
  imgLine(m, x0, y1, x0, y0, size, col);
}
static inline void imgFill(Img &m, int x, int y, uint16_t col) {
  if (x < 0 || y < 0 || x >= m.w || y >= m.h) return;
  const uint16_t old = m.px[y * m.w + x];
  if (old == col) return;
  std::vector<uint32_t> todo = {(uint32_t)(y * m.w + x)};
  while (!todo.empty()) {
    const uint32_t at = todo.back();
    todo.pop_back();
    if (m.px[at] != old) continue;
    const int row = at / m.w;
    int a = at % m.w, b = a;
    uint16_t *p = m.px + row * m.w;
    while (a > 0 && p[a - 1] == old) a--;
    while (b < m.w - 1 && p[b + 1] == old) b++;
    for (int i = a; i <= b; i++) p[i] = col;
    for (int dy = -1; dy <= 1; dy += 2) {
      if (row + dy < 0 || row + dy >= m.h) continue;
      const uint16_t *q = p + dy * m.w;
      for (int i = a; i <= b; i++)       // one seed per run
        if (q[i] == old && (i == a || q[i - 1] != old)) todo.push_back((row + dy) * m.w + i);
    }
  }
}
static inline void imgFlip(Img &m) {
  for (int y = 0; y < m.h; y++) std::reverse(m.px + y * m.w, m.px + (y + 1) * m.w);
}
// Clockwise quarter turn from src into dst (same pixel count).
static inline void imgRotate(const Img &src, Img &dst) {
  dst.w = src.h;
  dst.h = src.w;
  for (int y = 0; y < src.h; y++)
    for (int x = 0; x < src.w; x++) dst.px[x * dst.w + (src.h - 1 - y)] = src.px[y * src.w + x];
}
static inline void rgbOf(uint16_t c, int &r, int &g, int &b) {
  r = (c >> 11) * 255 / 31; g = ((c >> 5) & 63) * 255 / 63; b = (c & 31) * 255 / 31;
}
// v' = (v - 128) * gain / 100 + 128 + add
static inline void imgTone(Img &m, int add, int gain) {
  for (int i = 0; i < m.w * m.h; i++) {
    int v[3];
    rgbOf(m.px[i], v[0], v[1], v[2]);
    for (int &k : v) k = std::max(0, std::min(255, (k - 128) * gain / 100 + 128 + add));
    m.px[i] = (uint16_t)((((v[0] * 31 + 127) / 255) << 11) | (((v[1] * 63 + 127) / 255) << 5) |
                         ((v[2] * 31 + 127) / 255));
  }
}
static inline size_t bmpSize(const Img &m) { return 54 + (size_t)((m.w * 3 + 3) & ~3) * m.h; }
static inline void bmpWrite(const Img &m, uint8_t *out) {    // 24-bit, bottom-up
  const size_t row = (m.w * 3 + 3) & ~3, total = bmpSize(m);
  memset(out, 0, total);
  auto le = [&](int at, uint32_t v) { for (int i = 0; i < 4; i++) out[at + i] = v >> (8 * i); };
  out[0] = 'B'; out[1] = 'M';
  le(2, total); le(10, 54); le(14, 40); le(18, m.w); le(22, m.h);
  out[26] = 1; out[28] = 24;
  le(34, total - 54);
  for (int y = 0; y < m.h; y++) {
    uint8_t *p = out + 54 + row * (m.h - 1 - y);
    for (int x = 0; x < m.w; x++) {
      int r, g, b;
      rgbOf(m.px[y * m.w + x], r, g, b);
      *p++ = b; *p++ = g; *p++ = r;
    }
  }
}

// ---------------------------------------------------------------- documents
#define DOC_HEAD '\x01'              // same byte as HTML_HEADING
#define DOC_TEXT_MAX (1536 * 1024)   // extracted text kept in PSRAM
#define PDF_FILE_MAX (3 * 1024 * 1024)
struct Sink {
  char *p; size_t n, cap; bool cut;
  void put(char c) { if (n < cap) p[n++] = c; else cut = true; }
  void add(const char *s) { while (*s) put(*s++); }
  void line() { if (n && p[n - 1] != '\n') put('\n'); }
  void code(uint32_t c) {            // as UTF-8
    if (c < 0x80) { if (c >= 32 || c == '\t' || c == '\n') put(c); return; }
    if (c > 0x10FFFF) return;
    const int more = c < 0x800 ? 1 : c < 0x10000 ? 2 : 3;
    put((char)((0xFF00 >> (more + 1)) | (c >> (6 * more))));
    for (int i = more - 1; i >= 0; i--) put((char)(0x80 | ((c >> (6 * i)) & 63)));
  }
};

struct XTag { std::string name, attr; bool close, empty; };

// Next element of a 0-terminated XML text; `p` is left just after its '>'.
static inline bool xTag(const char *&p, XTag &t) {
  for (;;) {
    p = strchr(p, '<');
    if (!p) return false;
    const char *q = strchr(p, '>');
    if (!q) return false;
    const char *s = p + 1;
    p = q + 1;
    if (*s == '?' || *s == '!') continue;
    t.close = *s == '/';
    if (t.close) s++;
    t.empty = q[-1] == '/';
    const char *e = s;
    while (e < q && *e != '/' && (uint8_t)*e > ' ') { if (*e == ':') s = e + 1; e++; }
    t.name.assign(s, e - s);
    t.attr.assign(e, q - e);
    return true;
  }
}
static inline std::string xVal(const XTag &t, const char *key) {
  const std::string k = std::string(key) + "=\"";
  for (size_t at = t.attr.find(k); at != std::string::npos; at = t.attr.find(k, at + 1)) {
    if (at && (uint8_t)t.attr[at - 1] > ' ' && t.attr[at - 1] != ':') continue;
    const size_t from = at + k.size(), to = t.attr.find('"', from);
    return to == std::string::npos ? "" : t.attr.substr(from, to - from);
  }
  return "";
}
// Character data from p up to the next '<', entities decoded.
static inline void xText(const char *p, Sink &out) {
  while (*p && *p != '<') {
    if (*p != '&') { if (*p != '\r') out.put(*p); p++; continue; }
    const char *e = strchr(p, ';');
    if (!e || e - p > 10) { out.put(*p++); continue; }
    const std::string n(p + 1, e);
    if (n == "amp") out.put('&');
    else if (n == "lt") out.put('<');
    else if (n == "gt") out.put('>');
    else if (n == "quot") out.put('"');
    else if (n == "apos") out.put('\'');
    else if (n[0] == '#') out.code(strtoul(n.c_str() + (n[1] == 'x' ? 2 : 1), nullptr, n[1] == 'x' ? 16 : 10));
    p = e + 1;
  }
}

// word/document.xml: paragraphs, headings and table rows.
static inline void docxText(const char *xml, Sink &out) {
  XTag t;
  int cell = 0;
  for (const char *p = xml; !out.cut && xTag(p, t);) {
    const std::string &n = t.name;
    if (n == "t" && !t.close && !t.empty) xText(p, out);
    else if (n == "pStyle") {
      const std::string v = xVal(t, "val");
      if ((!v.compare(0, 7, "Heading") || !v.compare(0, 7, "heading") || v == "Title") &&
          (!out.n || out.p[out.n - 1] == '\n'))
        out.put(DOC_HEAD);
    } else if (n == "tab" && t.attr.find("val=") == std::string::npos) out.put('\t');
    else if (n == "br" || n == "cr") out.put('\n');
    else if (n == "tc" && !t.empty) { cell += t.close ? -1 : 1; if (t.close) out.add(out.n && out.p[out.n - 1] == ' ' ? "| " : " | "); }
    else if (n == "tr" && t.close) out.line();
    else if (n == "p" && (t.close || t.empty)) out.put(cell > 0 ? ' ' : '\n');
  }
}

// xl/sharedStrings.xml, kept as 0-terminated strings in one bounded pool.
#define XLSX_STRINGS 100000
struct Shared { Sink pool; std::vector<uint32_t> at; };
static inline void xlsxShared(const char *xml, Shared &sh) {
  XTag t;
  uint32_t from = 0;
  bool phonetic = false;
  for (const char *p = xml; !sh.pool.cut && sh.at.size() < XLSX_STRINGS && xTag(p, t);) {
    if (t.name == "rPh") phonetic = !t.close && !t.empty;
    else if (t.name == "t" && !t.close && !t.empty && !phonetic) xText(p, sh.pool);
    else if (t.name == "si" && (t.close || t.empty)) {
      sh.pool.put(0);
      if (!sh.pool.cut) sh.at.push_back(from);
      from = sh.pool.n;
    }
  }
}

// One worksheet as "a | b | c" lines.
static inline void xlsxSheet(const char *xml, const Shared &shared, Sink &out) {
  XTag t;
  std::string type;
  int col = 0, want = 0;
  auto moveTo = [&]() { while (col < want && !out.cut) { out.add(" | "); col++; } };
  for (const char *p = xml; !out.cut && xTag(p, t);) {
    if (t.name == "row") {
      if (t.close) out.line();
      col = want = 0;
    } else if (t.name == "c" && !t.close) {
      const std::string r = xVal(t, "r");
      type = xVal(t, "t");
      int c = 0;
      for (size_t i = 0; i < r.size() && r[i] >= 'A' && r[i] <= 'Z' && i < 3; i++) c = c * 26 + r[i] - 'A' + 1;
      if (c) want = std::min(c - 1, 255);
      else want++;
    } else if (t.name == "v" && !t.close && !t.empty) {
      moveTo();
      if (type == "s") {
        const unsigned long i = strtoul(p, nullptr, 10);
        if (i < shared.at.size()) out.add(shared.pool.p + shared.at[i]);
      } else {
        xText(p, out);
      }
    } else if (t.name == "t" && !t.close && !t.empty && type == "inlineStr") {
      moveTo();
      xText(p, out);
    }
  }
}

// ---------------------------------------------------------------------- pdf
static inline const char *findIn(const char *p, const char *end, const char *what) {
  const size_t n = strlen(what);
  for (; p + n <= end; p++)
    if (*p == *what && !memcmp(p, what, n)) return p;
  return nullptr;
}

static inline bool pdfEncrypted(const char *p, size_t n) {
  const char *end = p + n;
  for (const char *q = p; (q = findIn(q, end, "/Encrypt")); q += 8) {
    const char *r = q + 8;
    while (r < end && (uint8_t)*r <= ' ') r++;
    if (r < end && ((*r >= '0' && *r <= '9') || *r == '<')) return true;
  }
  return false;
}

// The next stream that may hold page text; `flate` = it has to be inflated.
static inline bool pdfStream(const char *base, size_t n, size_t &at, const char *&data, size_t &len,
                             bool &flate) {
  const char *end = base + n, *p = base + at, *s;
  while ((s = findIn(p, end, "stream"))) {
    p = s + 6;
    if (s - base >= 3 && !memcmp(s - 3, "end", 3)) continue;
    const char *d = p;
    if (d < end && *d == '\r') d++;
    if (d >= end || *d != '\n') continue;
    d++;
    const char *head = s;                      // this object's dictionary
    while (head > base && s - head < 2048 && memcmp(head, "obj", 3)) head--;
    const char *e = findIn(d, end, "endstream");
    if (!e) break;
    p = e + 9;
    auto has = [&](const char *w) { return findIn(head, s, w) != nullptr; };
    if (has("/Image") || has("/XRef") || has("/ObjStm") || has("/Length1") || has("/Metadata")) continue;
    flate = has("FlateDecode");
    if (has("/Filter") && (!flate || has("DCTDecode") || has("ASCII") || has("LZW"))) continue;
    data = d;
    len = e - d;
    at = p - base;
    return true;
  }
  at = n;
  return false;
}

struct PdfStats { uint32_t good, bad; };

// Text shown by one decoded content stream. Best effort: single-byte fonts.
static inline void pdfText(const char *s, size_t n, Sink &out, PdfStats &st) {
  const char *end = s + n;
  if (!findIn(s, end, "BT")) return;       // not a page's text
  std::string pending;
  std::vector<float> nums;
  float x = 0, y = 0, lastX = 0, lastY = 0, lead = 12;
  bool inText = false, shown = false;
  size_t lastLen = 0;
  auto emit = [&]() {
    if (pending.empty()) return;
    if (shown && fabsf(y - lastY) > 2) out.line();
    else if (shown && fabsf(x - lastX) > 1 && lastLen > 1 && out.n && out.p[out.n - 1] != ' ') out.put(' ');
    for (unsigned char c : pending) {
      static const uint16_t W[8] = {0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x7E};
      if (c < 32 && c != '\t') { st.bad++; continue; }
      st.good++;
      out.code(c >= 0x91 && c <= 0x98 ? W[c - 0x91] : c);
    }
    lastLen = pending.size();
    lastX = x; lastY = y; shown = true;
    pending.clear();
  };
  for (const char *p = s; p < end && !out.cut;) {
    const char c = *p;
    if (c == '(') {                          // literal string
      int depth = 1;
      for (p++; p < end; p++) {
        char ch = *p;
        if (ch == '\\' && p + 1 < end) {
          ch = *++p;
          if (ch >= '0' && ch <= '7') {
            int v = 0;
            for (int i = 0; i < 3 && p < end && *p >= '0' && *p <= '7'; i++) v = v * 8 + *p++ - '0';
            p--;
            ch = (char)v;
          } else if (ch == 'n' || ch == 'r') ch = ' ';
          else if (ch == 't') ch = '\t';
          else if (ch == '\r' || ch == '\n') continue;
        } else if (ch == '(') depth++;
        else if (ch == ')' && !--depth) break;
        if (inText && pending.size() < 4096) pending += ch;
      }
      p++;
    } else if (c == '<' && p + 1 < end && p[1] != '<') {    // hex string
      int v = 0, k = 0;
      for (p++; p < end && *p != '>'; p++) {
        const int h = *p >= '0' && *p <= '9' ? *p - '0' : ((*p | 32) >= 'a' && (*p | 32) <= 'f') ? (*p | 32) - 'a' + 10 : -1;
        if (h < 0) continue;
        v = v * 16 + h;
        if (++k == 2) { if (inText && pending.size() < 4096) pending += (char)v; v = k = 0; }
      }
      p++;
    } else if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
      char num[24];
      int k = 0;
      while (p < end && k < 23 && ((*p >= '0' && *p <= '9') || strchr("+-.", *p)) && *p) num[k++] = *p++;
      num[k] = 0;
      const float v = strtof(num, nullptr);
      if (v < -180 && !pending.empty()) pending += ' ';     // wide kerning = a space
      if (nums.size() >= 8) nums.erase(nums.begin());
      nums.push_back(v);
    } else if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '\'' || c == '"' || c == '*') {
      std::string op;
      while (p < end && ((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') || *p == '\'' || *p == '"' ||
                         *p == '*' || (*p >= '0' && *p <= '9')))
        op += *p++;
      const size_t k = nums.size();
      if (op == "BT") { inText = true; x = y = 0; }
      else if (op == "ET") inText = false;
      else if ((op == "Td" || op == "TD") && k >= 2) {
        x += nums[k - 2]; y += nums[k - 1];
        if (op == "TD") lead = -nums[k - 1];
      } else if (op == "Tm" && k >= 6) { x = nums[k - 2]; y = nums[k - 1]; }
      else if (op == "TL" && k) lead = nums[k - 1];
      else if (op == "T*") y -= lead;
      else if (op == "Tj" || op == "TJ") emit();
      else if (op == "'" || op == "\"") { y -= lead; emit(); }
      else if (op == "ID") {                 // inline image data
        const char *e = findIn(p, end, "EI");
        p = e ? e + 2 : end;
      }
      nums.clear();
      pending.clear();                       // operands of some other operator
    } else if (c == '%') {
      while (p < end && *p != '\n') p++;
    } else if (c == '/') {
      for (p++; p < end && (uint8_t)*p > ' ' && !strchr("/<>[]()", *p); p++) {}
    } else {
      p++;
    }
  }
  if (shown) out.line();                     // the next stream starts afresh
}

static inline bool isDocName(const char *n) {
  const char *dot = strrchr(n, '.');
  return dot && (!strcasecmp(dot, ".docx") || !strcasecmp(dot, ".xlsx") || !strcasecmp(dot, ".pdf"));
}
#endif  // TOOLS_LOGIC_H

// =================================================================== screens
#if defined(TOOLS_UI) && !defined(TOOLS_UI_H)
#define TOOLS_UI_H

// ------------------------------------------------------------ scene previews
// Nine stills in fb[0]. Call with the pipeline stopped and the display idle;
// returns the chosen time in ms, or -1. The file position is left anywhere.
static int32_t sceneGrid(uint32_t posMs) {
  const uint32_t total = avi.totalFrames;
  if (!total) return -1;
  const Canvas c = screenCv();
  cvFill({fb[0], 0, 0, SCR_W, SCR_H, true}, 0, 0, SCR_W, SCR_H, C_BLACK);
  cvGlyphs(c, 100, 114, "Reading scenes...", C_WHITE);
  blit(0, SCR_H);
  int32_t ms[9];
  int sel = 0, shownSel = -1;
  mouseFlush();
  mouseKeep();
  Repeat rh = {heldHorizontal(64), millis() + REPEAT_FIRST}, rv = {heldVertical(64), millis() + REPEAT_FIRST};
  for (int i = 0; i < 9;) {
    const uint32_t want = sceneFrame(i, total);
    const int cx = i % 3 * 106 + 1, cy = i / 3 * 80;
    ms[i] = (int32_t)((uint64_t)want * avi.usPerFrame / 1000);
    if ((uint32_t)ms[i] <= posMs) sel = i;
    if (i == 0) cvFill({fb[0], 0, 0, SCR_W, SCR_H, true}, 0, 0, SCR_W, SCR_H, C_BLACK);
    uint32_t size = 0;
    AviStream::Type type = AviStream::END;
    if (avi.seekFrame(want))
      for (int hop = 0; hop < 200 && (type = avi.next(size)) != AviStream::END; hop++)
        if (type == AviStream::VIDEO && size && size <= JPEG_SLOT_SZ) break;
    Shot s = {};
    const Frame f = {0, size, want};
    if (type == AviStream::VIDEO && size && size <= JPEG_SLOT_SZ && avi.read(jpegSlot[0], size) == size &&
        decode(f, 1, s) && s.w && s.h) {
      int w = 102, h = s.h * 102 / s.w;
      if (h > 76) { h = 76; w = s.w * 76 / s.h; }
      const int ox = cx + 2 + (102 - w) / 2, oy = cy + 2 + (76 - h) / 2;
      for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
          fb[0][(oy + y) * SCR_W + ox + x] = fb[1][(y * s.h / h) * s.w + x * s.w / w];
    }
    char t[16];
    clockText(t, sizeof(t), ms[i]);
    cvText(c, cx + 4, cy + 65, t);
    blit(cy, 80);
    i++;
    if (pollInput() & (PAD_CIRCLE | PAD_SQUARE)) return -1;
  }
  mouseFlush();
  for (;;) {
    if (sel != shownSel) {
      for (int i = 0; i < 9; i++) {
        const int x = i % 3 * 106 + 1, y = i / 3 * 80;
        const uint16_t col = i == sel ? T_ACC : C_BLACK;
        const Canvas raw = {fb[0], 0, 0, SCR_W, SCR_H, true};
        cvFill(raw, x, y, 106, 2, col); cvFill(raw, x, y + 78, 106, 2, col);
        cvFill(raw, x, y, 2, 80, col); cvFill(raw, x + 104, y, 2, 80, col);
      }
      blit(0, SCR_H);
      shownSel = sel;
    }
    const uint16_t k = pollInput();
    kbKey = 0;
    if (k & (PAD_CIRCLE | PAD_SQUARE)) return -1;
    if (k & PAD_CROSS) return ms[sel];
    const int mx = mouseX(), my = mouseY();
    const int under = mx >= 1 && mx < 319 ? my / 80 * 3 + (mx - 1) / 106 : -1;
    if (mouseMoved() && under >= 0 && under < 9) sel = under;
    if (mouseClick() && under >= 0 && under < 9) return ms[under];
    sel = (sel + repeatStep(rh, heldHorizontal(64), REPEAT_FIRST, REPEAT_EVERY * 2) +
           3 * repeatStep(rv, heldVertical(64), REPEAT_FIRST, REPEAT_EVERY * 2) + 9) % 9;
    delay(5);
  }
}

// ---------------------------------------------------------------- documents
static bool docKeepGoing() { return !(pollInput() & (PAD_CIRCLE | PAD_SQUARE)); }

static bool docPdf(int fd, uint32_t len, Sink &out, const char **err) {
  if (len > PDF_FILE_MAX) { *err = "PDF over 3 MB"; return false; }
  char *file = (char *)heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
  const size_t room = 1024 * 1024;
  char *plain = (char *)heap_caps_malloc(room, MALLOC_CAP_SPIRAM);
  ByteSrc src = {fd, nullptr, 0, len, 0};
  PdfStats st = {0, 0};
  *err = "Out of PSRAM";
  bool ok = false;
  if (file && plain) {
    *err = "Cannot read file";
    if (srcRead(src, (uint8_t *)file, len)) {
      if (pdfEncrypted(file, len)) *err = "Encrypted PDF";
      else {
        size_t at = 0, n;
        const char *data;
        bool flate;
        while (!out.cut && docKeepGoing() && pdfStream(file, len, at, data, n, flate)) {
          if (!flate) { pdfText(data, n, out, st); continue; }
#if HAS_TINFL
          tinfl_decompressor *t =
              (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
          if (!t) break;
          tinfl_init(t);
          size_t in = n, got = room;
          const tinfl_status r = tinfl_decompress(t, (const uint8_t *)data, &in, (uint8_t *)plain,
              (uint8_t *)plain, &got, TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
          heap_caps_free(t);
          if (r == TINFL_STATUS_DONE || r == TINFL_STATUS_HAS_MORE_OUTPUT) pdfText(plain, got, out, st);
#endif
        }
        if (!st.good && !st.bad) *err = "No text: scanned or unsupported";
        else if (st.bad * 4 > st.good) *err = "PDF font encoding not supported";
        else ok = true;
      }
    }
  }
  heap_caps_free(file);
  heap_caps_free(plain);
  return ok;
}

// Fills d.mem with the text of a .docx, .xlsx or .pdf.
static bool docLoad(TextDoc &d, const char *name, const char **err) {
  Sink out = {(char *)heap_caps_malloc(DOC_TEXT_MAX, MALLOC_CAP_SPIRAM), 0, DOC_TEXT_MAX, false};
  if (!out.p) { *err = "Out of PSRAM"; return false; }
  bool ok = false;
  if (hasExt(name, ".pdf")) {
    ok = docPdf(d.fd, d.bytes, out, err);
  } else {
    ByteSrc zip = {d.fd, nullptr, 0, d.bytes, 0};
    std::vector<ZipPage> files;
    *err = "Not an Office file (bad ZIP)";
    if (zipDir(zip, files)) {
      auto entry = [&](const char *n) -> uint8_t * {
        const int i = zipFind(files, n);
        return i < 0 ? nullptr : zipEntry(d.fd, d.bytes, files[i]);
      };
      if (hasExt(name, ".docx")) {
        *err = "No document text (or over 2 MB)";
        if (uint8_t *x = entry("word/document.xml")) {
          docxText((const char *)x, out);
          heap_caps_free(x);
          ok = true;
        }
      } else {
        const size_t room = 1024 * 1024;
        Shared shared = {{(char *)heap_caps_malloc(room, MALLOC_CAP_SPIRAM), 0, room, false}, {}};
        if (!shared.pool.p) shared.pool.cap = 0;
        if (uint8_t *x = entry("xl/sharedStrings.xml")) {
          xlsxShared((const char *)x, shared);
          heap_caps_free(x);
        }
        *err = "No worksheets found";
        for (int i = 1; i <= 64 && !out.cut && docKeepGoing(); i++) {
          char path[40], title[24];
          snprintf(path, sizeof(path), "xl/worksheets/sheet%d.xml", i);
          if (zipFind(files, path) < 0) continue;
          snprintf(title, sizeof(title), "%cSheet %d\n", DOC_HEAD, i);
          out.line();
          out.add(title);
          if (uint8_t *x = entry(path)) {
            xlsxSheet((const char *)x, shared, out);
            heap_caps_free(x);
          } else {
            out.add("[Sheet too large]\n");
          }
          ok = true;
        }
        heap_caps_free(shared.pool.p);
      }
    }
  }
  if (ok && !out.n) out.add("(empty document)\n");
  if (!ok) { heap_caps_free(out.p); return false; }
  char *fit = (char *)heap_caps_realloc(out.p, out.n, MALLOC_CAP_SPIRAM);
  d.mem = (uint8_t *)(fit ? fit : out.p);
  d.memCap = d.outLen = out.n;
  d.srcDone = true;
  d.cut = out.cut;
  *err = nullptr;
  return true;
}

// --------------------------------------------------------------- tool input
// ILI9341 touch will report screen coordinates here; no panel wired yet.
static bool touchRead(int &x, int &y) { (void)x; (void)y; return false; }

struct ToolIn {
  int x, y;                          // pointer: mouse or touch
  bool moved, click, down;           // down: button / Cross / Enter / touch held
  bool right, middle;
  int wheel, dx, dy;                 // dx, dy: D-pad, stick or arrows, with repeat
  uint16_t pad;
  uint8_t key;                       // K2_*
  char ch;
};

static void toolMode(bool on) {      // raw mouse buttons and keyboard events
  rawButtons = typing = on;
  Ps2Event e;
  while (ps2Next(e)) {}
  mouseFlush();
  mRight = mMiddle = false;
  menuAsked = markAsked = searchAsked = startTapped = false;
  kbKey = 0;
}

static ToolIn toolPoll() {
  static Repeat rh = {0, 0}, rv = {0, 0};
  static bool wasTouch = false;
  ToolIn in = {};
  in.pad = pollInput();
  in.moved = mouseMoved();
  in.click = mouseClick();
  in.right = mRight;
  in.middle = mMiddle;
  mRight = mMiddle = false;
  in.wheel = mouseWheel();
  in.x = mouseX();
  in.y = mouseY();
  in.down = mHeld || (padHeld & PAD_CROSS) || ps2Held(0x5A) || ps2Held(0x29);
  int tx, ty;
  const bool touch = touchRead(tx, ty);
  if (touch) { in.x = tx; in.y = ty; in.down = in.moved = true; in.click |= !wasTouch; }
  wasTouch = touch;
  Ps2Event e;
  bool got = ps2Next(e);
  while (got && e.repeat && ps2Pending()) got = ps2Next(e);
  if (got) {
    in.key = e.key;
    if (e.key == K2_CHAR) in.ch = e.text[0];
    if (e.repeat && (e.key == K2_ENTER || in.ch == ' ')) { in.key = 0; in.ch = 0; }
  }
  int h = ps2Held(0x16B) ? -1 : ps2Held(0x174) ? 1 : heldHorizontal(64);
  int v = ps2Held(0x175) ? -1 : ps2Held(0x172) ? 1 : heldVertical(64);
  if (!h) h = in.key == K2_LEFT ? -1 : in.key == K2_RIGHT ? 1 : 0;
  if (!v) v = in.key == K2_UP ? -1 : in.key == K2_DOWN ? 1 : 0;
  in.dx = repeatStep(rh, h, 300, 45);
  in.dy = repeatStep(rv, v, 300, 45);
  return in;
}

static void btnDraw(const Canvas &c, const Btn &b, bool sel, bool on) {
  cvFill(c, b.x, b.y, b.w, b.h, sel ? T_ACC : T_LINE);
  cvFill(c, b.x + 2, b.y + 2, b.w - 4, b.h - 4, on ? T_SEL : T_BAR);
  cvGlyphs(c, b.x + (b.w - 6 * (int)strlen(b.label)) / 2, b.y + (b.h - 12) / 2, b.label, T_TEXT);
}

// popup() wants ordinary input; returns the row or -1.
static int toolAsk(const char *title, const char *note, const char *const *items, int n) {
  toolMode(false);
  popupPlain = true;
  const int c = popup(title, note, items, n, nullptr);
  popupPlain = false;
  toolMode(true);
  return c;
}

// --------------------------------------------------------------- calculator
static void calcScreen() {
  static const char KEYS[] = "cb%r789/456*123-n0.+=q";
  static const char *const LABEL[] = {"C", "Bksp", "%", "sqrt", "7", "8", "9", "/", "4", "5", "6", "x",
                                      "1", "2", "3", "-", "+/-", "0", ".", "+", "=", "Exit"};
  Btn b[22];
  for (int i = 0; i < 20; i++)
    b[i] = {(int16_t)(8 + i % 4 * 77), (int16_t)(54 + i / 4 * 31), 73, 28, LABEL[i]};
  b[20] = {8, 209, 227, 28, LABEL[20]};
  b[21] = {239, 209, 73, 28, LABEL[21]};
  Calc calc;
  int sel = 4;
  bool dirty = true;
  toolMode(true);
  for (;;) {
    if (dirty) {
      const Canvas c = screenCv();
      cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
      cvFill(c, 8, 8, 304, 40, T_BAR);
      char op[2] = {calc.op, 0};
      cvGlyphs(c, 14, 22, op, T_ACC);
      cvUtf8(c, 306 - textW(calc.text, true), 20, calc.text, T_TEXT, true);
      for (int i = 0; i < 22; i++) btnDraw(c, b[i], i == sel, false);
      blit(0, SCR_H);
      dirty = false;
    }
    const ToolIn in = toolPoll();
    char key = 0;
    const int under = btnAt(b, 22, in.x, in.y);
    if (in.moved && under >= 0 && under != sel) { sel = under; dirty = true; }
    if (in.dx || in.dy) { sel = btnNav(b, 22, sel, in.dx, in.dx ? 0 : in.dy); dirty = true; }
    if (in.click && under >= 0) key = KEYS[sel = under];
    if (in.pad & PAD_CROSS) key = KEYS[sel];
    if (in.ch && strchr("0123456789.+-*/%=", in.ch)) key = in.ch;
    else if (in.ch == 'x' || in.ch == 'X') key = '*';
    else if (in.ch == 'r' || in.ch == 's') key = 'r';
    else if (in.ch == 'n' || in.ch == 'c') key = in.ch;
    if (in.key == K2_ENTER) key = '=';
    else if (in.key == K2_BKSP) key = 'b';
    else if (in.key == K2_DEL) key = 'c';
    if (key == 'q' || in.key == K2_ESC || in.right || (in.pad & (PAD_CIRCLE | PAD_SQUARE))) break;
    if (key) { calc.key(key); dirty = true; }
    delay(5);
  }
  toolMode(false);
}

// -------------------------------------------------------------------- mines
static void minesScreen() {
  static const char *const LEVELS[] = {"Easy 9x9, 10", "Medium 16x12, 30", "Hard 22x15, 70", "Back"};
  static const int SIZE[3][4] = {{9, 9, 10, 22}, {16, 12, 30, 18}, {22, 15, 70, 14}};
  static const Btn BTNS[2] = {{222, 2, 44, 17, "New"}, {272, 2, 44, 17, "Exit"}};
  toolMode(true);
  int level = toolAsk("Mines", "Difficulty", LEVELS, 4);
  static Mines m;
  while (level >= 0 && level < 3) {
    m.start(SIZE[level][0], SIZE[level][1], SIZE[level][2]);
    const int cell = SIZE[level][3], ox = (SCR_W - m.w * cell) / 2, oy = 22 + (218 - m.h * cell) / 2;
    int cur = m.h / 2 * m.w + m.w / 2;
    uint32_t t0 = 0, secs = 0;
    bool dirty = true, again = false;
    mouseKeep();
    while (!again) {
      if (t0 && !m.dead && !m.won && (millis() - t0) / 1000 != secs) {
        secs = (millis() - t0) / 1000;
        dirty = true;
      }
      if (dirty) {
        const Canvas c = screenCv();
        cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
        char line[48];
        snprintf(line, sizeof(line), "Mines %d  Time %lu  %s", m.n - m.flags, (unsigned long)secs,
                 m.dead ? "BOOM" : m.won ? "YOU WIN" : "");
        cvGlyphs(c, 4, 5, line, T_TEXT);
        btnDraw(c, BTNS[0], false, false);
        btnDraw(c, BTNS[1], false, false);
        for (int i = 0; i < m.w * m.h; i++) {
          const int x = ox + i % m.w * cell, y = oy + i / m.w * cell, mid = (cell - 6) / 2, top = (cell - 12) / 2;
          const bool open = m.c[i] & M_OPEN, mine = m.dead && (m.c[i] & M_MINE);
          cvFill(c, x, y, cell, cell, i == cur ? T_ACC : T_BG);
          cvFill(c, x + 1, y + 1, cell - 2, cell - 2, mine ? 0xA000 : open ? T_BAR : T_LINE);
          const int near = open && !mine ? m.around(i, M_MINE) : 0;
          char ch[2] = {(char)(mine ? '*' : m.c[i] & M_FLAG ? 'F' : near ? '0' + near : 0), 0};
          if (ch[0]) cvGlyphs(c, x + mid, y + top, ch, mine ? C_WHITE : m.c[i] & M_FLAG ? C_YELLOW : T_ACC);
        }
        blit(0, SCR_H);
        dirty = false;
      }
      const ToolIn in = toolPoll();
      const int gx = (in.x - ox) / cell, gy = (in.y - oy) / cell;
      const bool over = in.x >= ox && in.y >= oy && gx < m.w && gy < m.h;
      const int btn = btnAt(BTNS, 2, in.x, in.y);
      if ((in.moved || in.click || in.right || in.middle) && over && gy * m.w + gx != cur) {
        cur = gy * m.w + gx;
        dirty = true;
      }
      if (in.dx || in.dy) {
        cur = ((cur / m.w + in.dy + m.h) % m.h) * m.w + (cur % m.w + in.dx + m.w) % m.w;
        dirty = true;
      }
      const bool open = (in.click && over) || (in.pad & PAD_CROSS) || in.key == K2_ENTER || in.ch == ' ';
      const bool flag = (in.right && over) || (in.pad & PAD_SQUARE) || in.ch == 'f' || in.ch == 'F';
      const bool chord = (in.middle && over) || (in.pad & PAD_TRIANGLE) || in.ch == 'c' || in.ch == 'C';
      if (in.key == K2_ESC || (in.pad & PAD_CIRCLE) || (in.click && btn == 1)) { level = -1; break; }
      if ((in.click && btn == 0) || in.ch == 'n' || in.ch == 'N' || (in.pad & PAD_START)) {
        level = toolAsk("Mines", "Difficulty", LEVELS, 4);
        again = true;
      } else if (open || flag || chord) {
        if (flag) m.flag(cur);
        else if (chord) m.chord(cur, esp_random);
        else m.reveal(cur, esp_random);
        if (m.placed && !t0) t0 = millis() | 1;
        dirty = true;
      }
      delay(5);
    }
  }
  toolMode(false);
}

// ------------------------------------------------------------- photo editor
#define ED_PIXELS (SCR_W * SCR_H)
enum { ED_BRUSH, ED_ERASE, ED_LINE, ED_RECT, ED_FILL };

// Centred on white at most 320x240; false = cannot decode.
static bool edOpen(Img &m, const std::string &path) {
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) return false;
  const off_t len = lseek(fd, 0, SEEK_END);
  ByteSrc src = {fd, nullptr, 0, (uint32_t)len, 0};
  const char *err = "";
  jpgFitW = SCR_W;
  jpgFitH = SCR_H;
  bool ok = len > 0 && loadPicture(src, &err);
  jpgFitW = jpgFitH = 0;
  ::close(fd);
  if (!ok) return false;
  int w, h;
  uint16_t *px = shrinkPic(imgBuf, imgW, imgH, SCR_W, SCR_H, w, h);
  imgFree();
  if (!px) return false;
  memcpy(m.px, px, (size_t)w * h * 2);
  m.w = w;
  m.h = h;
  heap_caps_free(px);
  return true;
}

// Writes the picture as a new .bmp; the chosen path, or "".
static std::string edSave(const Img &m, const std::string &dir) {
  if (dir.empty()) { banner(0xA000, "Not saved", "No drive"); return ""; }
  struct stat st;
  char leaf[20];
  for (int i = 1; i < 100; i++) {
    snprintf(leaf, sizeof(leaf), "draw_%02d.bmp", i);
    if (stat((dir + "/" + leaf).c_str(), &st)) break;
  }
  std::string name = leaf;
  if (!namePrompt("Save BMP as", dir, "", name)) return "";
  if (!hasExt(name.c_str(), ".bmp")) name += ".bmp";
  const std::string path = dir + "/" + name;
  if (!stat(path.c_str(), &st)) { banner(0xA000, "Name already exists", name.c_str()); return ""; }
  uint8_t *out = (uint8_t *)heap_caps_malloc(bmpSize(m), MALLOC_CAP_SPIRAM);
  if (!out) { banner(0xA000, "Not saved", "Out of PSRAM"); return ""; }
  bmpWrite(m, out);
  beginWrite();
  message("Saving...", "");
  const FsResult r = fsWriteData(path, out, bmpSize(m));
  heap_caps_free(out);
  endWrite();
  if (r != FS_OK) { banner(0xA000, "Not saved", fsText(r)); return ""; }
  return path;
}

static void editorScreen(const std::string &picture, const std::string &dir) {
  static const uint16_t COLORS[16] = {0x0000, 0xFFFF, 0x8410, 0xC618, 0xF800, 0xFD20, 0xFFE0, 0x07E0,
                                      0x0400, 0x07FF, 0x001F, 0x0010, 0x8010, 0xF81F, 0xFC18, 0x8200};
  static const int SIZES[5] = {1, 3, 5, 9, 15};
  static const char *const LABEL[] = {"Brush", "Eraser", "Line", "Rect", "Fill", "1", "3", "5", "9", "15",
      "Undo", "Rot 90", "Flip H", "Bright+", "Bright-", "Contr+", "Contr-", "Save", "Exit", "Draw"};
  enum { B_SIZE = 5, B_UNDO = 10, B_ROT, B_FLIP, B_BUP, B_BDN, B_CUP, B_CDN, B_SAVE, B_EXIT, B_DRAW, B_COL, B_N = 36 };
  uint16_t *pix = (uint16_t *)heap_caps_malloc(ED_PIXELS * 2, MALLOC_CAP_SPIRAM);
  uint16_t *old = (uint16_t *)heap_caps_malloc(ED_PIXELS * 2, MALLOC_CAP_SPIRAM);
  Img m = {pix, SCR_W, SCR_H}, undo = {old, SCR_W, SCR_H};
  if (pix) std::fill_n(pix, ED_PIXELS, (uint16_t)0xFFFF);
  if (!pix || !old || (!picture.empty() && !edOpen(m, picture))) {
    banner(0xA000, "Cannot open editor", pix && old ? "Unreadable picture" : "Out of PSRAM");
    heap_caps_free(pix);
    heap_caps_free(old);
    return;
  }
  memcpy(old, pix, ED_PIXELS * 2);
  undo.w = m.w;
  undo.h = m.h;

  Btn b[B_N];
  for (int i = 0; i < 5; i++) {
    b[i] = {(int16_t)(2 + i * 64), 18, 60, 24, LABEL[i]};
    b[B_SIZE + i] = {(int16_t)(2 + i * 64), 46, 60, 24, LABEL[B_SIZE + i]};
  }
  for (int i = 0; i < 16; i++) b[B_COL + i] = {(int16_t)(2 + i % 8 * 40), (int16_t)(74 + i / 8 * 26), 36, 22, ""};
  for (int i = 0; i < 3; i++) b[B_UNDO + i] = {(int16_t)(2 + i * 106), 128, 102, 24, LABEL[B_UNDO + i]};
  for (int i = 0; i < 4; i++) b[B_BUP + i] = {(int16_t)(2 + i * 80), 156, 76, 24, LABEL[B_BUP + i]};
  for (int i = 0; i < 3; i++) b[B_SAVE + i] = {(int16_t)(2 + i * 106), 188, 102, 26, LABEL[B_SAVE + i]};
  static const Btn CHIP = {284, 0, 36, 15, "MENU"};

  int tool = ED_BRUSH, size = 1, color = 0, sel = B_DRAW, cx = m.w / 2, cy = m.h / 2;
  int ax = 0, ay = 0, lx = 0, ly = 0;
  bool panel = false, chip = true, dirty = true, changed = false, pen = false, anchor = false, usedPad = false, held = false;
  uint32_t drawnAt = 0;
  toolMode(true);
  mouseKeep();
  auto remember = [&]() {
    memcpy(undo.px, m.px, (size_t)m.w * m.h * 2);
    undo.w = m.w;
    undo.h = m.h;
    changed = true;
  };
  auto swapUndo = [&]() {            // one level; again = redo
    std::swap(m, undo);
    anchor = pen = false;
    cx = std::min(cx, m.w - 1);
    cy = std::min(cy, m.h - 1);
  };
  for (;;) {
    // the view: fitted to the screen, never enlarged
    int vw = m.w, vh = m.h;
    if (vh > SCR_H) { vw = m.w * SCR_H / m.h; vh = SCR_H; }
    const int ox = (SCR_W - vw) / 2, oy = (SCR_H - vh) / 2;
    if (dirty && millis() - drawnAt >= 30) {
      const Canvas c = screenCv();
      if (panel) {
        cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
        cvGlyphs(c, 4, 3, "Tools, size, color and picture", T_ACC);
        for (int i = 0; i < B_N; i++) {
          if (i < B_COL) btnDraw(c, b[i], i == sel, i == tool || (i >= B_SIZE && i < B_UNDO && SIZES[i - B_SIZE] == size));
          else {
            cvFill(c, b[i].x, b[i].y, b[i].w, b[i].h, i == sel ? T_ACC : i - B_COL == color ? T_TEXT : T_LINE);
            Canvas raw = c;
            raw.raw = true;          // swatches keep their colour in the light theme
            cvFill(raw, b[i].x + 3, b[i].y + 3, b[i].w - 6, b[i].h - 6, COLORS[i - B_COL]);
          }
        }
        cvGlyphs(c, 4, 224, changed ? "Unsaved changes" : "", T_MUTED);
      } else {
        cvFill(c, 0, 0, SCR_W, SCR_H, T_BG);
        for (int y = 0; y < vh; y++) {
          const uint16_t *from = m.px + (size_t)(y * m.h / vh) * m.w;
          uint16_t *to = fb[0] + (oy + y) * SCR_W + ox;
          if (vw == m.w) memcpy(to, from, vw * 2);
          else for (int x = 0; x < vw; x++) to[x] = from[x * m.w / vw];
        }
        Img screen = {fb[0], SCR_W, SCR_H};
        if (anchor) {
          const int x0 = ox + ax * vw / m.w, y0 = oy + ay * vh / m.h, x1 = ox + cx * vw / m.w, y1 = oy + cy * vh / m.h;
          if (tool == ED_LINE) imgLine(screen, x0, y0, x1, y1, size * vw / m.w, COLORS[color]);
          else imgRect(screen, x0, y0, x1, y1, size * vw / m.w, COLORS[color]);
        }
        if (usedPad) {               // cross hair when no mouse arrow marks the spot
          const int x = ox + cx * vw / m.w, y = oy + cy * vh / m.h;
          for (int i = -5; i <= 5; i++) {
            if (abs(i) < 2) continue;
            const uint16_t ink = i & 1 ? 0x0000 : 0xFFFF;
            if (x + i >= 0 && x + i < SCR_W) fb[0][y * SCR_W + x + i] = ink;
            if (y + i >= 0 && y + i < SCR_H) fb[0][(y + i) * SCR_W + x] = ink;
          }
        }
        if (chip) btnDraw(c, CHIP, false, false);
      }
      blit(0, SCR_H);
      dirty = false;
      drawnAt = millis();
    }

    const ToolIn in = toolPoll();
    int act = -1;                    // button index
    bool leave = false;
    if (panel) {
      const int under = btnAt(b, B_N, in.x, in.y);
      if (in.moved && under >= 0 && under != sel) { sel = under; dirty = true; }
      if (in.dx || in.dy) { sel = btnNav(b, B_N, sel, in.dx, in.dx ? 0 : in.dy); dirty = true; }
      if (in.click && under >= 0) act = sel = under;
      if ((in.pad & PAD_CROSS) || in.key == K2_ENTER) act = sel;
      if (in.right || in.middle || in.key == K2_ESC || in.key == K2_TAB ||
          (in.pad & (PAD_CIRCLE | PAD_TRIANGLE))) act = B_DRAW;
    } else {
      if (in.moved || in.click) {
        cx = constrain((in.x - ox) * m.w / vw, 0, m.w - 1);
        cy = constrain((in.y - oy) * m.h / vh, 0, m.h - 1);
        dirty |= anchor || usedPad;
        usedPad = false;
      }
      if (in.dx || in.dy) {
        cx = constrain(cx + in.dx * (in.down ? 1 : 3), 0, m.w - 1);
        cy = constrain(cy + in.dy * (in.down ? 1 : 3), 0, m.h - 1);
        usedPad = dirty = true;
      }
      const bool press = in.click || (in.pad & PAD_CROSS) || in.key == K2_ENTER || in.ch == ' ';
      if (press && chip && in.click && btnAt(&CHIP, 1, in.x, in.y) == 0) {
        panel = dirty = true;
        anchor = pen = false;
      } else if (press) {
        if (tool == ED_BRUSH || tool == ED_ERASE) {
          remember();
          pen = true;
          lx = cx; ly = cy;
          imgDot(m, cx, cy, size, tool == ED_ERASE ? 0xFFFF : COLORS[color]);
        } else if (tool == ED_FILL) {
          remember();
          imgFill(m, cx, cy, COLORS[color]);
        } else if (!anchor) {
          anchor = true;
          ax = cx; ay = cy;
        } else {
          pen = true;                // second press: commit on release
        }
        dirty = true;
      }
      if (pen && (tool == ED_BRUSH || tool == ED_ERASE) && (cx != lx || cy != ly)) {
        imgLine(m, lx, ly, cx, cy, size, tool == ED_ERASE ? 0xFFFF : COLORS[color]);
        lx = cx; ly = cy;
        dirty = true;
      }
      if (!in.down && !press) {      // release: drag or a second click ends a shape
        if (anchor && (pen || (held && (abs(cx - ax) > 2 || abs(cy - ay) > 2)))) {
          remember();
          if (tool == ED_LINE) imgLine(m, ax, ay, cx, cy, size, COLORS[color]);
          else imgRect(m, ax, ay, cx, cy, size, COLORS[color]);
          anchor = false;
          dirty = true;
        }
        pen = held = false;
      } else if (in.down) {
        held = true;
      }
      const char k = in.ch | 32;
      if (in.key == K2_TAB || in.middle || (in.pad & PAD_TRIANGLE)) { panel = dirty = true; anchor = pen = false; }
      else if (k == 'b') tool = ED_BRUSH;
      else if (k == 'e') tool = ED_ERASE;
      else if (k == 'l') tool = ED_LINE;
      else if (k == 'r') tool = ED_RECT;
      else if (k == 'f') tool = ED_FILL;
      else if (k == 'u' || (in.pad & PAD_SQUARE)) act = B_UNDO;
      else if (k == 's') act = B_SAVE;
      else if (k == 'h' || (in.pad & PAD_L1)) { chip = !chip; dirty = true; }
      else if (in.key == K2_ESC || in.right || (in.pad & PAD_CIRCLE)) {
        if (anchor) { anchor = pen = false; dirty = true; }
        else leave = true;
      }
      if (k >= 'a' && k <= 'z' && tool != ED_LINE && tool != ED_RECT) anchor = false;
      if (in.wheel) size = SIZES[constrain((int)(std::find(SIZES, SIZES + 5, size) - SIZES) - in.wheel, 0, 4)];
      if (in.pad & PAD_R1) size = SIZES[((std::find(SIZES, SIZES + 5, size) - SIZES) + 1) % 5];
    }

    if (act >= 0) {
      dirty = true;
      if (act < B_SIZE) { tool = act; panel = false; }
      else if (act < B_UNDO) size = SIZES[act - B_SIZE];
      else if (act >= B_COL) color = act - B_COL;
      else if (act == B_UNDO) swapUndo();
      else if (act == B_ROT) {
        remember();
        imgRotate(undo, m);
        cx = m.w / 2;
        cy = m.h / 2;
        panel = false;
      } else if (act >= B_FLIP && act <= B_CDN) {
        remember();
        if (act == B_FLIP) imgFlip(m);
        else imgTone(m, act == B_BUP ? 16 : act == B_BDN ? -16 : 0, act == B_CUP ? 118 : act == B_CDN ? 85 : 100);
        panel = false;
      } else if (act == B_SAVE) {
        toolMode(false);
        if (!edSave(m, dir).empty()) changed = false;
        toolMode(true);
        panel = false;
      } else if (act == B_EXIT) leave = true;
      else panel = false;
    }
    if (leave) {
      static const char *const YES[] = {"Keep editing", "Discard changes"};
      if (!changed || toolAsk("Exit editor?", "Picture is not saved", YES, 2) == 1) break;
      dirty = true;
    }
    delay(3);
  }
  toolMode(false);
  heap_caps_free(m.px);
  heap_caps_free(undo.px);
}

// ------------------------------------------------------------- format drive
static void formatDialog() {
  static const char *const DRIVES[] = {"Cancel", "SD card", "USB drive"};
  popupPlain = false;
  const int pick = popup("Format drive (FAT32)", "Which drive?", DRIVES, 3, nullptr);
  if (pick < 1) return;
  const Drive d = pick == 1 ? DRIVE_SD : DRIVE_USB;
  const char *const sure[] = {"Cancel", d == DRIVE_SD ? "Erase the SD card" : "Erase the USB drive"};
  if (popup("ALL FILES WILL BE LOST", DRIVES[pick], sure, 2, nullptr) != 1) return;
  std::string word;
  if (!namePrompt("Type YES to format", "", "", word) || word != "YES") {
    banner(0xA000, "Not formatted", "YES was not typed");
    return;
  }
  artClear();
  beginWrite();
  message("Formatting...", "Do not unplug");
  const FsResult r = fsFormat(d);
  endWrite();
  clip.paths.clear();
  marks.clear();
  searching = false;
  space[d].valid = false;
  loadRoot(d);
  drawBrowser();
  banner(r == FS_OK ? 0x0320 : 0xA000, r == FS_OK ? "Format complete" : "Format failed",
         r == FS_OK ? DRIVES[pick] : r == FS_LIMIT ? "Too small for FAT32" : fsText(r));
}

// --------------------------------------------------------------- Tools menu
static void toolsMenu() {
  static const char *const ITEMS[] = {"Photo editor / Draw", "Calculator", "Mines", "Format drive...", "Back"};
  const Entry *e = entries.empty() ? nullptr : &entries[sel];
  const bool picture = e && e->type == E_FILE && kindOf(e->name.c_str()) == K_IMG;
  const std::string path = picture ? pathOf(*e) : "";
  std::string dir = picture ? path.substr(0, path.rfind('/')) : searching ? "" : cwd;
  if (dir.empty()) dir = storageMounted(DRIVE_SD) ? "/sd" : storageMounted(DRIVE_USB) ? "/usb" : "";
  const int c = popup("Tools", "", ITEMS, 5, nullptr);
  artClear();                        // PSRAM for the tools
  if (c == 0) {
    static const char *const OPEN[] = {"Edit this picture", "Blank canvas", "Back"};
    const int o = picture ? popup("Editor", leafOf(path), OPEN, 3, nullptr) : 1;
    if (o == 0 || o == 1) {
      editorScreen(o == 0 ? path : "", dir);
      if (!cwd.empty() && !searching) refresh(picture ? leafOf(path) : "");
    }
  } else if (c == 1) calcScreen();
  else if (c == 2) minesScreen();
  else if (c == 3) formatDialog();
}
#endif  // TOOLS_UI_H
