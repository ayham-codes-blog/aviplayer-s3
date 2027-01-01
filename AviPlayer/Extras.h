#pragma once
// Small self-contained pieces: light theme colours, pointer speed, screen-off
// input gate, settings backup text, and .srt / .lrc subtitles.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>

// Light theme: lightness is mirrored and hue kept, so every dark-theme pair
// keeps its contrast. Bright pure colours are darkened to stay readable.
static inline uint16_t lightColor(uint16_t c) {
  int r = (c >> 11) * 255 / 31, g = ((c >> 5) & 63) * 255 / 63, b = (c & 31) * 255 / 31;
  const int hi = std::max(r, std::max(g, b)), lo = std::min(r, std::min(g, b));
  const int shift = 255 - hi - lo;
  r += shift; g += shift; b += shift;
  const int luma = (r * 3 + g * 6 + b) / 10;
  if (hi - lo > 150 && luma > 110) { r = r * 9 / 20; g = g * 9 / 20; b = b * 9 / 20; }
  else if (hi - lo > 90 && luma > 85) { r = r * 3 / 4; g = g * 3 / 4; b = b * 3 / 4; }
  else if (std::min(r, std::min(g, b)) > 150) {       // pale fills: nearer white
    r += (255 - r) / 3; g += (255 - g) / 3; b += (255 - b) / 3;
  }
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// speed: 1..4 = 0.5x .. 2x. The remainder keeps slow movements from vanishing.
static inline int pointerScale(int counts, int speed, int &rem) {
  const int v = counts * speed + rem;
  rem = v % 2;
  return v / 2;
}

// Screen off: input is swallowed while dark, the first press only lights it,
// and nothing gets through until that press has been let go.
struct SleepGate {
  bool off = false, hold = false;
  void sleep() { off = true; hold = false; }
  // true = swallow this poll
  bool filter(bool pressed, bool held) {
    if (off) {
      if (pressed) { off = false; hold = true; }
      return true;
    }
    if (hold) {
      if (!held) hold = false;
      return true;
    }
    return false;
  }
};

// ---------------------------------------------------------------- backup file
// Plain text, closed by a CRC-32 of everything before the "end" line.
static inline uint32_t crc32Of(const void *data, size_t n) {
  const uint8_t *p = (const uint8_t *)data;
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
  }
  return ~c;
}

#define BACKUP_HEAD "AVPBACKUP 1\n"

struct BackupMark { std::string name; std::vector<uint8_t> blob; };
struct Backup {
  uint32_t prefs = 0;
  std::vector<BackupMark> marks;
  std::vector<std::string> list;
};

static inline void backupMark(std::string &out, const char *name, const void *blob, size_t n) {
  static const char hex[] = "0123456789abcdef";
  out += "mark ";
  out += name;
  out += ' ';
  for (size_t i = 0; i < n; i++) {
    const uint8_t v = ((const uint8_t *)blob)[i];
    out += hex[v >> 4];
    out += hex[v & 15];
  }
  out += '\n';
}
static inline void backupClose(std::string &out) {
  char end[20];
  snprintf(end, sizeof(end), "end %08lx\n", (unsigned long)crc32Of(out.data(), out.size()));
  out += end;
}

// "b" and 14 hex digits: a bookmark blob. Never "ring" or any other key.
static inline bool backupMarkName(const std::string &s) {
  return s.size() == 15 && s[0] == 'b' && s.find_first_not_of("0123456789abcdef", 1) == std::string::npos;
}

// Everything is checked before the caller changes anything.
static inline bool backupParse(const std::string &text, Backup &b) {
  const size_t end = text.rfind("\nend ");
  if (text.compare(0, strlen(BACKUP_HEAD), BACKUP_HEAD) || end == std::string::npos) return false;
  if (strtoul(text.c_str() + end + 5, nullptr, 16) != crc32Of(text.data(), end + 1)) return false;
  bool havePrefs = false;
  for (size_t a = strlen(BACKUP_HEAD), z; a <= end; a = z + 1) {
    z = text.find('\n', a);
    const std::string line = text.substr(a, z - a);
    if (!line.compare(0, 6, "prefs ")) {
      b.prefs = strtoul(line.c_str() + 6, nullptr, 16);
      havePrefs = true;
    } else if (!line.compare(0, 5, "list ")) {
      const std::string p = line.substr(5);
      if (p.size() > 500 || (p.compare(0, 4, "/sd/") && p.compare(0, 5, "/usb/"))) return false;
      b.list.push_back(p);
    } else if (!line.compare(0, 5, "mark ")) {
      if (line.size() < 21 || line[20] != ' ' || (line.size() - 21) % 2) return false;
      BackupMark m;
      m.name = line.substr(5, 15);
      if (!backupMarkName(m.name) || (line.size() - 21) / 2 > 2048) return false;
      for (size_t i = 21; i < line.size(); i += 2) {
        const char two[3] = {line[i], line[i + 1], 0};
        char *stop;
        m.blob.push_back(strtoul(two, &stop, 16));
        if (stop != two + 2) return false;
      }
      b.marks.push_back(m);
    }
  }
  return havePrefs;
}

// ------------------------------------------------------------------ subtitles
struct Cue { uint32_t from, to; std::string text; };   // '\n' between two lines

// [h:]m:s with an optional .ms or ,ms. Returns the end, or null.
static inline const char *subTime(const char *p, uint32_t &ms) {
  uint32_t part[3] = {0, 0, 0};
  int n = 0;
  for (;;) {
    if (*p < '0' || *p > '9') return nullptr;
    while (*p >= '0' && *p <= '9') part[n] = part[n] * 10 + (*p++ - '0');
    if (*p != ':' || n == 2) break;
    p++;
    n++;
  }
  if (!n) return nullptr;
  uint32_t frac = 0, scale = 100;
  if (*p == '.' || *p == ',')
    for (p++; *p >= '0' && *p <= '9'; p++, scale /= 10) frac += (*p - '0') * scale;
  const uint32_t sec = n == 2 ? part[0] * 3600 + part[1] * 60 + part[2] : part[0] * 60 + part[1];
  ms = sec * 1000 + frac;
  return p;
}

// Drops <i> and {\an8} style tags, and outer blanks.
static inline std::string subClean(const std::string &s) {
  std::string out;
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '<' || (s[i] == '{' && i + 1 < s.size() && s[i + 1] == '\\')) {
      const size_t z = s.find(s[i] == '<' ? '>' : '}', i + 1);
      if (z != std::string::npos) { i = z; continue; }
    }
    out += s[i] == '\t' ? ' ' : s[i];
  }
  const size_t a = out.find_first_not_of(' '), z = out.find_last_not_of(' ');
  return a == std::string::npos ? "" : out.substr(a, z - a + 1);
}

// SRT, or LRC when `lrc`. UTF-8. Cues come back sorted by start.
static inline void subParse(const std::string &text, bool lrc, std::vector<Cue> &out, size_t limit = 3000) {
  out.clear();
  long offset = 0;
  bool open = false;                 // SRT: lines still belong to the last cue
  for (size_t a = text.compare(0, 3, "\xEF\xBB\xBF") ? 0 : 3, z; a < text.size(); a = z + 1) {
    z = text.find('\n', a);
    if (z == std::string::npos) z = text.size();
    std::string line = text.substr(a, z - a);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (lrc) {
      std::vector<uint32_t> at;
      const char *p = line.c_str();
      while (*p == '[') {
        uint32_t ms;
        const char *q = subTime(p + 1, ms);
        if (!q || *q != ']') break;
        at.push_back(ms);
        p = q + 1;
      }
      if (!strncmp(p, "[offset:", 8)) offset = atol(p + 8);
      const std::string words = subClean(p);
      for (uint32_t ms : at)                           // empty words end a line
        if (out.size() < limit) out.push_back({ms, 0, words.substr(0, 240)});
    } else if (line.find("-->") != std::string::npos) {
      uint32_t from, to;
      const char *q = subTime(line.c_str(), from);
      open = false;
      if (!q) continue;
      q = line.c_str() + line.find("-->") + 3;
      while (*q == ' ') q++;
      if (!subTime(q, to) || to <= from || out.size() >= limit) continue;
      out.push_back({from, to, ""});
      open = true;
    } else if (subClean(line).empty()) {
      open = false;
    } else if (open && out.back().text.size() < 240) {
      std::string &t = out.back().text;
      if (!t.empty()) t += t.find('\n') == std::string::npos ? '\n' : ' ';
      t += subClean(line).substr(0, 240);
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const Cue &x, const Cue &y) { return x.from < y.from; });
  if (!lrc) return;
  for (size_t i = 0; i < out.size(); i++) {            // positive offset = earlier
    const long v = (long)out[i].from - offset;
    out[i].from = v < 0 ? 0 : v;
  }
  for (size_t i = 0; i < out.size(); i++)
    out[i].to = i + 1 < out.size() ? out[i + 1].from : out[i].from + 10000;
}

// The cue showing at `ms`, or -1. The latest one started wins.
static inline int subAt(const std::vector<Cue> &c, uint32_t ms) {
  size_t lo = 0, hi = c.size();
  while (lo < hi) {
    const size_t mid = (lo + hi) / 2;
    if (c[mid].from <= ms) lo = mid + 1;
    else hi = mid;
  }
  for (int i = (int)lo - 1; i >= 0 && i >= (int)lo - 4; i--)
    if (ms < c[i].to) return c[i].text.empty() ? -1 : i;
  return -1;
}
