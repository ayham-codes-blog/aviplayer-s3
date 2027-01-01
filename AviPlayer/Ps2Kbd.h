#pragma once
// Receive-only PS/2 keyboard driver (scan code set 2), English and Arabic.
//
// The two ports use GPIO 1/2 and 5/6. The lines are never driven, so there are
// no lock LEDs, and nothing here can block: with no keyboard it is just idle.
// The port named by PS2_MOUSE_PORT belongs to Ps2Mouse.h and is not listened
// to, unless that driver finds a keyboard there and hands it back.
// Which pin of a pair is the clock is found by itself. Both orientations listen
// on their own falling edge; in the wrong one the sampled "start bit" is the
// clock while it is high, so it never begins a frame.
#include <Arduino.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "PinsStorage.h"

// ---- wiring: two PS/2 ports, inputs only ----
#define PS2_A_CLK   1
#define PS2_A_DATA  2
#define PS2_B_CLK   5
#define PS2_B_DATA  6
// A port wired the other way round (data/clock swapped) is detected as well.

enum {
  K2_NONE, K2_CHAR, K2_UP, K2_DOWN, K2_LEFT, K2_RIGHT, K2_ENTER, K2_ESC, K2_BKSP, K2_DEL,
  K2_HOME, K2_END, K2_PGUP, K2_PGDN, K2_TAB, K2_F2, K2_F3, K2_LANG
};
struct Ps2Event {
  uint8_t key;
  bool repeat;                       // typematic repeat of a key still held
  char text[8];                      // K2_CHAR: UTF-8 (one or two codepoints)
};

static bool ps2Arabic = false;       // typing layout, shared with the on-screen keys
static bool ps2MenuAsked = false;    // Ctrl+Alt+Esc or F10 was pressed
static bool ps2ScreenAsked = false;  // F9: screen off
static uint32_t ps2SettingsAt = 0;   // when F8 (settings) was last pressed, 0 = used

struct Ps2Line {
  uint8_t clk, data, port;
  volatile uint8_t bits;
  volatile uint16_t shift;
  volatile uint32_t last;
};
static Ps2Line ps2Line[4] = {
    {PS2_A_CLK, PS2_A_DATA, 0, 0, 0, 0}, {PS2_A_DATA, PS2_A_CLK, 0, 0, 0, 0},
    {PS2_B_CLK, PS2_B_DATA, 1, 0, 0, 0}, {PS2_B_DATA, PS2_B_CLK, 1, 0, 0, 0}};
static volatile uint8_t ps2Buf[64];
static volatile uint8_t ps2Head = 0, ps2Tail = 0;
static volatile bool ps2Lost = false;                // a byte found the queue full
static volatile bool ps2Heard[2] = {false, false};   // a valid byte arrived on this port
static uint32_t ps2LowSince[2] = {0, 0};
static uint8_t ps2Down[64];                          // held keys; bit 8 = E0 prefix
static bool ps2Break = false, ps2Ext = false, ps2Caps = false;
static uint8_t ps2Skip = 0;

static void IRAM_ATTR ps2Isr(void *arg) {
  Ps2Line &l = *(Ps2Line *)arg;
  const uint32_t now = micros();
  const uint32_t bit = (REG_READ(GPIO_IN_REG) >> l.data) & 1;
  if (now - l.last > 250) l.bits = 0;                // lost clocks: start over
  l.last = now;
  if (l.bits == 0) {                                 // start bit is low
    if (!bit) { l.bits = 1; l.shift = 0; }
    return;
  }
  if (l.bits <= 9) {                                 // 8 data bits and parity
    l.shift = l.shift | (bit << (l.bits - 1));
    l.bits = l.bits + 1;
    return;
  }
  uint32_t p = l.shift;                              // stop bit: check odd parity
  p ^= p >> 8;
  p ^= p >> 4;
  p ^= p >> 2;
  p ^= p >> 1;
  const uint8_t next = (ps2Head + 1) & 63;
  if (bit && (p & 1)) {
    if (next != ps2Tail) {
      ps2Buf[ps2Head] = l.shift & 0xFF;
      ps2Head = next;
      ps2Heard[l.port] = true;
    } else {
      ps2Lost = true;
    }
  }
  l.bits = 0;
}

static void ps2Listen(int port) {
  for (Ps2Line &l : ps2Line)
    if (l.port == port) pinMode(l.clk, INPUT);       // external resistors set the level
  for (Ps2Line &l : ps2Line)
    if (l.port == port) attachInterruptArg(l.clk, ps2Isr, &l, FALLING);
}

static void ps2Begin() {
  for (int port = 0; port < 2; port++)
    if (port != PS2_MOUSE_PORT) ps2Listen(port);
}

// True once a keyboard has sent something and is still plugged in. With the
// 22k pull-downs, an unplugged port reads low on both lines.
static bool ps2Present() {
  bool any = false;
  for (int i = 0; i < 2; i++) {
    const Ps2Line &l = ps2Line[i * 2];
    if (digitalRead(l.clk) || digitalRead(l.data)) ps2LowSince[i] = 0;
    else if (!ps2LowSince[i]) ps2LowSince[i] = millis() | 1;
    else if (millis() - ps2LowSince[i] > 500) ps2Heard[i] = false;
    any |= ps2Heard[i];
  }
  if (!any) {                        // forget keys held at the moment of unplugging
    memset(ps2Down, 0, sizeof(ps2Down));
    ps2Break = ps2Ext = false;
    ps2Skip = 0;
  }
  return any;
}

static bool ps2Pending() { return ps2Head != ps2Tail; }
static bool ps2AnyHeld() {
  for (uint8_t v : ps2Down)
    if (v) return true;
  return false;
}

static bool ps2Held(int code) { return ps2Down[code >> 3] & (1 << (code & 7)); }

struct Ps2Map { uint8_t code; char en, shifted; const char *ar, *arShifted; };
static const Ps2Map PS2_MAP[] = {
    {0x0E, '`', '~', "ذ", "ّ"},   {0x16, '1', '!', "1", "!"},   {0x1E, '2', '@', "2", "@"},
    {0x26, '3', '#', "3", "#"},   {0x25, '4', '$', "4", "$"},   {0x2E, '5', '%', "5", "%"},
    {0x36, '6', '^', "6", "^"},   {0x3D, '7', '&', "7", "&"},   {0x3E, '8', '*', "8", "*"},
    {0x46, '9', '(', "9", ")"},   {0x45, '0', ')', "0", "("},   {0x4E, '-', '_', "-", "_"},
    {0x55, '=', '+', "=", "+"},   {0x15, 'q', 'Q', "ض", "َ"},   {0x1D, 'w', 'W', "ص", "ً"},
    {0x24, 'e', 'E', "ث", "ُ"},   {0x2D, 'r', 'R', "ق", "ٌ"},   {0x2C, 't', 'T', "ف", "لإ"},
    {0x35, 'y', 'Y', "غ", "إ"},   {0x3C, 'u', 'U', "ع", "‘"},   {0x43, 'i', 'I', "ه", "÷"},
    {0x44, 'o', 'O', "خ", "×"},   {0x4D, 'p', 'P', "ح", "؛"},   {0x54, '[', '{', "ج", "<"},
    {0x5B, ']', '}', "د", ">"},   {0x5D, '\\', '|', "\\", "|"}, {0x1C, 'a', 'A', "ش", "ِ"},
    {0x1B, 's', 'S', "س", "ٍ"},   {0x23, 'd', 'D', "ي", "]"},   {0x2B, 'f', 'F', "ب", "["},
    {0x34, 'g', 'G', "ل", "لأ"},  {0x33, 'h', 'H', "ا", "أ"},   {0x3B, 'j', 'J', "ت", "ـ"},
    {0x42, 'k', 'K', "ن", "،"},   {0x4B, 'l', 'L', "م", "/"},   {0x4C, ';', ':', "ك", ":"},
    {0x52, '\'', '"', "ط", "\""}, {0x1A, 'z', 'Z', "ئ", "~"},   {0x22, 'x', 'X', "ء", "ْ"},
    {0x21, 'c', 'C', "ؤ", "}"},   {0x2A, 'v', 'V', "ر", "{"},   {0x32, 'b', 'B', "لا", "لآ"},
    {0x31, 'n', 'N', "ى", "آ"},   {0x3A, 'm', 'M', "ة", "’"},   {0x41, ',', '<', "و", ","},
    {0x61, '\\', '|', "\\", "|"},  // extra key left of Z on 102-key boards
    {0x49, '.', '>', "ز", "."},   {0x4A, '/', '?', "ظ", "؟"},   {0x29, ' ', ' ', " ", " "},
    // keypad
    {0x70, '0', '0', "0", "0"},   {0x69, '1', '1', "1", "1"},   {0x72, '2', '2', "2", "2"},
    {0x7A, '3', '3', "3", "3"},   {0x6B, '4', '4', "4", "4"},   {0x73, '5', '5', "5", "5"},
    {0x74, '6', '6', "6", "6"},   {0x6C, '7', '7', "7", "7"},   {0x75, '8', '8', "8", "8"},
    {0x7D, '9', '9', "9", "9"},   {0x71, '.', '.', ".", "."},   {0x79, '+', '+', "+", "+"},
    {0x7B, '-', '-', "-", "-"},   {0x7C, '*', '*', "*", "*"}};

// Returns the next key press, if any. Releases are absorbed here.
static bool ps2Next(Ps2Event &e) {
  while (ps2Tail != ps2Head) {
    const uint8_t b = ps2Buf[ps2Tail];
    ps2Tail = (ps2Tail + 1) & 63;
    if (ps2Skip) { ps2Skip--; continue; }
    if (b == 0xE1) { ps2Skip = 7; continue; }        // Pause key
    if (b == 0xE0) { ps2Ext = true; continue; }
    if (b == 0xF0) { ps2Break = true; continue; }
    if (b >= 0x84) { ps2Ext = ps2Break = false; continue; }   // self-test and replies
    const bool ext = ps2Ext, release = ps2Break;
    ps2Ext = ps2Break = false;
    const int code = b | (ext ? 0x100 : 0);
    if (release) { ps2Down[code >> 3] &= ~(1 << (code & 7)); continue; }
    e = {};
    e.repeat = ps2Held(code);
    ps2Down[code >> 3] |= 1 << (code & 7);
    const bool shift = ps2Held(0x12) || ps2Held(0x59);
    const bool alt = ps2Held(0x11) || ps2Held(0x111);
    const bool ctrl = ps2Held(0x14) || ps2Held(0x114);
        if (!ext && (b == 0x09 || (b == 0x76 && ctrl && alt))) {   // F10, Ctrl+Alt+Esc
      if (!e.repeat) ps2MenuAsked = true;          // handled by the sketch
      continue;
    }
    if (!ext && (b == 0x01 || b == 0x0A)) {          // F9, F8
      if (!e.repeat) {
        if (b == 0x01) ps2ScreenAsked = true;
        else ps2SettingsAt = millis() | 1;
      }
      continue;
    }
      continue;
          }
    const bool isShift = !ext && (b == 0x12 || b == 0x59), isAlt = b == 0x11;
    if (isShift || isAlt) {                          // Alt+Shift switches language
      if (!e.repeat && ((isShift && alt) || (isAlt && shift))) {
        ps2Arabic = !ps2Arabic;
        e.key = K2_LANG;
        return true;
      }
      continue;
    }
    if (!ext && b == 0x58) { if (!e.repeat) ps2Caps = !ps2Caps; continue; }
    if (!ext && (b == 0x07 || b == 0x7E)) {          // F12, Scroll Lock
      if (e.repeat) continue;
      ps2Arabic = !ps2Arabic;
      e.key = K2_LANG;
      return true;
    }
    if (b == 0x5A) e.key = K2_ENTER;
    else if (ext) {
      e.key = b == 0x75 ? K2_UP : b == 0x72 ? K2_DOWN : b == 0x6B ? K2_LEFT
            : b == 0x74 ? K2_RIGHT : b == 0x71 ? K2_DEL : b == 0x6C ? K2_HOME
            : b == 0x69 ? K2_END : b == 0x7D ? K2_PGUP : b == 0x7A ? K2_PGDN
            : b == 0x2F ? K2_TAB : K2_NONE;
      if (b == 0x4A) { e.key = K2_CHAR; e.text[0] = '/'; }   // keypad /
    } else {
      e.key = b == 0x76 ? K2_ESC : b == 0x66 ? K2_BKSP : b == 0x0D || b == 0x05 ? K2_TAB
            : b == 0x06 ? K2_F2 : b == 0x04 ? K2_F3 : K2_NONE;
      for (const Ps2Map &m : PS2_MAP) {
        if (m.code != b) continue;
        const bool letter = m.en >= 'a' && m.en <= 'z';
        if (ps2Arabic) {
          strncpy(e.text, shift ? m.arShifted : m.ar, sizeof(e.text) - 1);
        } else {
          e.text[0] = shift != (letter && ps2Caps) ? m.shifted : m.en;
        }
        e.key = K2_CHAR;
        break;
      }
    }
    if (e.key != K2_NONE) return true;
  }
  if (ps2Lost) {                     // the lost byte may have been a release:
    ps2Lost = false;                 // forget held keys so none repeats for ever
    memset(ps2Down, 0, sizeof(ps2Down));
    ps2Break = ps2Ext = false;
    ps2Skip = 0;
  }
  return false;
}
