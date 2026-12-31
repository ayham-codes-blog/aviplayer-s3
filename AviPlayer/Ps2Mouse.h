#pragma once
// PS/2 wheel mouse on ONE port (PS2_MOUSE_PORT in PinsStorage.h), adapted from
// Boot_Menu/ps2.h without its keyboard and LED code.
//
// A mouse stays silent until the host enables it, so these two pins are driven
// open-drain (never driven high). Nothing is sent unless both lines idle high,
// which an empty port (22k pull-downs) does not. If a keyboard answers, the
// port is handed back and never written to again. Nothing here waits: one call
// to ps2mPoll() advances the setup by whatever has arrived.
#include <Arduino.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "PinsStorage.h"

struct MouseEvent {
  int16_t dx, dy;                    // screen direction: +dy is down
  int8_t wheel;                      // +1 = scroll down
  uint8_t buttons;                   // bit0 left, bit1 right, bit2 middle
};

// ----------------------------------------------- cursor box, wheel, seek bar
#define CUR_W 10                     // arrow, and the patch saved under it
#define CUR_H 12
#define MS_SPIKE 64                  // largest believable counts in one packet
struct CurRect { int x, y, w, h; };  // patch and arrow rows are `w` pixels apart

static inline CurRect curRectAt(int x, int y, int sw, int sh) {
  x = x < 0 ? 0 : x >= sw ? sw - 1 : x;
  y = y < 0 ? 0 : y >= sh ? sh - 1 : y;
  return {x, y, sw - x < CUR_W ? sw - x : CUR_W, sh - y < CUR_H ? sh - y : CUR_H};
}
static inline void curGrab(uint16_t *patch, const uint16_t *screen, int sw, const CurRect &r) {
  for (int row = 0; row < r.h; row++)
    memcpy(patch + row * r.w, screen + (size_t)(r.y + row) * sw + r.x, r.w * 2);
}
static inline int wheelStep(int sel, int wheel, int rows, int n) {
  const int to = sel + wheel * rows;
  return n <= 0 || to < 0 ? 0 : to >= n ? n - 1 : to;
}
// The 3 px progress bar and the knobs around it, not the text above.
static inline bool onSeekBar(int x, int y, int sh) {
  return x >= 4 && x <= 315 && y >= sh - 9 && y < sh;
}

// Second left press close to the first, in time and place.
struct DoubleClick {
  uint32_t at = 0;
  int x = 0, y = 0;
  bool press(int px, int py, uint32_t ms) {
    if (at && ms - at <= 450 && px - x <= 6 && x - px <= 6 && py - y <= 6 && y - py <= 6) {
      at = 0;
      return true;
    }
    at = ms | 1;
    x = px;
    y = py;
    return false;
  }
  void cancel() { at = 0; }
};

// ------------------------------------------------------------- packet parser
struct Ps2MouseParser {
  uint8_t id = 0;                    // 3 or 4: wheel mouse, 4-byte packets
  bool selfTest = false;             // 0xAA arrived after a quiet line
  uint8_t n = 0, last = 0, pkt[4] = {};
  bool hunting = false;              // wait for a pause before the next packet
  uint32_t at = 0;                   // time of the previous byte, us

  void lost() { n = 0; last = 0; hunting = true; }

  // 0: nothing yet, 1: `e` is a packet, 2: the mouse was plugged in again
  int feed(uint8_t b, uint32_t us, MouseEvent &e) {
    const uint32_t gap = us - at;
    at = us;
    if (n && gap > 5000) lost();                     // stale partial packet
    const uint8_t prev = last;
    last = b;
    if (!n) {
      // A plugged-in mouse reports AA 00 out of silence. Inside a stream the
      // same two bytes are only the remains of a broken packet.
      if (selfTest && prev == 0xAA && b == 0x00 && gap < 100000) { selfTest = false; return 2; }
      selfTest = b == 0xAA && gap > 100000;
      if (hunting && gap < 3000) return 0;
      if ((b & 0xC8) != 0x08) { hunting = true; return 0; }   // bit 3 set, no overflow
      hunting = false;
    }
    pkt[n++] = b;
    if (n < (id ? 4 : 3)) return 0;
    n = 0;
    last = 0;
    // A shifted stream shows up as an impossible fourth byte: drop, resync.
    if ((id == 3 && ((int8_t)pkt[3] < -8 || (int8_t)pkt[3] > 7)) || (id == 4 && (pkt[3] & 0xC0))) {
      lost();
      return 0;
    }
    e.buttons = pkt[0] & 7;
    e.dx = (int)pkt[1] - ((pkt[0] & 0x10) ? 256 : 0);
    e.dy = -((int)pkt[2] - ((pkt[0] & 0x20) ? 256 : 0));
    e.dx = constrain(e.dx, -MS_SPIKE, MS_SPIKE);
    e.dy = constrain(e.dy, -MS_SPIKE, MS_SPIKE);
    int z = 0;
    if (id == 4) z = ((pkt[3] & 0x0F) ^ 8) - 8;      // low nibble, signed
    else if (id == 3) z = (int8_t)pkt[3];
    e.wheel = z > 0 ? 1 : z < 0 ? -1 : 0;
    return 1;
  }
};

// ------------------------------------------------------------- cursor motion
// Counts to half pixels: 0.5 px per count when slow, towards 1 px when fast.
static inline int ps2mAccel(int d) {
  const int a = d < 0 ? -d : d;
  const int h = a + (a > 4 ? a - 4 : 0);
  return d < 0 ? -h : h;
}
// pos is in half pixels and stays on 0 .. limit-1.
static inline void ps2mMove(int &pos, int d, int limit) {
  pos += ps2mAccel(d);
  if (pos < 0) pos = 0;
  if (pos > (limit - 1) * 2) pos = (limit - 1) * 2;
}

// ------------------------------------------------------------------ the bus
static volatile uint8_t msQ[256];
static volatile uint32_t msQus[256];
static volatile uint8_t msHead = 0, msTail = 0;
static volatile bool msLost = false, msTxOn = false, msInhibit = false;
static volatile uint8_t msTxByte = 0, msTxPar = 0, msBit = 0;
static volatile uint16_t msShift = 0;
static volatile uint32_t msLast = 0;
static uint8_t msClk = 2, msData = 1;

static inline void IRAM_ATTR msSet(uint8_t pin, bool high) {
  REG_WRITE(high ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << pin);
}

static void IRAM_ATTR msIsr(void *) {
  if (msInhibit) return;
  const uint32_t in = REG_READ(GPIO_IN_REG);
  if ((in >> msClk) & 1) return;                     // spike
  const uint32_t now = micros(), gap = now - msLast;
  if (gap < 20) return;                              // ringing
  msLast = now;
  if (msTxOn) {                                      // the device clocks our byte out
    const uint8_t n = msBit + 1;
    msBit = n;
    if (n <= 8) msSet(msData, (msTxByte >> (n - 1)) & 1);
    else if (n == 9) msSet(msData, msTxPar);
    else if (n == 10) msSet(msData, true);
    else { msTxOn = false; msBit = 0; }              // its ACK clock
    return;
  }
  if (msBit && gap > 250) { msLost = true; msBit = 0; }
  const uint32_t d = (in >> msData) & 1;
  if (msBit == 0) {
    if (!d) { msShift = 0; msBit = 1; }              // start bit
  } else if (msBit <= 9) {                           // 8 data bits and parity
    msShift = msShift | (d << (msBit - 1));
    msBit = msBit + 1;
  } else {                                           // stop bit: check odd parity
    uint32_t p = msShift;
    p ^= p >> 8;
    p ^= p >> 4;
    p ^= p >> 2;
    p ^= p >> 1;
    const uint8_t next = msHead + 1;
    if (d && (p & 1) && next != msTail) {
      msQ[msHead] = msShift & 0xFF;
      msQus[msHead] = now;
      msHead = next;
    } else {
      msLost = true;
    }
    msBit = 0;
  }
}

// --------------------------------------------------------------- setup steps
enum { MS_OFF, MS_WAIT, MS_INIT, MS_RUN };
// identify, reset, IntelliMouse knock (200,100,80), read ID, 60 reports/s, enable
static const uint8_t MS_SCRIPT[] = {0xF2, 0xFF, 0xF3, 200, 0xF3, 100, 0xF3, 80, 0xF2, 0xF3, 60, 0xF4};
static uint8_t msState = MS_OFF, msStep = 0, msPhase = 0;
static uint32_t msAt = 0, msWaitMs = 0, msRetry = 0, msIdle = 0, msLow = 0, msPolled = 0;
static uint8_t msLowCount = 0;
static bool msFoundKeyboard = false;
static Ps2MouseParser msParser;

static void msSend(uint8_t b) {
  msInhibit = true;
  msSet(msClk, false);                               // hold the device off
  delayMicroseconds(120);
  msTail = msHead;
  msLost = false;
  msSet(msData, false);                              // request to send
  uint8_t p = b;
  p ^= p >> 4;
  p ^= p >> 2;
  p ^= p >> 1;
  msTxByte = b;
  msTxPar = !(p & 1);
  msBit = 0;
  msLast = micros() - 1000;
  msTxOn = true;
  msInhibit = false;
  msSet(msClk, true);
  msAt = millis();
  msWaitMs = 100;
  msPhase = 0;
}

static void msRelease() {
  detachInterrupt(msClk);
  pinMode(msClk, INPUT);
  pinMode(msData, INPUT);
  msTxOn = false;
}

static void msFail() {
  msRelease();
  msState = MS_WAIT;
  msRetry = millis() + 3000;
  msIdle = msLow = 0;
}

static void msPins() {               // port A: DATA 1, CLK 2; port B: DATA 5, CLK 6
  msData = PS2_MOUSE_PORT > 0 ? 5 : 1;
  msClk = PS2_MOUSE_PORT > 0 ? 6 : 2;
}

static void msStart() {
  msPins();
  msSet(msClk, true);                                // released before driving
  msSet(msData, true);
  pinMode(msClk, OUTPUT_OPEN_DRAIN);
  pinMode(msData, OUTPUT_OPEN_DRAIN);
  msBit = 0;
  msHead = msTail = 0;
  attachInterruptArg(msClk, msIsr, nullptr, FALLING);
  msState = MS_INIT;
  msStep = 0;
  msSend(MS_SCRIPT[0]);
}

static void ps2mBegin() {
  if (PS2_MOUSE_PORT < 0) return;
  msPins();
  pinMode(msClk, INPUT);
  pinMode(msData, INPUT);
  msState = MS_WAIT;
}

static bool ps2mAlive() { return msState == MS_RUN; }

static void msNextStep() {
  if (++msStep < sizeof(MS_SCRIPT)) msSend(MS_SCRIPT[msStep]);
  else {
    msParser.n = msParser.last = 0;
    msParser.hunting = false;
    msState = MS_RUN;
    msLowCount = 0;
  }
}

static void msReply(uint8_t b) {
  const uint8_t cmd = MS_SCRIPT[msStep];
  if (msPhase == 0) {                                // waiting for the ACK
    if (b != 0xFA) return;                           // stray movement bytes
    if (cmd == 0xFF) { msPhase = 1; msAt = millis(); msWaitMs = 1500; }
    else if (cmd == 0xF2) { msPhase = 1; msAt = millis(); }
    else msNextStep();
  } else if (cmd == 0xFF) {                          // self-test passed, then ID 0
    if (msPhase == 1 && b == 0xAA) { msPhase = 2; msAt = millis(); msWaitMs = 200; }
    else if (msPhase == 2) msNextStep();
  } else {                                           // the ID asked for
    if (msStep == 0 && (b == 0xAB || b == 0xAC)) {   // a keyboard: hands off
      msRelease();
      msState = MS_OFF;
      msFoundKeyboard = true;
      return;
    }
    msParser.id = b == 3 || b == 4 ? b : 0;
    msNextStep();
  }
}

// Call often from one task. true: `e` holds one movement / button packet.
static bool ps2mPoll(MouseEvent &e) {
  if (msState == MS_OFF) return false;
  const uint32_t now = millis();
  if (msState == MS_WAIT) {                          // a mouse pulls both lines up
    if (!digitalRead(msClk) || !digitalRead(msData)) msIdle = 0;
    else if (!msIdle) msIdle = now | 1;
    else if (now - msIdle > 500 && (int32_t)(now - msRetry) >= 0) msStart();
    return false;
  }
  if (msState == MS_RUN) {                           // unplugged: both lines low
    // Six samples in a row, 100 ms apart. A stalled caller or a waiting byte
    // starts the count again.
    if (now - msPolled > 300 || msHead != msTail || digitalRead(msClk) || digitalRead(msData)) {
      msLowCount = 0;
    } else if (!msLowCount || now - msLow >= 100) {
      msLow = now;
      if (++msLowCount >= 6) { msFail(); return false; }
    }
    msPolled = now;
  }
  while (msTail != msHead && !msTxOn) {
    const uint8_t t = msTail, b = msQ[t];
    const uint32_t us = msQus[t];
    msTail = t + 1;
    if (msState == MS_INIT) {
      msReply(b);
      if (msState == MS_OFF) return false;
      continue;
    }
    if (msLost) { msLost = false; msParser.lost(); }
    const int r = msParser.feed(b, us, e);
    if (r == 1) return true;
    if (r == 2) { msRelease(); msState = MS_WAIT; msRetry = now; msIdle = 0; return false; }
  }
  if (msState == MS_INIT && millis() - msAt > (msTxOn ? 40u : msWaitMs)) msFail();
  return false;
}
