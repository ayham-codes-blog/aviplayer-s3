// Bit-banged PlayStation 1 controller (digital or analog mode).
#pragma once
#include <Arduino.h>
#include "PinsStorage.h"

enum : uint16_t {
  PAD_SELECT = 1 << 0,  PAD_L3 = 1 << 1,     PAD_R3 = 1 << 2,
  PAD_START = 1 << 3,  PAD_UP = 1 << 4,    PAD_RIGHT = 1 << 5,
  PAD_DOWN = 1 << 6,    PAD_LEFT = 1 << 7,   PAD_L2 = 1 << 8,    PAD_R2 = 1 << 9,
  PAD_L1 = 1 << 10,     PAD_R1 = 1 << 11,    PAD_TRIANGLE = 1 << 12,
  PAD_CIRCLE = 1 << 13, PAD_CROSS = 1 << 14, PAD_SQUARE = 1 << 15
};

inline void padBegin() {
  pinMode(PAD_DAT, INPUT_PULLUP);      // open drain on the controller side
  pinMode(PAD_CMD, OUTPUT);
  pinMode(PAD_ATT, OUTPUT);
  pinMode(PAD_CLK, OUTPUT);
  digitalWrite(PAD_CMD, HIGH);
  digitalWrite(PAD_ATT, HIGH);
  digitalWrite(PAD_CLK, HIGH);
}

// One byte, LSB first: change on the falling edge, sample on the rising edge.
inline uint8_t padByte(uint8_t out) {
  uint8_t in = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(PAD_CLK, LOW);
    digitalWrite(PAD_CMD, (out >> i) & 1);
    delayMicroseconds(4);
    digitalWrite(PAD_CLK, HIGH);
    if (digitalRead(PAD_DAT)) in |= 1 << i;
    delayMicroseconds(4);
  }
  delayMicroseconds(12);               // stands in for the unwired ACK line
  return in;
}

// Bit set = button held. 0 if no controller answers. In DualShock analog
// modes the left stick is folded into the D-pad bits.
inline uint16_t padRead() {
  digitalWrite(PAD_ATT, LOW);
  delayMicroseconds(16);
  padByte(0x01);                       // byte 0
  uint8_t id = padByte(0x42);          // byte 1: 0x41, 0x73 or 0x79
  uint8_t ready = padByte(0x00);       // byte 2: 0x5A
  uint8_t lo = padByte(0x00);          // byte 3: Select..Left, active low
  uint8_t hi = padByte(0x00);          // byte 4: L2..Square, active low
  bool analog = id == 0x73 || id == 0x79;
  uint8_t lx = 128, ly = 128;
  if (analog) {
    padByte(0x00);                     // byte 5: RX
    padByte(0x00);                     // byte 6: RY
    lx = padByte(0x00);                // byte 7
    ly = padByte(0x00);                // byte 8
  }
  digitalWrite(PAD_ATT, HIGH);
  digitalWrite(PAD_CMD, HIGH);
  if (ready != 0x5A || (id != 0x41 && !analog)) return 0;
  uint16_t held = (uint16_t)~(lo | (hi << 8));

  // Only the axis pushed furthest counts, so seeking never nudges the volume.
  if (abs((int)lx - 128) >= abs((int)ly - 128)) {
    if (lx < 64) held |= PAD_LEFT;
    if (lx > 192) held |= PAD_RIGHT;
  } else {
    if (ly < 64) held |= PAD_UP;
    if (ly > 192) held |= PAD_DOWN;
  }
  return held;
}
