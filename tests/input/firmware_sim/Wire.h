// A simulated I2C bus. The MPU9250 behind it is in simulation.cpp.
#pragma once
#include "Arduino.h"

struct FakeWire {
  void begin() {}
  void setClock(long) {}
  void setWireTimeout(long, bool) {}
  void beginTransmission(byte address) { device = address; sent = 0; }
  void write(byte value) { data[sent++] = value; }
  int endTransmission();  // 0 means that the chip answered
  int requestFrom(byte address, byte count);
  int read() { return data[position++]; }

  byte device, sent, position;
  byte data[32];
};
extern FakeWire Wire;
