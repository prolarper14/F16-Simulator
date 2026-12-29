// Just enough of the Arduino library to run joystick.ino on a PC.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

typedef uint8_t byte;
struct __FlashStringHelper;
#define F(text) reinterpret_cast<const __FlashStringHelper*>(text)
#define PSTR(text) text
#define snprintf_P snprintf
#define RAD_TO_DEG 57.295779513082320876
#define DEG_TO_RAD 0.017453292519943295
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min(a, b) ((a) < (b) ? (a) : (b))

void passTime(double seconds);
unsigned long micros();
inline unsigned long millis() { return micros() / 1000; }
inline void delay(unsigned long ms) { passTime(ms / 1000.0); }

inline char* dtostrf(double value, int width, int decimals, char* text)
{
  sprintf(text, "%*.*f", width, decimals, value);
  return text;
}

struct FakeSerial {
  void begin(long) {}
  int read() { return -1; }
  int availableForWrite() { return 63; }
  void write(const char* data, int length) { fwrite(data, 1, length, stdout); }
  void print(const __FlashStringHelper* text) { fputs((const char*)text, stdout); }
  void print(double value) { printf("%.2f", value); }
  template <class T> void println(T value) { print(value); fputs("\r\n", stdout); }
};
extern FakeSerial Serial;
