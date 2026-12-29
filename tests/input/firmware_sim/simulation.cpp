// Runs the real joystick.ino against a simulated MPU9250 and prints what it sends.
// Used by tests/input/test_firmware.py, which also explains the settings.
//
// The stick stays level until 4 s, tilts to +30 deg roll and +10 deg pitch by
// 5 s, waits, then tilts back to level between 9 s and 10 s. It faces east.

#include "Wire.h"
#include "sketch.cpp"

FakeSerial Serial;
FakeWire Wire;

// Settings from the command line, in this order.
double unplugAt, replugAt;  // the chip has no power in between
double glitchAt;            // power lost too briefly for any read to fail
int firstFailedWrite;       // counted from 0 after replugAt or glitchAt
int failedWrites;           // how many in a row
bool hasCompass;

double timeS = 0.0;
bool glitched = false;
int writesSinceTrouble = 0;
byte registers[128];  // of the MPU9250; all zero after a power loss
byte compassMode = 0;

void losePower()
{
  memset(registers, 0, sizeof(registers));
  compassMode = 0;
  writesSinceTrouble = 0;
}

bool hasPower() { return timeS < unplugAt || timeS >= replugAt; }

void passTime(double seconds)
{
  timeS += seconds;
  if (!glitched && timeS >= glitchAt) {
    glitched = true;
    losePower();
  }
  if (!hasPower()) {
    losePower();
  }
  if (timeS > 11.0) {
    exit(0);  // also ends the sketch's endless error loop
  }
}

unsigned long micros()
{
  passTime(0.00001);
  return (unsigned long)(timeS * 1e6);
}

double tiltFraction(double t)
{
  return constrain(t - 4.0, 0.0, 1.0) - constrain(t - 9.0, 0.0, 1.0);
}

int FakeWire::endTransmission()
{
  passTime(0.0001);
  if (!hasPower() || (device == AK8963 && !hasCompass)) {
    return 2;
  }
  if (sent == 2) {  // a register number and a value, so this is a write
    const bool troubled = timeS >= replugAt || glitched;
    const int number = troubled ? writesSinceTrouble++ : -1;
    if (number >= firstFailedWrite && number < firstFailedWrite + failedWrites) {
      return 2;
    }
    if (device == AK8963) {
      compassMode = data[1];
    } else {
      registers[data[0]] = data[1];
    }
  }
  return 0;
}

void put(byte* place, double value, bool lowByteFirst = false)
{
  const int16_t whole = lround(constrain(value, -32768.0, 32767.0));
  place[lowByteFirst ? 1 : 0] = (uint16_t)whole >> 8;
  place[lowByteFirst ? 0 : 1] = whole & 0xFF;
}

int FakeWire::requestFrom(byte address, byte count)
{
  const byte reg = data[0];
  memset(data, 0, sizeof(data));
  position = 0;
  passTime(0.0003);
  if (!hasPower()) {
    return 0;
  }

  // True motion. Body axes: x forward, y right, z down.
  const double roll = 30 * DEG_TO_RAD * tiltFraction(timeS);
  const double pitch = 10 * DEG_TO_RAD * tiltFraction(timeS);
  const double rising = (tiltFraction(timeS + 1e-4) - tiltFraction(timeS)) / 1e-4;
  const double sr = sin(roll), cr = cos(roll), sp = sin(pitch), cp = cos(pitch);

  if (address == MPU9250 && reg == 0x3B) {
    // The chip's own axes are forward, left, up. A resting accelerometer
    // reads 1 g upwards.
    const double perG = 16384.0 / (1 << (registers[0x1C] >> 3));
    put(data + 0, sp * perG);
    put(data + 2, sr * cp * perG);
    put(data + 4, cr * cp * perG);
    const double perDegS = 32768.0 / (250 << (registers[0x1B] >> 3));
    put(data + 8, 30 * rising * perDegS);
    put(data + 10, -10 * rising * cr * perDegS);
    put(data + 12, 10 * rising * sr * perDegS);
  } else if (address == MPU9250) {
    memcpy(data, registers + reg, count);
  } else if (reg == 0x00) {
    data[0] = 0x48;  // the compass's name
  } else if (reg == 0x10) {
    memset(data, 128, 3);  // factory correction of exactly 1
  } else if (compassMode == 0x16) {
    // Earth's field, facing east: 20 microtesla to the left (north), 45 down.
    const double x = -sp * 45, y = -20 * cr + sr * cp * 45, z = 20 * sr + cr * cp * 45;
    data[0] = 1;  // new reading ready
    put(data + 1, -y / 0.15, true);  // the compass's axes: right, forward, down,
    put(data + 3, x / 0.15, true);   // with the first one reversed
    put(data + 5, z / 0.15, true);
  }
  return count;
}

int main(int, char** arguments)
{
  unplugAt = atof(arguments[1]);
  replugAt = atof(arguments[2]);
  glitchAt = atof(arguments[3]);
  firstFailedWrite = atoi(arguments[4]);
  failedWrites = atoi(arguments[5]);
  hasCompass = atoi(arguments[6]);
  setup();
  while (true) {
    loop();
  }
}
