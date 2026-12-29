// =====================================================================
//  F-22 SIMULATOR JOYSTICK
// =====================================================================
//  Board:  Arduino Uno
//  Sensor: MPU9250 (gyro, accelerometer, compass)
//  Wiring, uploading and testing: README.md in this folder
//
//  Copied and trimmed from the owner's 1_BENCH_Flight_Computer.ino.
//
//  Mount the MPU9250 with its X arrow pointing forward and Z up.
//  Directions used below: x = forward, y = right, z = down.
//  So tilting the stick right gives positive roll, and pulling it back
//  gives positive pitch.
//
//  Sends 100 lines per second at 115200 baud:
//    JOY,1,seq,time_ms,roll_deg,pitch_deg,yaw_deg,flags*CS
//  CS is every character before the * combined with XOR, in hexadecimal.
//  Worked example (the PC's tests read this line and check it):
//    JOY,1,42,123456,12.50,-3.25,-179.99,4*57
//  INFO,... lines report progress and ERROR,... lines report faults.

#include <Wire.h>

struct Vector {
  float x;
  float y;
  float z;
};

// ---------------------------- SETTINGS -------------------------------

const byte GYRO_RANGE = 1;   // 0, 1, 2, 3 = 250, 500, 1000, 2000 deg/s
const byte ACCEL_RANGE = 1;  // 0, 1, 2, 3 = 2, 4, 8, 16 g
const byte LOW_PASS = 3;     // vibration filter: 2 = 92 Hz, 3 = 41 Hz, 4 = 20 Hz

// Compass correction. Send 'm' in the Serial Monitor to measure these.
const Vector COMPASS_OFFSET = {0.0f, 0.0f, 0.0f};

// Attitude filter (standard deviations), tuned in the original project.
const float ANGLE_ERROR = 2.0f;         // accelerometer angle, deg
const float ANGLE_ERROR_PER_G = 100.0f; // extra when not at 1 g, deg
const float GYRO_ERROR = 0.3f;          // deg/s
const float BIAS_DRIFT = 0.001f;        // gyro bias change, deg/s

// ------------------------- FIXED VALUES ------------------------------

const byte MPU9250 = 0x68;  // I2C addresses
const byte AK8963 = 0x0C;   // the compass inside the MPU9250

const float GRAVITY = 9.80665f;
const float ACCEL_SCALE = (2 << ACCEL_RANGE) * GRAVITY / 32768.0f;
const float GYRO_SCALE = (250 << GYRO_RANGE) / 32768.0f;

const unsigned long LOOP_MICROS = 10000;  // 100 loops and messages per second

// Good readings needed after a loose wire before the angles are trusted again.
const byte RECOVERY_LOOPS = 20;  // 0.2 s; estimated

// Problems reported in the last value of each message (added together).
// The same numbers as in the original project; 2 and 8 were for removed parts.
const byte FLAG_IMU = 1;
const byte FLAG_COMPASS = 4;

// ---------------------------- VARIABLES ------------------------------

Vector accel;    // m/s^2
Vector gyro;     // deg/s
Vector compass;  // microtesla
Vector gyroBias = {0.0f, 0.0f, 0.0f};
Vector compassScale;
float accelCorrection = 1.0f;
bool compassFound;
bool headingKnown = false;
byte recoveryLoops = 0;  // more than 0 while the IMU cannot be trusted

// One attitude filter: estimates an angle and the gyro's leftover bias.
struct AngleFilter {
  float angle;  // deg
  float bias;   // deg/s
  float p00;    // covariance
  float p01;
  float p11;
};

AngleFilter roll = {0.0f, 0.0f, 1.0f, 0.0f, 0.01f};
AngleFilter pitch = {0.0f, 0.0f, 1.0f, 0.0f, 0.01f};
float heading = 0.0f;  // deg, -180 to 180

byte flags = 0;
uint16_t sequence = 0;  // goes back to 0 after 65535
unsigned long lastLoop;

// ------------------------------ I2C ----------------------------------

// Both return false if the chip did not answer.
bool writeRegister(byte device, byte reg, byte value)
{
  Wire.beginTransmission(device);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(byte device, byte reg, byte* data, byte count)
{
  Wire.beginTransmission(device);
  Wire.write(reg);
  if (Wire.endTransmission() != 0
      || Wire.requestFrom(device, count) != count) {
    return false;
  }
  for (byte i = 0; i < count; i++) {
    data[i] = Wire.read();
  }
  return true;
}

int16_t joinBytes(byte high, byte low)
{
  return (int16_t)((uint16_t)high << 8 | low);
}

// ---------------------- MPU9250: GYRO + ACCEL ------------------------

bool setupImu()
{
  byte id;
  if (!readRegisters(MPU9250, 0x75, &id, 1)) {
    return false;
  }
  writeRegister(MPU9250, 0x6B, 0x80);  // reset
  delay(100);
  const bool configured = configureImu();
  delay(100);
  return configured;
}

// Also used while running, because a power glitch erases these settings.
bool configureImu()
{
  const bool configured =
    writeRegister(MPU9250, 0x6B, 0x01)  // wake up, best clock
    && writeRegister(MPU9250, 0x1A, LOW_PASS)
    && writeRegister(MPU9250, 0x1B, GYRO_RANGE << 3)
    && writeRegister(MPU9250, 0x1C, ACCEL_RANGE << 3)
    && writeRegister(MPU9250, 0x1D, LOW_PASS)
    && writeRegister(MPU9250, 0x37, 0x02);  // let the Uno talk to the compass
  if (configured && compassFound) {
    startCompass();  // not checked, because roll and pitch work without it
  }
  return configured;
}

// A power glitch can be too short to fail a reading, yet put the chip back to
// its power-up ranges. Angles would then be wrong without any sign of it.
bool imuSettingsKept()
{
  byte ranges[2];  // registers 0x1B (gyro) and 0x1C (accelerometer)
  return readRegisters(MPU9250, 0x1B, ranges, 2)
         && ranges[0] == GYRO_RANGE << 3 && ranges[1] == ACCEL_RANGE << 3;
}

bool readImu()
{
  byte d[14];
  if (!readRegisters(MPU9250, 0x3B, d, 14)) {
    return false;
  }
  // The chip's axes are forward, left, up, so y and z change sign.
  const float scale = ACCEL_SCALE * accelCorrection;
  accel.x = joinBytes(d[0], d[1]) * scale;
  accel.y = joinBytes(d[2], d[3]) * -scale;
  accel.z = joinBytes(d[4], d[5]) * -scale;
  gyro.x = joinBytes(d[8], d[9]) * GYRO_SCALE - gyroBias.x;
  gyro.y = joinBytes(d[10], d[11]) * -GYRO_SCALE - gyroBias.y;
  gyro.z = joinBytes(d[12], d[13]) * -GYRO_SCALE - gyroBias.z;
  // Exactly zero on all axes means that the chip is not measuring.
  return magnitude(accel) > 0.0f;
}

float magnitude(const Vector& v)
{
  return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

// Averages 500 readings while still. Starts again if the stick moves.
void calibrateImu()
{
  const int samples = 500;
  Vector gyroSum;
  Vector accelSum;
  bool moved;

  do {
    Serial.println(F("INFO,Calibrating: keep the stick still"));
    gyroSum = {0.0f, 0.0f, 0.0f};
    accelSum = {0.0f, 0.0f, 0.0f};
    moved = false;
    readImu();
    const Vector first = gyro;

    for (int i = 0; i < samples; i++) {
      if (!readImu()) {
        stopWithError(F("ERROR,MPU9250 stopped answering"));
      }
      gyroSum.x += gyro.x;
      gyroSum.y += gyro.y;
      gyroSum.z += gyro.z;
      accelSum.x += accel.x;
      accelSum.y += accel.y;
      accelSum.z += accel.z;
      if (fabs(gyro.x - first.x) > 3.0f || fabs(gyro.y - first.y) > 3.0f
          || fabs(gyro.z - first.z) > 3.0f) {
        moved = true;
      }
      delay(4);
    }
  } while (moved);
  if (!imuSettingsKept()) {
    stopWithError(F("ERROR,MPU9250 lost power while calibrating"));
  }

  gyroBias = {gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples};

  // At rest the accelerometer must read exactly 1 g.
  accelCorrection = GRAVITY * samples / magnitude(accelSum);
  accel.x = accelSum.x / samples * accelCorrection;
  accel.y = accelSum.y / samples * accelCorrection;
  accel.z = accelSum.z / samples * accelCorrection;
}

// ------------------------- MPU9250: COMPASS --------------------------

bool setupCompass()
{
  byte d[3];
  if (!readRegisters(AK8963, 0x00, d, 1) || d[0] != 0x48) {
    return false;
  }
  writeRegister(AK8963, 0x0A, 0x00);  // it must be off before changing mode
  delay(10);
  writeRegister(AK8963, 0x0A, 0x0F);  // open the factory calibration
  delay(10);
  if (!readRegisters(AK8963, 0x10, d, 3)) {
    return false;
  }
  compassScale.x = 0.15f * ((d[0] - 128) / 256.0f + 1.0f);
  compassScale.y = 0.15f * ((d[1] - 128) / 256.0f + 1.0f);
  compassScale.z = 0.15f * ((d[2] - 128) / 256.0f + 1.0f);
  writeRegister(AK8963, 0x0A, 0x00);
  delay(10);
  startCompass();
  delay(20);
  return true;
}

void startCompass()
{
  writeRegister(AK8963, 0x0A, 0x16);  // 16-bit, 100 readings per second
}

// Returns true only when there is a new, valid reading.
bool readCompass()
{
  byte d[8];
  if (!compassFound || !readRegisters(AK8963, 0x02, d, 8)) {
    flags |= FLAG_COMPASS;
    return false;
  }
  if (!(d[0] & 0x01) || (d[7] & 0x08)) {  // not ready, or overloaded
    return false;
  }
  // The compass axes are turned relative to the gyro axes.
  compass.x = joinBytes(d[4], d[3]) * compassScale.y - COMPASS_OFFSET.x;
  compass.y = joinBytes(d[2], d[1]) * -compassScale.x - COMPASS_OFFSET.y;
  compass.z = joinBytes(d[6], d[5]) * compassScale.z - COMPASS_OFFSET.z;
  return true;
}

// Prints the values for COMPASS_OFFSET until the Uno is reset.
void calibrateCompass()
{
  if (!compassFound) {
    Serial.println(F("INFO,There is no compass to calibrate"));
    return;
  }
  Vector low = {1000.0f, 1000.0f, 1000.0f};
  Vector high = {-1000.0f, -1000.0f, -1000.0f};
  Serial.println(F("INFO,Turn the board slowly in every direction for 30 s"));
  Serial.println(F("INFO,Copy the last values into COMPASS_OFFSET and upload"));

  while (true) {
    for (byte i = 0; i < 100; i++) {
      if (readCompass()) {
        low.x = min(low.x, compass.x + COMPASS_OFFSET.x);
        low.y = min(low.y, compass.y + COMPASS_OFFSET.y);
        low.z = min(low.z, compass.z + COMPASS_OFFSET.z);
        high.x = max(high.x, compass.x + COMPASS_OFFSET.x);
        high.y = max(high.y, compass.y + COMPASS_OFFSET.y);
        high.z = max(high.z, compass.z + COMPASS_OFFSET.z);
      }
      delay(10);
    }
    Serial.print(F("INFO,"));
    Serial.print((low.x + high.x) / 2);
    Serial.print(F(", "));
    Serial.print((low.y + high.y) / 2);
    Serial.print(F(", "));
    Serial.println((low.z + high.z) / 2);
  }
}

// ------------------------------ ATTITUDE -----------------------------

float wrap180(float angle)
{
  if (angle > 180.0f) {
    return angle - 360.0f;
  }
  if (angle < -180.0f) {
    return angle + 360.0f;
  }
  return angle;
}

// Angles worked out from the direction of gravity.
float gravityRoll(const Vector& a)
{
  return atan2(-a.y, -a.z) * RAD_TO_DEG;
}

float gravityPitch(const Vector& a)
{
  return atan2(a.x, sqrt(a.y * a.y + a.z * a.z)) * RAD_TO_DEG;
}

// Tilt-corrected compass heading.
float compassHeading()
{
  const float sinRoll = sin(roll.angle * DEG_TO_RAD);
  const float cosRoll = cos(roll.angle * DEG_TO_RAD);
  const float sinPitch = sin(pitch.angle * DEG_TO_RAD);
  const float cosPitch = cos(pitch.angle * DEG_TO_RAD);
  const float north = compass.x * cosPitch
    + (compass.y * sinRoll + compass.z * cosRoll) * sinPitch;
  const float east = compass.y * cosRoll - compass.z * sinRoll;
  return atan2(-east, north) * RAD_TO_DEG;
}

// Takes the angles straight from gravity instead of waiting for the filter.
void startAttitude()
{
  roll.angle = gravityRoll(accel);
  pitch.angle = gravityPitch(accel);
  headingKnown = false;  // the next compass reading sets it
}

void updateAngle(AngleFilter& f, float rate, float measured, float error,
                 float dt)
{
  // Predict: turn the angle by the gyro rate.
  f.angle += (rate - f.bias) * dt;
  f.p00 += dt * (dt * f.p11 - 2.0f * f.p01)
           + GYRO_ERROR * GYRO_ERROR * dt * dt;
  f.p01 -= dt * f.p11;
  f.p11 += BIAS_DRIFT * BIAS_DRIFT * dt;

  // Correct: pull towards the angle measured from gravity.
  const float s = f.p00 + error * error;
  const float k0 = f.p00 / s;
  const float k1 = f.p01 / s;
  const float residual = wrap180(measured - f.angle);
  f.angle = wrap180(f.angle + k0 * residual);
  f.bias += k1 * residual;
  f.p11 -= k1 * f.p01;
  f.p01 -= k0 * f.p01;
  f.p00 -= k0 * f.p00;
}

void updateAttitude(float dt)
{
  const float sinRoll = sin(roll.angle * DEG_TO_RAD);
  const float cosRoll = cos(roll.angle * DEG_TO_RAD);
  const float sinPitch = sin(pitch.angle * DEG_TO_RAD);
  // Limited because the sums below divide by it (zero at 90 deg pitch).
  const float cosPitch = max(cos(pitch.angle * DEG_TO_RAD), 0.1f);

  // Convert body rotation rates into roll, pitch and heading rates.
  const float turn = gyro.y * sinRoll + gyro.z * cosRoll;
  const float rollRate = gyro.x + turn * sinPitch / cosPitch;
  const float pitchRate = gyro.y * cosRoll - gyro.z * sinRoll;

  // Trust the accelerometer less when it feels more or less than 1 g.
  const float error = ANGLE_ERROR + ANGLE_ERROR_PER_G
    * fabs(magnitude(accel) / GRAVITY - 1.0f);
  updateAngle(roll, rollRate, gravityRoll(accel), error / cosPitch, dt);
  updateAngle(pitch, pitchRate, gravityPitch(accel), error, dt);
  pitch.angle = constrain(pitch.angle, -90.0f, 90.0f);

  heading = wrap180(heading + turn / cosPitch * dt);
  if (readCompass()) {
    if (headingKnown) {
      heading = wrap180(heading + 0.01f * wrap180(compassHeading() - heading));
    } else {
      heading = compassHeading();
      headingKnown = true;
    }
  }
  if (!headingKnown) {  // no reading since the last start or dropout
    flags |= FLAG_COMPASS;
  }
}

// ------------------------------ OUTPUT -------------------------------

// Never waits. Serial.write() only copies the line into a 64-byte buffer that
// is sent in the background, but it would wait if the line did not fit. The
// longest line is 52 characters, which takes 4.5 of the 10 ms available.
void sendSample()
{
  char rollText[8];  // up to "-180.00" and the ending zero
  char pitchText[8];
  char yawText[8];
  dtostrf(constrain(roll.angle, -180.0f, 180.0f), 0, 2, rollText);
  dtostrf(constrain(pitch.angle, -90.0f, 90.0f), 0, 2, pitchText);
  dtostrf(constrain(heading, -180.0f, 180.0f), 0, 2, yawText);

  char line[56];
  byte length = snprintf_P(line, sizeof(line), PSTR("JOY,1,%u,%lu,%s,%s,%s,%u"),
                           sequence, millis(), rollText, pitchText, yawText,
                           flags);
  byte checksum = 0;
  for (byte i = 0; i < length; i++) {
    checksum ^= line[i];
  }
  length += snprintf_P(line + length, sizeof(line) - length, PSTR("*%02X\r\n"),
                       checksum);

  sequence++;  // also for a skipped line, so that the PC could notice a gap
  if (Serial.availableForWrite() >= length) {
    Serial.write(line, length);
    flags = 0;
  }
}

// ------------------------------- MAIN --------------------------------

// Repeats the message, in case the PC starts listening later.
void stopWithError(const __FlashStringHelper* message)
{
  while (true) {
    Serial.println(message);
    delay(1000);
  }
}

void setup()
{
  Serial.begin(115200);
  Serial.println(F("INFO,F-22 joystick starting"));
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // a loose wire must not freeze the Uno

  if (!setupImu()) {
    stopWithError(F("ERROR,MPU9250 not found: check the wiring"));
  }
  compassFound = setupCompass();
  if (!compassFound) {
    Serial.println(F("INFO,No compass: roll and pitch still work"));
  }
  calibrateImu();
  startAttitude();
  lastLoop = micros();
}

void loop()
{
  if (Serial.read() == 'm') {
    calibrateCompass();
  }

  const unsigned long now = micros();
  if (now - lastLoop < LOOP_MICROS) {
    return;
  }
  const float dt = (now - lastLoop) * 0.000001f;
  lastLoop = now;

  // After a dropout, set the chip up again and again until every step works.
  const bool notConfigured =
    recoveryLoops == RECOVERY_LOOPS && !configureImu();
  // Checks made once per second, to keep the loop fast.
  const bool checkNow = sequence % 100 == 0;
  const bool settingsLost = checkNow && !imuSettingsKept();
  if (checkNow && compassFound && !headingKnown) {
    startCompass();  // it did not start after a dropout, so try again
  }
  if (notConfigured || settingsLost || !readImu()) {
    recoveryLoops = RECOVERY_LOOPS;
  } else if (recoveryLoops > 0) {
    recoveryLoops--;
    if (recoveryLoops == 0) {
      startAttitude();
    }
  } else {
    updateAttitude(dt);
  }
  if (recoveryLoops > 0) {
    flags |= FLAG_IMU;
  }
  sendSample();
}
