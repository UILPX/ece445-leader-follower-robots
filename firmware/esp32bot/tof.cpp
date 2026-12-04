// VL53L4CD ranging for the v0.4 mainboard, using Arduino Wire.
// Register defaults and timing encoding adapted from Adafruit's MIT-licensed
// VL53L4CD implementation. See docs/VL53L4CD-NOTICE.txt.
#include <Arduino.h>
#include <Wire.h>

#include "tof.h"

namespace tof {
namespace {
constexpr uint8_t factoryAddress = 0x29;
constexpr uint16_t modelIdReg = 0x010F;
constexpr uint16_t addressReg = 0x0001;
constexpr uint16_t oscillatorReg = 0x0006;
constexpr uint16_t bootStatusReg = 0x00E5;
constexpr uint16_t gpioStatusReg = 0x0031;
constexpr uint16_t modeReg = 0x0087;
constexpr uint16_t interruptClearReg = 0x0086;
constexpr uint16_t resultStatusReg = 0x0089;
constexpr uint16_t defaultsStartReg = 0x002D;
constexpr uint32_t startupTimeoutMs = 1000;

// Factory initialization profile for registers 0x002D through 0x0087.
// Register 0x0030 is set to 0x11: new data asserts GPIO status bit 0 low.
constexpr uint8_t defaults[] = {
    0x12, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08,
    0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0f,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02,
    0x14, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8,
    0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01,
    0xcc, 0x07, 0x01, 0xf1, 0x05, 0x00, 0xa0, 0x00, 0x80, 0x08,
    0x38, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9b, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00
};
static_assert(sizeof(defaults) == 0x87 - 0x2d + 1, "Incomplete VL53L4CD profile");

bool writeReg(uint8_t address, uint16_t reg, uint32_t value, uint8_t bytes = 1) {
  Wire.beginTransmission(address);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg));
  for (uint8_t remaining = bytes; remaining > 0; --remaining) {
    Wire.write(static_cast<uint8_t>(value >> (8 * (remaining - 1))));
  }
  return Wire.endTransmission() == 0;
}

bool readBytes(uint8_t address, uint16_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(address);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg));
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, length) != length) return false;
  for (size_t i = 0; i < length; ++i) {
    const int value = Wire.read();
    if (value < 0) return false;
    data[i] = static_cast<uint8_t>(value);
  }
  return true;
}

uint16_t bigEndian16(const uint8_t *data) {
  return (static_cast<uint16_t>(data[0]) << 8) | data[1];
}

// Used at startup only. The drive loop polls the ready flag once per pass.
bool waitForBits(uint8_t address, uint16_t reg, uint8_t mask, uint8_t expected) {
  const uint32_t started = millis();
  do {
    uint8_t value;
    if (!readBytes(address, reg, &value, 1)) return false;
    if ((value & mask) == expected) return true;
    delay(1);
  } while (millis() - started < startupTimeoutMs);
  return false;
}

bool writeTimingWindow(uint8_t address, uint16_t reg, uint64_t macroPeriod, uint8_t periods) {
  // The device encodes a timeout as an 8-bit mantissa and a base-2 exponent.
  // Continuous ranging reserves 2.5 ms of the 100 ms budget for overhead.
  constexpr uint64_t budget = (100000ULL - 2500) << 12;
  const uint64_t tick = (macroPeriod * periods) >> 6;
  if (!tick) return false;
  const uint64_t count = (budget + tick / 2) / tick;
  if (!count) return false;
  uint64_t mantissa = count - 1;
  uint16_t exponent = 0;
  while (mantissa > 255) {
    mantissa >>= 1;
    ++exponent;
  }
  return writeReg(address, reg, (exponent << 8) | static_cast<uint16_t>(mantissa), 2);
}

bool startContinuousRanging(uint8_t address) {
  uint8_t clockBytes[2];
  if (!readBytes(address, oscillatorReg, clockBytes, sizeof(clockBytes))) return false;
  const uint16_t frequency = bigEndian16(clockBytes);
  if (!frequency) return false;
  const uint64_t macroPeriod = (2304ULL * ((1ULL << 30) / frequency)) >> 6;
  return writeReg(address, 0x006C, 0, 4) &&  // inter-measurement period zero = continuous
         writeTimingWindow(address, 0x005E, macroPeriod, 16) &&
         writeTimingWindow(address, 0x0061, macroPeriod, 12) &&
         writeReg(address, modeReg, 0x21) &&
         waitForBits(address, gpioStatusReg, 1, 0) &&
         writeReg(address, interruptClearReg, 1);
}
}  // namespace

bool begin(uint8_t assignedAddress) {
  uint8_t id[2];
  if (!readBytes(factoryAddress, modelIdReg, id, sizeof(id)) || bigEndian16(id) != 0xEBAA) return false;
  if (!writeReg(factoryAddress, addressReg, assignedAddress)) return false;
  if (!readBytes(assignedAddress, modelIdReg, id, sizeof(id)) || bigEndian16(id) != 0xEBAA) return false;
  if (!waitForBits(assignedAddress, bootStatusReg, 0xff, 3)) return false;

  for (size_t i = 0; i < sizeof(defaults); ++i) {
    if (!writeReg(assignedAddress, defaultsStartReg + i, defaults[i])) return false;
  }

  // Run the sensor's initial VHV calibration before switching to continuous measurement.
  return writeReg(assignedAddress, modeReg, 0x40) &&
         waitForBits(assignedAddress, gpioStatusReg, 1, 0) &&
         writeReg(assignedAddress, interruptClearReg, 1) &&
         writeReg(assignedAddress, modeReg, 0) &&
         writeReg(assignedAddress, 0x0008, 9) &&
         writeReg(assignedAddress, 0x000B, 0) &&
         writeReg(assignedAddress, 0x0024, 0x0500, 2) &&
         startContinuousRanging(assignedAddress);
}

Poll poll(uint8_t address, Reading &reading) {
  reading = {};
  uint8_t gpioStatus;
  if (!readBytes(address, gpioStatusReg, &gpioStatus, 1)) return Poll::BusError;
  if (gpioStatus & 1) return Poll::Waiting;

  // Read one completed measurement before clearing the data-ready interrupt.
  uint8_t result[0x0098 - resultStatusReg];
  if (!readBytes(address, resultStatusReg, result, sizeof(result)) ||
      !writeReg(address, interruptClearReg, 1)) return Poll::BusError;
  // Rates use 8 kcps per register unit. Keep sigma in quarter millimeters so
  // the PC can reject a value just above its cutoff without rounding it down.
  reading.signalKcps = 8UL * bigEndian16(&result[0x008E - resultStatusReg]);
  reading.ambientKcps = 8UL * bigEndian16(&result[0x0090 - resultStatusReg]);
  reading.sigmaQuarterMm = bigEndian16(&result[0x0092 - resultStatusReg]);
  // The high byte is the number of active SPADs in the sensor's 8.8 value.
  if (result[0x008C - resultStatusReg] != 0) {
    constexpr uint8_t statusCodes[] = {
        255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
        9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12
    };
    const uint8_t code = result[0] & 0x1f;
    reading.status = code < sizeof(statusCodes) ? statusCodes[code] : code;
    reading.millimeters = bigEndian16(&result[0x0096 - resultStatusReg]);
  }
  return Poll::Sample;
}
}  // namespace tof
