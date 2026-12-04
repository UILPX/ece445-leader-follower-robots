#pragma once

#include <stdint.h>

// Both sensors share Wire. The caller releases one from shutdown at a time.
// Addresses passed to this interface use Wire's 7-bit convention.
namespace tof {
struct Reading {
  uint16_t millimeters = 0;
  uint8_t status = 255;
  uint32_t signalKcps = 0;
  uint32_t ambientKcps = 0;
  uint16_t sigmaQuarterMm = 0;
};

enum class Poll { Waiting, Sample, BusError };

bool begin(uint8_t assignedAddress);
Poll poll(uint8_t address, Reading &reading);
}  // namespace tof
