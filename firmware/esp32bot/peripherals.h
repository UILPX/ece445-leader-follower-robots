#pragma once
#include <stdint.h>

class String;

// Drive arming requires both encoder counters to initialize.
// ToF and UWB diagnostics operate independently of that check.
bool setupPeripherals();
void pollPeripherals();
bool startUwbDiagnosis();
bool readEncoder(int side, int64_t &out);  // Raw quadrature counts, L then R.
void appendSensorStatus(String &json, bool includeUwb);
