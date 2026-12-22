#ifndef TEMPERATURE_ESTIMATION_H
#define TEMPERATURE_ESTIMATION_H

#include <Arduino.h>

constexpr uint8_t BatteryCount = 1;
constexpr uint8_t StoredTemperatures = 3;
constexpr uint8_t COEFFICIENT_COUNT = 5;

//Makes the table available to other files.
//The actual table is defined in LookupTable.cpp.
extern const std::complex<float> LookupFunctions[BatteryCount][StoredTemperatures][COEFFICIENT_COUNT];

// Function declaration
std::complex<float> TemperatureEstimation_ExpectedImpedance(uint8_t battIndex, uint8_t temperatureIndex, float Frequency);

#endif