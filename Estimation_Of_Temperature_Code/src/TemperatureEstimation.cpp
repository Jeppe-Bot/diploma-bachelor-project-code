//Libary includes
#include <Arduino.h>
#include <Complex.h>
#include <TemperatureEstimation.h>

// Values printed/calculated by MATLAB.
constexpr float LOG_FREQUENCY_CENTER = 4.5f;
constexpr float LOG_FREQUENCY_HALF_RANGE = 1.5f;

//Lookup table
const std::complex<float> LookupFunctions[BatteryCount][StoredTemperatures][COEFFICIENT_COUNT] = {
  {  //Batt 1 (Dummy values for testing)
    { //100 Ohm
      {-3.240188552e-13f, -5.032512359e+01f},
      {1.447291427e-13f, 6.480452905e+01f},
      {2.160104057e-13f, -2.267147329e+01f},
      {-6.202636112e-14f, 1.032739188e+01f},
      {1.000000000e+02f, -5.396090289e+00f}
    },
    { // 500 Ohm
      {-3.126278182e-12f, -5.032512359e+01f},
      {1.396411209e-12f, 6.480452905e+01f},
      {2.084164571e-12f, -2.267147329e+01f},
      {-5.984579489e-13f, 1.032739188e+01f},
      {5.000000000e+02f, -5.396090289e+00f}
    },
    {// 1000 Ohm
      {-6.252556363e-12f, -5.032512359e+01f},
      {2.792822417e-12f, 6.480452905e+01f},
      {4.168329142e-12f, -2.267147329e+01f},
      {-1.196915898e-12f, 1.032739188e+01f},
      {1.000000000e+03f, -5.396090289e+00f}
    }, 
  }{ //Batt2 

  }
};

std::complex<float> TemperatureEstimation_ExpectedImpedance(uint8_t battIndex, uint8_t temperatureIndex, float frequency){
  // Apply the same advanced scaling used in MATLAB.
  float scaledFrequency = (log10f(frequency) - LOG_FREQUENCY_CENTER) / LOG_FREQUENCY_HALF_RANGE;
  
  //Impedance of the biggest coefficient
  std::complex<float> impedance = LookupFunctions[battIndex][temperatureIndex][0];

  //Evaluate the polynomial using Horner's method.
  for(uint8_t i = 1; i < COEFFICIENT_COUNT; i++){
    impedance = impedance * scaledFrequency + LookupFunctions[battIndex][temperatureIndex][i];
  }

  return impedance;
}