#ifndef DUALLOCKINAMPLIFIER_H
#define DUALLOCKINAMPLIFIER_H

#include <Arduino.h>
#include <complex>

//Dual Lock-In Amplifier
std::complex<float> DualLockInAmplifier(const float* measuredSignal, uint16_t sampleCount, const uint32_t time[], float signalFrequency, float samplingFrequency, uint16_t stride = 1);

//Moving average filter
static std::complex<float> MovingAVGFilter(std::complex<float> newSample, size_t sample_i, uint16_t N, std::complex<float>* buffer, uint16_t& bufIndex, std::complex<float>& window, std::complex<float>& acc, uint32_t& count);



#endif