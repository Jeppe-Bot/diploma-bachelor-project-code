#include "DualLockInAmplifier.h"
#include <Arduino.h>
#include <complex>

constexpr uint16_t MAX_N = 128;   // largest allowed window length (fs / (2*f0))

//Moving average filter, called once per mixed sample
//Returns the average of all the filter outputs so far, so after the last sample it is the final result
static std::complex<float> MovingAVGFilter(std::complex<float> newSample, size_t sample_i, uint16_t N, std::complex<float>* buffer, uint16_t& bufIndex, std::complex<float>& window, std::complex<float>& acc, uint32_t& count){
    //Slide the window: add the new sample, drop the oldest
    //buffer[bufIndex] holds the sample from N steps ago
    window += newSample - buffer[bufIndex];
    buffer[bufIndex] = newSample;
    bufIndex++;
    if(bufIndex >= N) bufIndex = 0;   // wrap around

    //Only full windows count as outputs
    if(sample_i >= (size_t)(N - 1)){
        acc += window;
        count++;
    }

    if(count == 0) return {0.0f, 0.0f};
    return acc / ((float)N * (float)count);
}

//Dual Lock-In Amplifier
//Outputs the Amplitude and Phase of the measured signal at the specified frequency
std::complex<float> DualLockInAmplifier(const float* measuredSignal, uint16_t sampleCount, const uint32_t time[], float signalFrequency, float samplingFrequency, uint16_t stride){
    uint16_t N = (uint16_t)roundf(samplingFrequency/(2*signalFrequency));
    if(N < 1 || N > MAX_N || sampleCount < N) return {0.0f, 0.0f};

    uint32_t t0 = time[0];
    //Calculating the DC Offset
    float mean = 0.0f;
    for (size_t i = 0; i < sampleCount; ++i) {
        mean += measuredSignal[i * stride];
    }
    mean /= static_cast<float>(sampleCount);

    //Memory for the filter: the last N mixed samples and the running sums
    std::complex<float> buffer[MAX_N] = {};
    uint16_t bufIndex = 0;
    std::complex<float> window(0.0f, 0.0f);
    std::complex<float> acc(0.0f, 0.0f);
    uint32_t count = 0;
    std::complex<float> result(0.0f, 0.0f);

    for(size_t sample_i = 0; sample_i < sampleCount; sample_i++){
        //Convert to float in seconds
        float t = (time[sample_i] - t0)*1E-6f; 
        //Remove DC offset
        float acSignal = measuredSignal[sample_i * stride] - mean;
        //Reference signals for in-phase* and quadrature components
        float RefInPhase = cosf(2 * PI * signalFrequency * t);
        float RefQuadrature = sinf(2 * PI * signalFrequency * t);

        //Multiply the measured signal by the reference signals to get the in-phase and quadrature components
        //At baseband, the in-phase component is the real part and the quadrature component is the imaginary part
        std::complex<float> mixed(acSignal * RefInPhase, acSignal * RefQuadrature);

        //Filter the mixed sample
        result = MovingAVGFilter(mixed, sample_i, N, buffer, bufIndex, window, acc, count);
    }   

    return result;
}