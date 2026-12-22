//Libary includes
#include <Arduino.h>
#include <SPI.h>
#include <Complex.h>
#include <AD5941.h>
#include <BMS.h>

// Pin definitions for SPI communication and data
const int8_t SPI_SCK_PIN = 6; // Pin used for SCK
const int8_t SPI_MISO_PIN = 2; // Pin used for MISO
const int8_t SPI_MOSI_PIN = 7; // Pin used for MOSI
const int8_t AD5941_CS = 10;  // Chip select pin for AD5941
const int8_t L9963F_CS = 11; // Chip select pin for L9963F
const int8_t L9963F_SPIEN = 1; // Sets the SPIEN for L9963F
const int8_t L9963F_ID = 1; // The ID set for the L9963F
const int8_t AD5941_CLCK = 4; // Pin used for clock to the AD5941
const int32_t AD5941_CLCK_Frequency = 20000000; // Clock frequecny of the AD5941 (Should be 16Mhz but do to quntization error it is set to 20Mhz)
const int8_t TimeOutParameter = 100;
const float RSENSE = 0.1; // Resister of the RSENSE
const int8_t CellsConnected = 7; // Number of batteries connected
const int16_t NumberOfFrequencies = 60; // Number of frequencies that are tested
const int16_t SamplesPerFrequency = 64; // Number of samples per frequency
const float StartFrequency = 0.1; // Start frequncy
const float EndFrequency = 1E3; // Stop freqncy
const float Amplitude = 0.20; // Amplitude of stimulation signal
const float KK_Threshold = 0.05; //Threshold for Kramers−Kronig relations
const int8_t tempPin[CellsConnected] = {0, 1, 8, 23, 22, 20, 19};


//Global veriables
float battCurrentRMS[NumberOfFrequencies];
float cellVoltageRMS[NumberOfFrequencies][CellsConnected];
float phaseDifference[NumberOfFrequencies][CellsConnected];
std::complex<float> impedance[NumberOfFrequencies][CellsConnected];
uint64_t tempData[CellsConnected];


//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
void Measurement();
void Impedance();
bool ValidateMeasurement();
bool ValidateData();
void DataPrint();


// CODE
void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready
  AD5941_ExternalClock(AD5941_CLCK, AD5941_CLCK_Frequency);
  //Sets up SPI, L9963F and AD5941
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, CellsConnected);
  //AD5941_Setup(AD5941_CS);
  delayMicroseconds(100); // Delay to ensure everything is set up

}


void loop(){
  //put your main code here, to run repeatedly:

}

void WaitForInput(){
  Serial.println("Press any key to continue...");
  while(!Serial.available()){
    delay(100);
  }
  while(Serial.available()){
    Serial.read();
  }
}


void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin){
  Serial.println("Setting up SPI");
  
  pinMode(AD5941_CS, OUTPUT);
  digitalWrite(AD5941_CS, HIGH); // Set CS high to deselect the AD5941

  pinMode(L9963F_CS, OUTPUT);
  digitalWrite(L9963F_CS, HIGH); // Set CS high to deselect the L9963F

  // This must be changed later to have the right settings for the AD5941 and L9963F, but for now it is set to the default settings of the SPI library
  SPI.begin(sckPin, misoPin, mosiPin); // SCK, MISO, MOSI

  //Configure the shared SPI bus:
  //1MHz, MSB first and SPI mode 0
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  
  Serial.println("SPI setup complete");
}


void Measurement(){
  //Loop through all frequencies in the sweep
  for(uint8_t i = 0; i < NumberOfFrequencies; i++){
    float currentReal = 0;
    float currentImag = 0;
    float voltageReal[CellsConnected] = {0};
    float voltageImag[CellsConnected] = {0};
    uint32_t startTime = micros();

    //Calculate logarithmically spaced frequency
    float freq_i = StartFrequency * pow(EndFrequency / StartFrequency, (float)i / (NumberOfFrequencies - 1));

    //Configure the AD5941 output waveform
    AD5941_WaveformSettings(freq_i, Amplitude, Waveform_SINE);
    AD5941_EnableOutput();
  
    //Allow the signal to settle before measuring
    delay((uint32_t)(1000.0f / freq_i));

    //Sum of squares for RMS calculation
    float currentSumSq = 0.0f;
    //One sum-of-squares accumulator per cell
    float voltageSumSq[CellsConnected] = {0};
    //Temporary buffer used to hold a single measurement
    float voltageBuffer[CellsConnected];

    //Take multiple samples at this frequency
    for(uint16_t j = 0; j < SamplesPerFrequency; j++){
      bool startMeasurementFlag = BMS_StartSynchronizedMeasurement();
      bool endMeasurementFlag = BMS_WaitForConversion(TimeOutParameter);

      if(startMeasurementFlag && endMeasurementFlag){
        //Read all cell voltages into temporary buffer
        BMS_ReadAllCellVoltage(voltageBuffer);
        //Read pack current
        float current = BMS_ReadCurrent();

        float t = (micros() - startTime) / 1000000.0f;
        float cosRef = cosf(2.0f * PI * freq_i * t);
        float sinRef = sinf(2.0f * PI * freq_i * t);

        currentReal += current * cosRef;
        currentImag += current * sinRef;

        for(uint8_t cell = 0; cell < CellsConnected; cell++){
          voltageReal[cell] += voltageBuffer[cell] * cosRef;
          voltageImag[cell] += voltageBuffer[cell] * sinRef;
        }

        //Accumulate current² for RMS calculation
        currentSumSq += current * current;

        //Accumulate voltage² for each cell
        for(uint8_t cell = 0; cell < CellsConnected; cell++){
          voltageSumSq[cell] += voltageBuffer[cell] * voltageBuffer[cell];
        }
      }
    }

    //Calculate current RMS for this frequency
    battCurrentRMS[i] = sqrt(currentSumSq / SamplesPerFrequency);

    //Calculate voltage RMS for each cell
    for(uint8_t cell = 0; cell < CellsConnected; cell++){
      cellVoltageRMS[i][cell] = sqrt(voltageSumSq[cell] / SamplesPerFrequency);
    }

    float currentPhase = atan2f(currentImag, currentReal);

    for(uint8_t cell = 0; cell < CellsConnected; cell++){
      float voltagePhase = atan2f(voltageImag[cell], voltageReal[cell]);

      phaseDifference[i][cell] = voltagePhase - currentPhase;
    }

    //Stop excitation before moving to the next frequency
    AD5941_DisableOutput();
  }
}


void Impedance(){
  for(uint8_t i = 0; i < CellsConnected; i++){
    for(uint8_t j = 0; j < NumberOfFrequencies; j++){

      float Z_magnitude = cellVoltageRMS[j][i]/battCurrentRMS[j];

      float Zreal = Z_magnitude * cos(phaseDifference[j][i]);
      float Zimag = Z_magnitude * sin(phaseDifference[j][i]);

      impedance[j][i] = std::complex<float>(Zreal, Zimag);
    }
  }
}


bool ValidateMeasurement(){
  if(!ValidateData()){
    return false;
  }

  // Loop through all cells
  for(uint8_t cell = 0; cell < CellsConnected; cell++){
    // Estimate R∞ using the highest measured frequency.
    // At very high frequencies the impedance should
    // approach the ohmic resistance of the cell.
    float Rinf = real(impedance[NumberOfFrequencies - 1][cell]);
    // Accumulate error across all frequencies
    float averageError = 0.0f;

    // Loop through every frequency point
    for(uint8_t i = 0; i < NumberOfFrequencies; i++){
      // Target frequency where we want to
      // reconstruct Zreal using KK
      float omega = 2.0f * PI * (StartFrequency * pow(EndFrequency / StartFrequency, (float)i / (NumberOfFrequencies - 1)));
      
      // Numerical approximation of the KK integral
      float integral = 0.0f;
      
      // Integrate across the measured spectrum
      for(uint8_t k = 0; k < NumberOfFrequencies - 1; k++){
        // Convert frequencies to angular frequencies
        float x1 = 2.0f * PI * (StartFrequency * pow(EndFrequency / StartFrequency, (float)k / (NumberOfFrequencies - 1)));
        float x2 = 2.0f * PI * (StartFrequency * pow(EndFrequency / StartFrequency, (float)(k+1) / (NumberOfFrequencies - 1)));

        // Skip the singularity at x = omega.
        // The denominator becomes zero here.
        if(fabsf(x1 - omega) < 1e-6f || fabsf(x2 - omega) < 1e-6f){
          continue;
        }

        // Evaluate the KK integrand at x1
        float g1 = x1 * imag(impedance[k][cell]) / (x1 * x1 - omega * omega);
        // Evaluate the KK integrand at x2
        float g2 = x2 * imag(impedance[k + 1][cell]) / (x2 * x2 - omega * omega);

        // Trapezoidal integration:
        // area = // (g1 + g2)/2 * Δx
        integral += 0.5f * (g1 + g2) * (x2 - x1);
      }
      // Reconstruct the real impedance
      // using the KK relation
      float ZrealKK = Rinf + (2.0f / PI) * integral;

      // Compare measured and reconstructed values
      float error = fabsf(real(impedance[i][cell]) - ZrealKK) / fabsf(real(impedance[i][cell]));

      // Accumulate average error
      averageError += error;
    }
    // Average error across all frequencies
    averageError /= NumberOfFrequencies;

    // Reject the spectrum if the KK error
    // exceeds the chosen threshold
    if(averageError > 0.05f){
      return false;
    }
  }

  // All cells passed validation
  return true;
}

bool ValidateData(){
  //Sanity check to ensure data is collected
  for(uint8_t cell = 0; cell < CellsConnected; cell++){
    for(uint8_t freq = 0; freq < NumberOfFrequencies; freq++){
      //check for NaN
      if(isnan(real(impedance[freq][cell]))){
        Serial.println("Real part of data holdes NaN");
        return false;
      }
      if(isnan(imag(impedance[freq][cell]))){
        Serial.println("Imagninary part of data holdes NaN");
        return false;
      }

      //Check for inifity
      if(isinf(real(impedance[freq][cell]))){
        Serial.println("Real part if data holdes infinity");
        return false;
      }
      if(isinf(imag(impedance[freq][cell]))){
        Serial.println("Imanginary part if data holdes infinity");
        return false;
      }

      //Magnitude of the impedance must be positiv
      float magnitude = sqrt(real(impedance[freq][cell]) * real(impedance[freq][cell]) + imag(impedance[freq][cell]) * real(impedance[freq][cell]));
      if(magnitude <= 0.0f){
        Serial.println("The magnitude of the impedance is negative");
        return false;
      }
    }
  }
  
  return true;
}


int16_t LookUpTable(){
  return 0;

}


void tempSensors(){
  for(int8_t cell = 0; cell < CellsConnected; cell++){
    uint64_t rawTempData = (tempPin[cell]);
    // The analog signal is 10mV+Cellsius
    // That means that temp = Analog singal/10mV
    tempData[CellsConnected] = rawTempData/(10E-3);
  }
}


void DataPrint(){
  Serial.println("Cell,Frequeny,Phase,Voltage,Current,Zreal,Zimag");
  for(uint8_t cell = 0; cell < CellsConnected; cell++){
    for(uint8_t freq = 0; freq < NumberOfFrequencies; freq++){
      Serial.print(cell);
      Serial.print(",");

      float freq_i = StartFrequency * pow(EndFrequency / StartFrequency, (float)freq / (NumberOfFrequencies - 1));
      Serial.print(freq_i);
      Serial.print(",");

      Serial.print(phaseDifference[freq][cell]);
      Serial.print(",");

      Serial.print(cellVoltageRMS[freq][cell]),
      Serial.print(",");

      Serial.print(battCurrentRMS[freq]);
      Serial.print(",");

      Serial.print(real(impedance[freq][cell]));
      Serial.print(",");

      Serial.print(imag(impedance[freq][cell]));
    }
  }
  Serial.print("END");
}