//Libary includes
#include <Arduino.h>
#include <SPI.h>
#include <Complex.h>
#include <BMS.h>
#include <TemperatureEstimation.h>
#include <DualLockInAmplifier.h>

// Pin definitions for SPI communication and data
const int8_t SPI_SCK_PIN = 6; // Pin used for SCK
const int8_t SPI_MISO_PIN = 2; // Pin used for MISO
const int8_t SPI_MOSI_PIN = 7; // Pin used for MOSI
const int8_t L9963F_CS = 11; // Chip select pin for L9963F
const int8_t L9963F_SPIEN = 1; // Sets the SPIEN for L9963F

const int8_t L9963F_ID = 1; // The ID set for the L9963F
const uint64_t L9963F_ConversionTime_uS = 290;
const float L9963F_SamplingFrequency = 1/(L9963F_ConversionTime_uS*1.0e-6f);
const int8_t TimeOutParameter = 100;
const float RSENSE = 1.5; // Resister of the RSENSE
const int8_t BattConnected = 7; // Number of batteries connected
const int16_t NumberOfFrequencies = 60; // Number of frequencies that are tested
const int16_t SamplesPerFrequency = 1000; // Number of samples per frequency
const float StartFrequency = 0.1; // Start frequncy
const float EndFrequency = 1E3; // Stop freqncy
const float KK_Threshold = 0.05; //Threshold for Kramers−Kronig relations
const int8_t tempPin[BattConnected-6] = {0};
SET_LOOP_TASK_STACK_SIZE(16 * 1024);


//Global veriables
float Current[SamplesPerFrequency];
std::complex<float> FilteredCurrent[NumberOfFrequencies];
float Voltage[SamplesPerFrequency][BattConnected];
std::complex<float> FilteredVoltage[NumberOfFrequencies][BattConnected];
uint32_t SampleTime[SamplesPerFrequency];
float freq[NumberOfFrequencies];
boolean FirstWaitFlag = true;
boolean secondWaitFlag = false;

std::complex<float> impedance[NumberOfFrequencies][BattConnected];

//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
boolean Measurement(uint8_t freq_i);
void Impedance(uint8_t freq_i);
boolean ValidateMeasurement();
void DataPrint();
void TempSensors();
void Estimation();


void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be 

  //Everything under 14.77Hz is 0 values and are therefor excluded
  for(uint8_t freq_i = 32; freq_i < NumberOfFrequencies; freq_i++){
    freq[freq_i] = StartFrequency * pow(EndFrequency / StartFrequency, (float)freq_i / (NumberOfFrequencies - 1));

    // Round to 3 decimal places
    freq[freq_i] = roundf(freq[freq_i] * 1000.0f) / 1000.0f;
  }

  pinMode(0, INPUT);

  //Sets up SPI, L9963F and AD5941
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  FirstWaitFlag = false;
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, BattConnected);
  
}


void loop(){
  for(uint8_t freq_i = 32; freq_i < NumberOfFrequencies; freq_i++){
    Serial.print("Frequency: ");
    Serial.println(freq[freq_i], 4);
    bool measurementSuccesFlag = false;

    while(!measurementSuccesFlag){
      WaitForInput();
      delay(100);
      measurementSuccesFlag = Measurement(freq_i);

      if(!measurementSuccesFlag){
        Serial.println("Measurement failed. Retrying...");
      }
    }

    FilteredCurrent[freq_i] = DualLockInAmplifier(Current, SamplesPerFrequency, SampleTime, freq[freq_i], L9963F_SamplingFrequency);

    for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
      FilteredVoltage[freq_i][batt_i] = DualLockInAmplifier(&Voltage[0][batt_i], SamplesPerFrequency, SampleTime, freq[freq_i], L9963F_SamplingFrequency, BattConnected);
    }

    Impedance(freq_i);
  }

  ValidateMeasurement();
  DataPrint();
  Estimation();
  TempSensors();

}

void WaitForInput(){
  Serial.println("Press any key to continue...");
  while(!Serial.available()){
    delay(100);
    if(!FirstWaitFlag){
      BMS_KeepAlive();
    }
  }
  while(Serial.available()){
    Serial.read();
  }
}

void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin){
  Serial.println("Setting up SPI");
  
  pinMode(L9963F_CS, OUTPUT);
  digitalWrite(L9963F_CS, HIGH); // Set CS high to deselect the L9963F

  // This must be changed later to have the right settings for the AD5941 and L9963F, but for now it is set to the default settings of the SPI library
  SPI.begin(sckPin, misoPin, mosiPin); // SCK, MISO, MOSI

  //Configure the shared SPI bus:
  //1MHz, MSB first and SPI mode 0
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  
  Serial.println("SPI setup complete");
}

boolean Measurement(uint8_t freq_i){
  Serial.println("Starting Measurement");

  // Calculate time between samples in microseconds
  float SampleInterval_uS = 1000000.0f / (freq[freq_i] * SamplesPerFrequency);
  int64_t StartTime = esp_timer_get_time();

  for(uint32_t sample_i = 0; sample_i < SamplesPerFrequency; sample_i++){
    //Waits so enough samples is taken for each sample
    while(esp_timer_get_time() - StartTime < sample_i * SampleInterval_uS){}

    boolean startMeasurementFlag = BMS_StartSynchronizedMeasurement();
    boolean endMeasurementFlag = BMS_WaitForConversion(TimeOutParameter);
    SampleTime[sample_i] = esp_timer_get_time()-(L9963F_ConversionTime_uS/2);

    if(startMeasurementFlag && endMeasurementFlag){
    BMS_ReadAllCellVoltage(Voltage[sample_i]);
    Current[sample_i] = BMS_ReadCurrent();

    } else {
    Serial.println("Measurement failed");
    return false;
    }
  }
  Serial.println("Measurement complete");
  return true;
}

void Impedance(uint8_t freq_i){
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    float VoltageAmplitude = 2.0f * std::abs(FilteredVoltage[freq_i][batt_i]);
    float CurrentAmplitude = 2.0f * std::abs(FilteredCurrent[freq_i]);

    float VoltagePhase = -std::atan2(FilteredVoltage[freq_i][batt_i].imag(), FilteredVoltage[freq_i][batt_i].real());
    float CurrentPhase = -std::atan2(FilteredCurrent[freq_i].imag(), FilteredCurrent[freq_i].real());

    float Z_magnitude = VoltageAmplitude/CurrentAmplitude;

    float Zreal = Z_magnitude * cos(VoltagePhase - CurrentPhase);
    float Zimag = Z_magnitude * sin(VoltagePhase - CurrentPhase);

    impedance[freq_i][batt_i] = std::complex<float>(Zreal, Zimag);
  }
}

boolean ValidateMeasurement(){
  //Loop through all cells
  boolean allBatteriesPassed = true;
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    //R∞ is assumed to be the highest measured impedance
    //At high frequencies the impedance approach the ohmic resistance of the cell
    float Rinf = real(impedance[NumberOfFrequencies - 1][batt_i]);
    //Accumulate error across all frequencies
    float totalError = 0;
    float averageError = 0;

    //Calculate the integral for each frequnecy, using the trapzoid rule
    for(uint8_t freq_i = 32; freq_i < NumberOfFrequencies; freq_i++){
      float omega = freq[freq_i] * 2 * PI;
      float Z_imag_omega = imag(impedance[freq_i][batt_i]);
      float integral = 0;

      float derivativeOmegaZimag;

      //Differential between two neighbouring frequencies
      if(freq_i == 0){
        //Forward difference
        float omegaNext = freq[freq_i + 1] * 2.0f * PI;
        float omegaZimag = omega * Z_imag_omega;
        float omegaNextZimag = omegaNext * imag(impedance[freq_i + 1][batt_i]);
        derivativeOmegaZimag = (omegaNextZimag - omegaZimag) / (omegaNext - omega);

      } else if(freq_i == NumberOfFrequencies - 1){
        // Backward difference
        float omegaPrev = freq[freq_i - 1] * 2.0f * PI;
        float omegaPrevZimag =
          omegaPrev * imag(impedance[freq_i - 1][batt_i]);

        float omegaZimag =
          omega * Z_imag_omega;

        derivativeOmegaZimag =
          (omegaZimag - omegaPrevZimag) /
          (omega - omegaPrev);

      } else{
        // Central difference
        float omegaPrev = freq[freq_i - 1] * 2.0f * PI;
        float omegaNext = freq[freq_i + 1] * 2.0f * PI;

        float omegaPrevZimag = omegaPrev * imag(impedance[freq_i - 1][batt_i]);

        float omegaNextZimag = omegaNext * imag(impedance[freq_i + 1][batt_i]);

        derivativeOmegaZimag = (omegaNextZimag - omegaPrevZimag) / (omegaNext - omegaPrev);
      }

      //integral at x = omega, as x-omega = 0
      float gOmega = derivativeOmegaZimag / (2.0f * omega);

      //Integral between each pair of frequencies
      for(uint8_t k = 0; k < NumberOfFrequencies-1; k++){
        //Endpoints of the intergration interval
        float x1 = freq[k] * 2 * PI;
        float x2 = freq[k+1] * 2 * PI;
        //Imaginary impedances at end points
        float Z_imag1 = imag(impedance[k][batt_i]);
        float Z_imag2 = imag(impedance[k+1][batt_i]);
        //Integral at end points
        float g1;
        float g2;

        //Check if x = omega
        if(k == freq_i){
          g1 = gOmega;

        } else{
          g1 = (x1 * Z_imag1 - omega * Z_imag_omega) / (x1 * x1 - omega * omega);

        }

        //What is this
        if((k + 1) == freq_i){
          g2 = gOmega;

        } else{
          g2 = (x2 * Z_imag2 - omega * Z_imag_omega) / (x2 * x2 - omega * omega);

        }
        //Area of interval
        float inetervalArea = 0.5 * (g1 + g2) * (x2 - x1);
        integral += inetervalArea;

      }

      //Reconst the real impedance
      float Z_real_kk = Rinf + (2 / PI) * integral;

      //Difference between measured and reconstruced impedance
      float absoluteError = fabsf(real(impedance[freq_i][batt_i]) - Z_real_kk);

      totalError += absoluteError;
    }

    averageError = totalError / NumberOfFrequencies;

    //Reject the spectrum if the KK error
    //exceeds the chosen threshold
    if(averageError > KK_Threshold){
      Serial.print("KK error exceeded threshold for battery ");
      Serial.println(batt_i);
      allBatteriesPassed = false;
    }
  }

  if(!allBatteriesPassed){
    Serial.println("One or more batteries failed");
    return false;
  } else{
    // All cells passed validation
    Serial.println("All batteries passed");
    return true;
  }
}

void TempSensors(){
  for(int8_t batt_i = 0; batt_i < BattConnected-6; batt_i++){
    // Read sensor voltage in millivolts
    uint32_t voltage = analogReadMilliVolts(tempPin[batt_i]);

    // Sensor outputs 10mV per degree Celsius
    float temp = (float)voltage / 10.0f;

    Serial.print("Voltage: ");
    Serial.print(voltage);
    Serial.print(" mV | Temperature: ");
    Serial.print(temp);
    Serial.println(" °C");
  }
}

void DataPrint(){
  Serial.println("Cell, Frequency, Phase, Fitered Voltage, Filtered Current");
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    for(uint8_t freq_i = 32; freq_i < NumberOfFrequencies; freq_i++){
      float VoltageAmplitude = 2.0f * std::abs(FilteredVoltage[freq_i][batt_i]);
      float CurrentAmplitude = 2.0f * std::abs(FilteredCurrent[freq_i]);

      float VoltagePhase = -std::atan2(FilteredVoltage[freq_i][batt_i].imag(), FilteredVoltage[freq_i][batt_i].real());
      float CurrentPhase = -std::atan2(FilteredCurrent[freq_i].imag(), FilteredCurrent[freq_i].real());
      
      Serial.print(batt_i);
      Serial.print(", ");

      Serial.print(freq[freq_i]);
      Serial.print(", ");

      Serial.print(VoltagePhase - CurrentPhase);
      Serial.print(", ");
      
      Serial.print(VoltageAmplitude, 8);
      Serial.print(", ");

      Serial.println(CurrentAmplitude, 8);
    } 
  }
  Serial.println("END");
}

void Estimation(){
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    float rmse[StoredTemperatures] = {0};
    uint8_t lowestIndex = 0;
    
    //Calculate the RMSE for each temperature in the lookup table
    for(uint8_t temperatureIndex = 0; temperatureIndex < StoredTemperatures; temperatureIndex++){
      float errorSumSquared = 0;

      //Calculate the expected impedance for each frequency and compare it with the measured impedance
      for(uint8_t freq_i = 32; freq_i < NumberOfFrequencies; freq_i++){
        std::complex<float> Z_hat = TemperatureEstimation_ExpectedImpedance(batt_i, temperatureIndex, freq[freq_i]);

        //Compare the measured impedance with the expected impedance
        float error = std::abs(impedance[freq_i][batt_i] - Z_hat);
        errorSumSquared += pow(error, 2);
      }
      
      rmse[temperatureIndex] = sqrt(errorSumSquared / NumberOfFrequencies);
    }

    //Find the temperature index with the lowest RMSE
    for(size_t i = 0; i < StoredTemperatures; i++){
      if(rmse[i] < rmse[lowestIndex]){
        lowestIndex = i;
      }
    }
    
    Serial.print("Battery ");
    Serial.print(batt_i);
    Serial.print(" estimated temperature index: ");
    Serial.println(lowestIndex);
  }
}