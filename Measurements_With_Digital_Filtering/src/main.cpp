//Libary includes
#include <Arduino.h>
#include <SPI.h>
#include <Complex.h>
#include <BMS.h>
#include <DualLockInAmplifier.h>

//Pin definitions for SPI communication and data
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
const int16_t NumberOfFrequencies = 1; // Number of frequencies that are tested
const int16_t SamplesPerFrequency = 1000; // Number of samples per frequency
SET_LOOP_TASK_STACK_SIZE(16 * 1024);


//Global veriables
float Current[SamplesPerFrequency];
std::complex<float> FilteredCurrent[NumberOfFrequencies];
float Voltage[SamplesPerFrequency][BattConnected];
std::complex<float> FilteredVoltage[NumberOfFrequencies][BattConnected];
uint32_t SampleTime[SamplesPerFrequency];
uint64_t freq[NumberOfFrequencies] = {500};
boolean FirstWaitFlag = true;

//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
void Measurement();
void DataPrint(uint8_t freq_i);

void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready
  //for(int freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
  //  freq[freq_i] = StartFrequency * pow(EndFrequency / StartFrequency, (float)freq_i / (NumberOfFrequencies - 1));
  //}

  //Sets up SPI, L9963F and AD5941
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  FirstWaitFlag = false;
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, BattConnected);
  
}

void loop(){
  //put your main code here, to run repeatedly:
  for(uint8_t freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
    Serial.print("Frequency: ");
    Serial.println(freq[freq_i]);
    Serial.println("");
    WaitForInput();
    Measurement();
    
    FilteredCurrent[freq_i] = DualLockInAmplifier(Current, SamplesPerFrequency, SampleTime, freq[freq_i], L9963F_SamplingFrequency);
    // Process all voltage samples separately for each battery
    for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
      FilteredVoltage[freq_i][batt_i] = DualLockInAmplifier(&Voltage[0][batt_i], SamplesPerFrequency, SampleTime, freq[freq_i], L9963F_SamplingFrequency, BattConnected);
    }

    DataPrint(freq_i);
  }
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

void Measurement(){
  Serial.println("Starting Measurement");
  //Loop through all frequencies in the sweep
  for(uint32_t sample_i = 0; sample_i < SamplesPerFrequency; sample_i++){
    boolean startMeasurementFlag = BMS_StartSynchronizedMeasurement();
    boolean endMeasurementFlag = BMS_WaitForConversion(TimeOutParameter);
    SampleTime[sample_i] = esp_timer_get_time()+L9963F_ConversionTime_uS/2;

    
    if(startMeasurementFlag && endMeasurementFlag){
      BMS_ReadAllCellVoltage(Voltage[sample_i]);
      Current[sample_i] = BMS_ReadCurrent();

    } else {
      Serial.println("Measurement failed");
      break;
    }
  }
  Serial.println("Measurement complete");
}

void DataPrint(uint8_t freq_i){
  Serial.println("battery, Frequency [Hz], Phase [Rad], Voltage [V], Current [A], Fitered Voltage [V], Filtered Current [A]");
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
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

    Serial.print(Voltage[freq_i][batt_i]);
    Serial.print(", ");

    Serial.print(Current[freq_i]);
    Serial.print(", ");
      
    Serial.print(VoltageAmplitude, 8);
    Serial.print(", ");

    Serial.println(CurrentAmplitude, 8);
      
  }
  Serial.println("END");

}