//Libary includes
#include <Arduino.h>
#include <SPI.h>
#include <Complex.h>
#include <BMS.h>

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
const int16_t NumberOfFrequencies = 1; // Number of frequencies that are tested
const int16_t SamplesPerFrequency = 1000; // Number of samples per frequency


//Global veriables
float Current[SamplesPerFrequency];
float Voltage[SamplesPerFrequency][BattConnected];
float freq[NumberOfFrequencies] = {500};

//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
boolean Measurement();
void DataPrint();

void setup(){
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready

  //Sets up SPI, L9963F and AD5941
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, BattConnected);
  Measurement();
  DataPrint();
  
}


void loop(){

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
  
  pinMode(L9963F_CS, OUTPUT);
  //Set CS high to deselect the L9963F
  digitalWrite(L9963F_CS, HIGH); 

  SPI.begin(sckPin, misoPin, mosiPin); // SCK, MISO, MOSI

  //Configure the shared SPI bus:
  //1MHz, MSB first and SPI mode 0
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  
  Serial.println("SPI setup complete");
}


boolean Measurement(){
  Serial.println("Starting Measurement");
  for(uint32_t sample_i = 0; sample_i < SamplesPerFrequency; sample_i++){

    boolean startMeasurementFlag = BMS_StartSynchronizedMeasurement();
    boolean endMeasurementFlag = BMS_WaitForConversion(TimeOutParameter);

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


void DataPrint(){
  Serial.println("Battery, Frequency, Voltage, Current");
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    for(uint8_t sample_i = 0; sample_i < SamplesPerFrequency; sample_i++){

      
      Serial.print(batt_i);
      Serial.print(", ");

      Serial.print(freq[0]);
      Serial.print(", ");
      
      Serial.print(Voltage[sample_i][batt_i], 8);
      Serial.print(", ");

      Serial.println(Current[sample_i], 8);
    } 
  }
  Serial.println("END");
}