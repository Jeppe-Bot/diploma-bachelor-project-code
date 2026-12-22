//Libary includes
#include <Arduino.h>
#include <SPI.h>
#include <Complex.h>
#include <BMS.h>
#include <L9963F.h>

// Pin definitions for SPI communication and data
const int8_t SPI_SCK_PIN = 6; // Pin used for SCK
const int8_t SPI_MISO_PIN = 2; // Pin used for MISO
const int8_t SPI_MOSI_PIN = 7; // Pin used for MOSI
const int8_t L9963F_CS = 11; // Chip select pin for L9963F
const int8_t L9963F_SPIEN = 1; // Sets the SPIEN for L9963F
const int8_t L9963F_ID = 1; // The ID set for the L9963F
const int32_t TimeOutParameter = 500; //Time out parameter for the BMS_WaitForConversion function, in milliseconds
const float RSENSE = 1.5; // Resister of the RSENSE
const int8_t BattConnected = 7; // Number of batteries connected
const int32_t NumberOfSamples = 5; // Number of samples per frequency


//Global veriables
float Current[NumberOfSamples];
float Voltage[NumberOfSamples][BattConnected];
float impedance[NumberOfSamples][BattConnected];


//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
void Measurement();
void DataPrint();


//CODE
void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, BattConnected);

  Measurement();
  DataPrint();
  
}


void loop(){
  //put your main code here, to run repeatedly:

}

void WaitForInput(){
  Serial.println("Press any key to continue...");
  while(!Serial.available()){
    delay(1);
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
  for(uint32_t sample_i = 0; sample_i < NumberOfSamples; sample_i++){
    boolean startMeasurementFlag = BMS_StartSynchronizedMeasurement();
    boolean endMeasurementFlag = BMS_WaitForConversion(TimeOutParameter);
    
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


void DataPrint(){
  Serial.println("Battery, Sample, Voltage, Current");
  for(uint32_t batt_i = 0; batt_i < BattConnected; batt_i++){
    for(uint32_t sample_i = 0; sample_i < NumberOfSamples; sample_i++){
      Serial.print(batt_i+1);
      Serial.print(", ");

      Serial.print(sample_i);
      Serial.print(", ");

      Serial.print(Voltage[sample_i][batt_i], 7);
      Serial.print(", ");

      Serial.print(Current[sample_i], 7);
      Serial.println();
    }
  }
  Serial.print("END");
}