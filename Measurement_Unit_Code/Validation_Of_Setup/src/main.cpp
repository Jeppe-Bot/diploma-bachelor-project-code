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
const int8_t TimeOutParameter = 100;
const float RSENSE = 0.1; // Resister of the RSENSE
const int8_t BattConnected = 7; // Number of batteries connected


//Global veriables


//Function declarations
void SPI_Setup(uint8_t sckPin, uint8_t misoPin, uint8_t mosiPin);
void WaitForInput();
void Measurement();


// CODE
void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready
  //Sets up SPI, L9963F and AD5941
  SPI_Setup(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  WaitForInput();
  BMS_Setup(L9963F_CS, L9963F_SPIEN, L9963F_ID, RSENSE, BattConnected);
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
  
  pinMode(L9963F_CS, OUTPUT);
  digitalWrite(L9963F_CS, HIGH); // Set CS high to deselect the L9963F

  // This must be changed later to have the right settings for the AD5941 and L9963F, but for now it is set to the default settings of the SPI library
  SPI.begin(sckPin, misoPin, mosiPin); // SCK, MISO, MOSI

  //Configure the shared SPI bus:
  //1MHz, MSB first and SPI mode 0
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  
  Serial.println("SPI setup complete");
}
