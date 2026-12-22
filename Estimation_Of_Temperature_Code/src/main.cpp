//Libary includes
#include <Arduino.h>
#include <Complex.h>
#include <TemperatureEstimation.h>

//Pin definitions for SPI communication and data
const int8_t BattConnected = 1; //Number of batteries connected
const int16_t NumberOfFrequencies = 7; //Number of frequencies that are tested


//Global veriables
std::complex<float> impedance[NumberOfFrequencies][BattConnected] = {
    {{3.510000000e+02f, -1.591549431e+02f}},
    {{3.510000000e+02f, -5.033363159e+01f}},
    {{3.510000000e+02f, -1.591549431e+01f}},
    {{3.510000000e+02f, -5.032885656e+00f}},
    {{3.510000000e+02f, -1.591549431e+00f}},
    {{3.510000000e+02f, -5.032917486e-01f}},
    {{3.510000000e+02f, -1.591549431e-01f}}
};

uint64_t freq[NumberOfFrequencies] = {1000, 3162, 10000, 31623, 100000, 316228, 1000000}; 


//Function declarations
void WaitForInput();
void Estimation();


// CODE
void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready

  WaitForInput();
  Estimation();
  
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

void Estimation(){
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    float rmse[StoredTemperatures] = {0};
    uint8_t lowestIndex = 0;
    
    //Calculate the RMSE for each temperature in the lookup table
    for(uint8_t temperatureIndex = 0; temperatureIndex < StoredTemperatures; temperatureIndex++){
      float errorSumSquared = 0;

      //Calculate the expected impedance for each frequency and compare it with the measured impedance
      for(uint8_t freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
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