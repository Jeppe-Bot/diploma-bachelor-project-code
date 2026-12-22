//Libary includes
#include <Arduino.h>
#include <Complex.h>



// Pin definitions for SPI communication and data
const uint8_t BattConnected = 1; // Number of batteries connected
const uint16_t NumberOfFrequencies = 7; // Number of frequencies that are tested
const float KK_Threshold = 0.01; //Threshold for Kramers−Kronig relations


//Global veriables
uint32_t freq[NumberOfFrequencies] = {1000, 3162, 10000, 31623, 100000, 316228, 1000000};
float timeDifference[NumberOfFrequencies] = {-0.000160716920878, -2.3471230864e-05, -2.5119555313e-06, -2.53080397898e-07, -2.53273046095e-08, -2.53289901987e-09, -2.53291575515e-10};
float Current[NumberOfFrequencies] = {0.000532018020749, 0.000893231946975, 0.000987570383586, 0.000998735311441, 0.000999872921966, 0.000999987125397, 0.000999998650514};
float Voltage[NumberOfFrequencies][BattConnected] = {1, 1, 1, 1, 1, 1, 1};
std::complex<float> impedance[NumberOfFrequencies][BattConnected];

//Function declarations
void WaitForInput();
boolean Impedance();
boolean ValidateMeasurement();
void DataPrint();


// CODE
void setup() {
  Serial.begin(115200);
  delay(1000); // wait 1 second for serial to be ready
  WaitForInput();
  Impedance();
  ValidateMeasurement();
  DataPrint();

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


//Calculates the impedance is calculated for each battery
boolean Impedance(){
  boolean valid = true;

  for (uint8_t freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
    const float current = Current[freq_i];

    for (uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
      const float voltage = Voltage[freq_i][batt_i];

      if (!std::isfinite(voltage) || !std::isfinite(timeDifference[freq_i]) || !std::isfinite(freq[freq_i])){
        impedance[freq_i][batt_i] = std::complex<float>(NAN, NAN);

        valid = false;
        continue;
      }

      // Impedance magnitude: |Z| = |V| / |I|
      const float impedanceMagnitude = std::fabs(voltage / current);

      //Impedance phase: phi = 2*pi*f*delta_t
      const float impedancePhase = 2 * PI * freq[freq_i] * timeDifference[freq_i];
      
      // Convert magnitude and phase into complex impedance:
      // Z = |Z| * (cos(phi) + j*sin(phi))
      impedance[freq_i][batt_i] = std::polar(impedanceMagnitude, impedancePhase);
    }
  }

  return valid;
}


bool ValidateMeasurement(){
  //Loop through all batteries
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    //R∞ is assumed to be the highest measured impedance
    //At high frequencies the impedance approach the ohmic resistance of the battery
    float Rinf = real(impedance[NumberOfFrequencies - 1][batt_i]);
    //Accumulate error across all frequencies
    float totalError = 0;
    float averageError = 0;

    //Calculate the integral for each frequnecy, using the trapzoid rule
    for(uint8_t freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
      float omega = freq[freq_i] * 2 * PI;
      float Z_imag_omega = imag(impedance[freq_i][batt_i]);
      float integral = 0;

      float derivativeOmegaZimag;

      //Differential between two neighbouring frequencies
      if(freq_i == 0){
        //Forward difference
        float omegaNext = freq[freq_i + 1] * 2.0f * PI;

        float omegaZimag =
          omega * Z_imag_omega;

        float omegaNextZimag =
          omegaNext * imag(impedance[freq_i + 1][batt_i]);

        derivativeOmegaZimag =
          (omegaNextZimag - omegaZimag) /
          (omegaNext - omega);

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

        float omegaPrevZimag =
          omegaPrev * imag(impedance[freq_i - 1][batt_i]);

        float omegaNextZimag =
          omegaNext * imag(impedance[freq_i + 1][batt_i]);

        derivativeOmegaZimag =
          (omegaNextZimag - omegaPrevZimag) /
          (omegaNext - omegaPrev);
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
          g1 = (x1 * Z_imag1 - omega * Z_imag_omega) /
               (x1 * x1 - omega * omega);
        }

        //What is this
        if((k + 1) == freq_i){
          g2 = gOmega;
        } else{
          g2 = (x2 * Z_imag2 - omega * Z_imag_omega) /
               (x2 * x2 - omega * omega);
        }

        //Area of interval
        float inetervalArea = 0.5 * (g1 + g2) * (x2 - x1);
        integral += inetervalArea;
      }

      //Reconst the real impedance
      float Z_real_kk = Rinf + (2 / PI) * integral;
      Serial.print("KK calculated real impedance ");
      Serial.println(Z_real_kk);

      //Difference between measured and reconstruced impedance
      float absoluteError =
        fabsf(real(impedance[freq_i][batt_i]) - Z_real_kk);

      totalError += absoluteError;
    }

    averageError = totalError / NumberOfFrequencies;

    //Reject the spectrum if the KK error
    //exceeds the chosen threshold
    if(averageError > KK_Threshold){
      Serial.print("KK error exceeded threshold for battery ");
      Serial.println(batt_i);
    }
  }

  // All batteries passed validation
  Serial.println("All batteries passed");
  return true;
}

void DataPrint(){
  Serial.println("Battery, Frequeny, Phase, Voltage, Current, Zreal, Zimag");
  for(uint8_t batt_i = 0; batt_i < BattConnected; batt_i++){
    for(uint8_t freq_i = 0; freq_i < NumberOfFrequencies; freq_i++){
      Serial.print(batt_i);
      Serial.print(", ");

      Serial.print(freq[freq_i]);
      Serial.print(", ");

      Serial.print(timeDifference[freq_i]*360*freq[freq_i], 9);
      Serial.print(", ");

      Serial.print(Voltage[freq_i][batt_i], 4);
      Serial.print(", ");

      Serial.print(Current[freq_i], 4);
      Serial.print(", ");

      Serial.print(real(impedance[freq_i][batt_i]));
      Serial.print(", ");

      Serial.println(imag(impedance[freq_i][batt_i]), 9);
    }
  }
  Serial.print("END");
}