#ifndef BMS_H
#define BMS_H

#include <stdint.h>

//Setup function for L9963F
void BMS_Setup(uint8_t L9963F_CS, uint8_t L9963F_SPIEN, uint8_t L9963F_ID, float RSENSE, uint8_t numberOfcells);

//Enables the VTREF, which is needed for the voltage measurements
boolean BMS_EnableVTREF();

//Sets the thresholds for over and under voltage, and over current
boolean BMS_SettingThresholds();

//Sets the sleep timer to the maximum
boolean BMS_DisableSleep();

//Disables the balancing of the cells
boolean BMS_DisableCellBalancing();

//Enables ADC conversion on the specific cell
boolean BMS_SetNumberOfCells(uint8_t numberOfCells);

//Enables the current measurement ADC
boolean BMS_EnableCurrentMeasurement();

//Reads the error registers two times as some errors are only clreared during reads
boolean BMS_ErrorRead();

//Checks the OVR LATCH register that latches on errors
//Is only used to clear errors and debugging
boolean BMS_OVR_LATCH_Read();

//Starts a measurement
boolean BMS_StartSynchronizedMeasurement();

//Waits for conversion to finish
boolean BMS_WaitForConversion(uint32_t timeoutMs);

//Conversion flag that tells when the measurement is done
boolean BMS_ConversionComplete();

//Reads the registers of all cell voltages
void BMS_ReadAllCellVoltage(float* cellVoltages);

//Reads the register of a specific cell voltage
float BMS_ReadCellVoltage(uint8_t cellNumber);

//Reads the register of the current 
float BMS_ReadCurrent();

boolean BMS_KeepAlive();

#endif