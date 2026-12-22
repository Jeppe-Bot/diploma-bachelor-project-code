#ifndef L9963F_H
#define L9963F_H
#include <Arduino.h>

//Selects the L9963F chip for SPI
void L9963F_Select();

//Deselects the L9963F chip for SPI
void L9963F_Delect();

//Sets the csPin for the low level code, and contains the possiblity to set a SPI Enable pin
boolean L9963F_Begin(uint8_t csPin, uint8_t spienPin);

//Assigns a device ID to the L9963F
boolean L9963F_AssignDeviceID(uint8_t newDeviceID);

//Checks if the L9963F is connected
boolean L9963F_IsConnected(uint8_t deviceID);

//Checks if the address is vaild
boolean L9963F_IsValidAddress(uint8_t address);

//Writes to a specific register on the L9963F
boolean L9963F_WriteRegister(uint8_t deviceID, uint8_t address, uint32_t data);

//Reads a specific registor on the L9963F
uint32_t L9963F_ReadRegister(uint8_t deviceID, uint8_t address);

//Starts a transfer with the L9963Fs
void L9963F_TransferFrame(uint8_t *txBuffer, uint8_t *rxBuffer);

//Builds the frame of the packets
void L9963F_BuildFrame(uint8_t *frame, boolean write, uint8_t deviceID, uint8_t address, uint32_t data);

// Calculates the CRC
uint8_t L9963F_CalculateCRC(uint8_t *frame);

// Validates the CRC
//Returns TRUE if the CRC is correct and FALSE if not
boolean L9963F_ValidateCRC(uint8_t *frame);

#endif