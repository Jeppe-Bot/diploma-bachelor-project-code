#include "L9963F.h"
#include <Arduino.h>
#include <SPI.h>

#define L9963F_REG_DEV_GEN_CFG 0x01

static uint8_t L9963F_CS;
static uint8_t L9963F_SPIEN;


//Selects the L9963F chip for SPI
void L9963F_Select(){
    digitalWrite(L9963F_CS, LOW);
}


//Deselects the L9963F chip for SPI
void L9963F_Deselect(){
    digitalWrite(L9963F_CS, HIGH);
}

//Initializes the communications with the L9963F chip 
boolean L9963F_Begin(uint8_t csPin, uint8_t spienPin){
    L9963F_CS = csPin;
    L9963F_SPIEN = spienPin;

    //Enable the SPI interface on the L9963F
    pinMode(L9963F_SPIEN, OUTPUT);
    digitalWrite(L9963F_SPIEN, HIGH);

    return true;
}

//Assigns a device ID to the L9964F
boolean L9963F_AssignDeviceID(uint8_t newDeviceID){
    //Valid device IDs are 1 to 31
    if(newDeviceID == 0 || newDeviceID > 0x1F){
        return false;
    }

    uint32_t registerData = 0;

    //bits 17-13 = chip ID
    registerData |= ((uint32_t)newDeviceID & 0x1F) << 13;

    //Bit 1 = Farthest_Unit
    //Set becaouse this is currently the only deivce and therefor the farthest device
    registerData |= (1UL << 1);
    return L9963F_WriteRegister(0, L9963F_REG_DEV_GEN_CFG, registerData);;
}


//Checks if the L9963F is connected
boolean L9963F_IsConnected(uint8_t deviceID){
    //Check if the device ID is valid
    if(deviceID == 0 || deviceID > 0x1F){
        Serial.println("Device ID is not vaild");
        return false;
    }

    //Vaild register address
    if(!L9963F_IsValidAddress(L9963F_REG_DEV_GEN_CFG)){
        Serial.println("Register address not vaild");
        return false;
    }

    //Reads the register and pulls the device ID (fist five bits)
    uint32_t registerData = L9963F_ReadRegister(deviceID, L9963F_REG_DEV_GEN_CFG);
    uint8_t readDeviceID = (registerData >> 13) & 0xF;
    if(readDeviceID == deviceID){
        return true;
    }

    return false;
}

//Checks if a register address is valid
boolean L9963F_IsValidAddress(uint8_t address){
    return (address <= 0x5F);
}


// writes to a specific register on the L9964F
boolean L9963F_WriteRegister(uint8_t deviceID, uint8_t address, uint32_t data){
    uint8_t txFrame[5];
    uint8_t rxFrame[5];
    uint8_t followUpFrame[5];

    //starts by checking if the address is vaild
    if(!L9963F_IsValidAddress(address)){
        Serial.println("Register address not vaild");
        return false;
    }

    L9963F_BuildFrame(txFrame, true, deviceID, address, data);

    //Sends the write request
    //The received frame belongs to the previous command
    L9963F_TransferFrame(txFrame, rxFrame);

    //Build a valid read frame to clock out the answer
    //to the write request
    L9963F_BuildFrame(followUpFrame, false, deviceID, address, 0);

    //Send the follow-up frame
    //The received frame contains the answer, to the write request
    L9963F_TransferFrame(followUpFrame, rxFrame);

    //Checks if the receving frame is all zeros
    boolean allZero = true;
    for(int i = 0; i < 5; i++){
        if(rxFrame[i] != 0){
            allZero = false;
            break;
        }
    }
    if(allZero){
        Serial.println("Received frame is all zeros, indicating no response from the L9963F");
        return false;
    }

    //Return true if the received CRC is correct
    boolean crcValid = L9963F_ValidateCRC(rxFrame);
    if(!crcValid){
        Serial.println("CRC check failed for the received frame");
        return false;
    }

    return crcValid;
}


//Reads a specific register on the L9963F
uint32_t L9963F_ReadRegister(uint8_t deviceID, uint8_t address){
    uint8_t txFrame[5];
    uint8_t rxFrame[5];

    //Starts by checking if the adress is vaild
    if(!L9963F_IsValidAddress(address)){
        return 0xFFFFFFFF;
    }

    //Build the read request
    //Write is set to false and data field is unused
    L9963F_BuildFrame(txFrame, false, deviceID, address, 0);

    //Send the read request
    //The received frame belongs to the previous command
    L9963F_TransferFrame(txFrame, rxFrame);

    //Send another valid frame to receive the answer
    //The received frame now contains the answer to the read request
    L9963F_TransferFrame(txFrame, rxFrame);

    //Verify the CRC of the received reoinse
    if(!L9963F_ValidateCRC(rxFrame)){
        return 0xFFFFFFFF;
    }

    //Extract the 18-bit data field from frame bits 23 through 6
    uint32_t data = 0;
    data |= ((uint32_t)rxFrame[2] << 10);
    data |= ((uint32_t)rxFrame[3] << 2);
    data |= ((uint32_t)rxFrame[4] >> 6) & 0x03;

    //Return only the lower 18 bits
    return data & 0x3FFFF;
}

//TransferFrame function, sends five bytes of 8 bits = 40 bits the data frame of the L9963F
//Sends a complete 40-bit frame and receives the response frame
void L9963F_TransferFrame(uint8_t *txBuffer, uint8_t *rxBuffer){
    L9963F_Select();
    SPI.transferBytes(txBuffer, rxBuffer, 5);
    L9963F_Deselect();
}

//Builds the frame of the SPI communications
void L9963F_BuildFrame(uint8_t *frame, boolean write, uint8_t deviceID, uint8_t address, uint32_t data){
    // Clear all 5 bytes
    for(int i = 0; i < 5; i++){
        frame[i] = 0;
    }

    // Ensure that only the lower 18 data bits are used
    data &= 0x3FFFF;

    // Bit 39 = Protocol/Answer bit 
    // 1 means that the command is transmitted by the ESP32
    frame[0] |= (1 << 7);

    // Bit 38 = Read / Write
    if(write){
        frame[0] |= (1 << 6);
    }

    // Bits 37-33 = Device ID
    frame[0] |= (deviceID & 0x1F) << 1;

    // Bit 32
    frame[0] |= (address >> 6) & 0x01;

    // Bits 31-26
    frame[1] |= (address & 0x3F) << 2;

    // Bits 23-16
    frame[2] |= (data >> 10) & 0xFF;

    // Bits 15-8
    frame[3] |= (data >> 2) & 0xFF;

    // Bits 7-6
    frame[4] |= (data & 0x03) << 6;

    // Calculate and insert CRC
    uint8_t crc = L9963F_CalculateCRC(frame);
    frame[4] |= (crc & 0x3F);
}


//Caculates the 6-bit CRC for a 40-bit L9963F frame
uint8_t L9963F_CalculateCRC(uint8_t *frame){
    //Initial CRC value from datasheet
    uint8_t crc = 0b111000;
    uint8_t poly = 0b011001;

    //Process frame bits 39 through 7
    //crc field itself is not included
    for(int bit = 0; bit < 34; bit++){
        //Finds with byte contains the input and which position the input bit
        uint8_t byteIndex = bit / 8;
        uint8_t bitIndex = 7 - (bit % 8);
        //Extract input bit
        uint8_t frameBit = (frame[byteIndex] >> bitIndex) & 0x01;

        //Input bit XOR with the MSB of the CRC
        uint8_t feedback = ((crc >> 5) & 0x01) ^ frameBit;
        
        //Shift CRC one position left
        crc = ((crc << 1) & 0x3F);

        //If feedback is 1, crc xor poly
        if(feedback){
            crc ^= poly;
        }
    }

    return crc & 0x3F;
}

//Validates the CRC
//Returns TRUE if the CRC is correct and FALSE if not
boolean L9963F_ValidateCRC(uint8_t *frame){
    //CRC received in frame bits 5-0
    uint8_t receivedCRC = frame[4] & 0x3F;

    //Calculate the expected CRC from frame bits 39-7
    uint8_t calculatedCRC = L9963F_CalculateCRC(frame);

    return receivedCRC == calculatedCRC;
}