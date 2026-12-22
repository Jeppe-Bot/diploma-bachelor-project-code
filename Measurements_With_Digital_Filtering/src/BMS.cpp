#include "L9963F.h"
#include "BMS.h"
#include <Arduino.h>

#define REG_IBATTERY_SYNCH 0x2F //Address of the synched current register
#define REG_CSA_GPIO_MSK 0x20 //Address of the CSA_GPIO_MSK, which enables current measurements
#define REG_ADCV_CONV 0x0D //Address of the duty on bit, which tells if the ADC conversion is over
#define DUTY_ON_BIT 12 //Bit that needs to be 0 for the ADC conversion to be done
#define SOC_BIT 15 //Bit that must be set to trigger the conversion
#define REG_VCELLS_EN 0x1C //Address that holdes the enabling of ADC conversion on the cells
#define REG_BAL_1 0x03 //Address of the first cell balancing register
#define REG_BalCell14_7act 0x10 //Address that holdes the active balancing of cells 14 to 7
#define REG_BalCell6_1act 0x11 //Address that holdes the active balancing of cells 6 to 1
#define REG_VTREF 0x0F //Address of the register that enables the VTREF
#define REG_VCELL_THRESH_UV_OV 0x0B //Address of the register that sets the over and under voltage thresholds
#define REG_VBATT_SUM_TH 0x0C //Address of the register that sets the over and under voltage thresholds for the battery stack
#define REG_CSA_THRESH_NORM 0x1F //Address of the register that sets the overcurrent threshold
#define REG_Faults1 0x3C //Address of first the faults register
#define REG_Faults2 0x3D //Address of second the faults register
#define REG_fastch_baluv 0x2 //Addres to set the sleep parameter
#define REG_FSM 0x12 //Addres of the state register
#define FSM_STATUS_MASK  0xF
#define FSM_NORMAL       0x4

const uint32_t KEEPALIVE_PERIOD_MS = 500;
static float VCellRes = 89E-6f; //Resolution of the battery voltage ADCs
static float VISENSE_RES = 1.33E-6f; // Resolution of the battery current ADCs
static uint8_t ID; //ID of the L9963F
static float RSHUNT; //Size of the shunt resistor
static uint16_t EnableCellMask = 0; //Mask that tells which cells that are connected
static uint8_t numberOfBatteries; //Number og batteries connected


//Setup of the L9963F
void BMS_Setup(uint8_t L9963F_CS, uint8_t L9963F_SPIEN, uint8_t L9963F_ID, float RSENSE, uint8_t numberOfcells){
    Serial.println("Setting up L9963F");
    L9963F_Begin(L9963F_CS, L9963F_SPIEN);
    RSHUNT = RSENSE;
    boolean deviceIDAssigned = L9963F_AssignDeviceID(L9963F_ID);
    
    if(!deviceIDAssigned){
        Serial.println("Device ID not assgiend");
        while (1);
    }

    ID = L9963F_ID;
    Serial.println("Device ID assgiend to L9963F");

    if(!L9963F_IsConnected(L9963F_ID)){
        Serial.println("L9963F not detected");
        while(1);
    }
    Serial.println("L9963F detected");


    if(!BMS_EnableVTREF()){
        Serial.println("VTREF not enabled, check the register 0x0F");
        while(1);
    }
    Serial.println("VTREF Enabled");

    if(!BMS_SettingThresholds()){
        Serial.println("Failed to set thresholds");
        while(1);
    }
    Serial.println("Thresholds set");
    
    if(!BMS_DisableSleep()){
        Serial.println("failed to disable sleep");
        while(1);
    }
    Serial.println("Sleep disabled set");

    if(!BMS_DisableCellBalancing()){
        Serial.println("Failed to disable cell balancing");
        while(1);
    }
    Serial.println("Cell balancing disabled");

    if(!BMS_SetNumberOfCells(numberOfcells)){
        Serial.println("Failed to enable cell measurements");
        while(1);
    }
    Serial.println("Cell measurements enabled for " + String(numberOfcells) + " cells");

    if(!BMS_EnableCurrentMeasurement()){
        Serial.println("Current ADC not enabled");
        while(1);
    }
    Serial.println("Current ADC enabled");

    //Delay to ensure everything is set up
    delayMicroseconds(100);

    //if(!BMS_ErrorRead()){
    //    Serial.println("Errors was read on Faults1 and Faults2 registers");
    //    
     //
    //    while(1);
    //}
    //Serial.println("No errors was read on Faults1 and Faults2 registers");

    Serial.println("Setup of L9963F complete");
}

//Enables the VTREF, which is needed for the voltage measurements
boolean BMS_EnableVTREF(){
    //Reads the register that holdes the VTREF enable bit, and sets it to 1
    uint32_t registerData = L9963F_ReadRegister(ID, REG_VTREF);
    registerData |= (1UL << 17);
    boolean writeSuccesFlag = L9963F_WriteRegister(ID, REG_VTREF, registerData);

    //Checks if the data in the register is as expected
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_VTREF);
    if(!(registerData == registerDataCheck)){
        return false;

    }

    return writeSuccesFlag;
}

//Sets the thresholds for the L9963F
//This includes overvoltage, undervoltage, overcurrent, overcurrent and more
boolean BMS_SettingThresholds(){
    //Sets the threshold for the undervoltage (2.5V = 0x6E) and overvoltage (4.2V = 0xB9) (using the conversion voltage/0.022784 = Decimal value)
    uint32_t registerData = L9963F_ReadRegister(ID, REG_VCELL_THRESH_UV_OV);
    registerData |= (0xB9 << 8);
    registerData |= (0x6E << 0);
    boolean OVUVCell_Flag = L9963F_WriteRegister(ID, REG_VCELL_THRESH_UV_OV, registerData);
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_VCELL_THRESH_UV_OV);

    //Check that the written data matches the read data
    if(!(registerDataCheck == registerData)){
        Serial.println("Read register data does not match written data - For cell OV and UV");
        for(int i = 17; i >= 0; i--) Serial.print((registerData >> i) & 1);
        for(int i = 17; i >= 0; i--) Serial.print((registerDataCheck >> i) & 1);
        return false;
    }

    //Sets the threshold for the undervoltage (17.5V = 0x30) and over voltage (29.4V = 0x51) of the battery stack (using the conversion voltage/0.364544 = Decimal value)
    registerData = L9963F_ReadRegister(ID, REG_VBATT_SUM_TH);
    registerData |= (0x51 << 8);
    registerData |= (0x30 << 0);
    boolean OVUVStack_Flag = L9963F_WriteRegister(ID, REG_VBATT_SUM_TH, registerData);
    registerDataCheck = L9963F_ReadRegister(ID, REG_VBATT_SUM_TH);
    
    //Check that the written data matches the read data
    if(!(registerDataCheck == registerData)){
        Serial.println("Read register data does not match written data - For stack OV and UV");
        for(int i = 17; i >= 0; i--) Serial.print((registerData >> i) & 1);
        for(int i = 17; i >= 0; i--) Serial.print((registerDataCheck >> i) & 1);
        return false;
    }

    //Sets the threshold for the overcurrent (500mA = 0x92DA) (using the conversion ((current*RSENSE) /1.33µV) = Decimal value)
    registerData = L9963F_ReadRegister(ID, REG_CSA_THRESH_NORM);
    registerData |= (0x92DA << 0); 
    boolean OCStack_Flag = L9963F_WriteRegister(ID, REG_CSA_THRESH_NORM, registerData);
    registerDataCheck = L9963F_ReadRegister(ID, REG_CSA_THRESH_NORM);
    
    //Check that the written data matches the read data
    if(!(registerDataCheck == registerData)){
        Serial.println("Read register data does not match written data - For stack OC");
        for(int i = 17; i >= 0; i--) Serial.print((registerData >> i) & 1);
        Serial.println();
        for(int i = 17; i >= 0; i--) Serial.print((registerDataCheck >> i) & 1);
        return false;
    }

    return (OVUVCell_Flag && OVUVStack_Flag && OCStack_Flag);
}


boolean BMS_DisableSleep(){
    //Reads the register which holdes the sleep parameter
    uint32_t registerData = L9963F_ReadRegister(ID, REG_fastch_baluv);

    //Sets the top to bits to 11, which gives a communications timeout of 2048 ms
    registerData |= (0b11 << 16);
    boolean writeSuccesFlag = L9963F_WriteRegister(ID, REG_fastch_baluv, registerData);

    //Checks if the data written to the register matches the new data in the register
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_fastch_baluv);
    if(!(registerData == registerDataCheck)){
        return false;
    }

    return writeSuccesFlag;
}

/*
//Sets the sleep timer to the maximum
boolean BMS_DisableSleep(){
    //Reads the register which holdes the sleep parameter
    uint32_t registerData = L9963F_ReadRegister(ID, REG_BAL_1);

    //Sets the 17'th bit to 0, which disable the communication sleep parameter
    registerData &= ~(1UL << 17);
    boolean writeSuccesFlag = L9963F_WriteRegister(ID, REG_BAL_1, registerData);

    //Checks if the data written to the register matches the new data in the register
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_BAL_1);
    if(!(registerData == registerDataCheck)){
        return false;
    }

    return writeSuccesFlag;
}
*/

//Disables the balancing of the cells
boolean BMS_DisableCellBalancing(){
    //Reads registers that are related to balancing of the cells 
    uint32_t registerData_BAL_1 = L9963F_ReadRegister(ID, REG_BAL_1);
    uint32_t registerDataBalCell14_7act = L9963F_ReadRegister(ID, REG_BalCell14_7act);
    uint32_t registerDataBalCell6_1act = L9963F_ReadRegister(ID, REG_BalCell6_1act);

    //Checks if valid data is passed
    if(registerDataBalCell14_7act == 0xFFFFFFFF || registerDataBalCell6_1act == 0xFFFFFFFF || registerData_BAL_1 == 0xFFFFFFFF){
        return false;
    }

    //Clears the silent balancing bit   
    registerData_BAL_1 &= ~(1UL << 16);
    
    //Sets the two bal_start/bal_stop bits to 01 which stops balancing
    registerData_BAL_1 &= ~(1UL << 15);
    registerData_BAL_1 |= (1UL << 14);
    
    //Clears the balancing bits to 0, for bit 0 to 14
    registerDataBalCell14_7act &= ~(((1UL << 11) - 1) << 4);
    //Clears the balancing bits to 0, for bit 4 to 14
    registerDataBalCell6_1act &= ~(((1UL << 11) - 1) << 4);


    boolean writeSuccess = L9963F_WriteRegister(ID, REG_BAL_1, registerData_BAL_1) &&
                        L9963F_WriteRegister(ID, REG_BalCell14_7act, registerDataBalCell14_7act) &&
                        L9963F_WriteRegister(ID, REG_BalCell6_1act, registerDataBalCell6_1act);

    return writeSuccess;
}

//Enables ADC conversion on the specific cell
boolean BMS_SetNumberOfCells(uint8_t numberOfCells){
    //Checks that the number of batteries is within the range of 4 to 14 (13, do to error on measurement pin of cell 3)
    numberOfBatteries = numberOfCells;
    if(numberOfCells < 4 || numberOfCells > 13){
        Serial.println("At least four cells must be connected at places 1, 2, 13 and 14");
        Serial.println("No more than 13 cells can be enabled");
        Serial.println("Cells 3 is skipped do to error on the pin of the L9963F");
        return false;
    }
    
    //Enables the mandatory cells (1, 2, 13 and 14)
    EnableCellMask |= (1UL << 0);
    EnableCellMask |= (1UL << 1);
    EnableCellMask |= (1UL << 12);
    EnableCellMask |= (1UL << 13);

    //If there is connected more then 4 cells, skip cell 3 do to error, and set the remaning enable bits
    uint8_t additionalCells = numberOfCells - 4;
    for (uint8_t i = 0; i < additionalCells; i++){
        EnableCellMask |= (1UL << (i + 3));
    }
    boolean writeSuccessFlag = L9963F_WriteRegister(ID, REG_VCELLS_EN, EnableCellMask);

    // Check the register value.
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_VCELLS_EN);
    if (EnableCellMask != registerDataCheck){
        return false;
    }

    return writeSuccessFlag;
}

//Enables the current measurement ADC
boolean BMS_EnableCurrentMeasurement(){
    //Read the register that holes the coulomb counter that shall be enabled
    uint32_t registerData = L9963F_ReadRegister(ID, REG_CSA_GPIO_MSK);

    //Check for a communication error
    if(registerData == 0xFFFFFFFF){
        return false;
    }

    //Sets the 12'th bit to 1, which enables the current measurement
    registerData |= (1UL << 12);
    boolean writeSuccesFlag = L9963F_WriteRegister(ID, REG_CSA_GPIO_MSK, registerData);

    //Checks if the data in register matches the written data
    uint32_t registerDataCheck = L9963F_ReadRegister(ID, REG_CSA_GPIO_MSK);
    if(!(registerData == registerDataCheck)){
        return false;
    }

    return writeSuccesFlag;
}

//Checks the OVR LATCH register that latches on errors
//Is only used to clear errors and debugging
boolean BMS_OVR_LATCH_Read(){
    Serial.println("Check for OVR_LATCH");
    uint32_t registerData;
    uint32_t timeout;

    //Check whether OVR_LATCH is set.
    registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);
    uint32_t OVR_LATCH_MASK = (1UL << 13);
    if ((registerData & OVR_LATCH_MASK) == 0UL){
        /* OVR_LATCH is not set. */
        Serial.println("OVR_LATCH not set");
        return true;
    }

    //Wait for the Configuration Override routine to finish. By reading the DUTY_ON bi, which goes low when the overide is done
    timeout = 100000;
    uint32_t DUTY_ON_MASK = (1UL << DUTY_ON_BIT);
    while((registerData & DUTY_ON_MASK) != 0UL){
        if (timeout == 0UL){
            return false;
        }

        timeout--;
        registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);
    }

    //Read the different fault registers to validate the error
    uint32_t faults1 = L9963F_ReadRegister(ID, REG_Faults1); 
    uint32_t faults2 = L9963F_ReadRegister(ID, REG_Faults2);
    uint32_t bal_open = L9963F_ReadRegister(ID, 0x3E);
    uint32_t cell_open = L9963F_ReadRegister(ID, 0x42);
    uint32_t cell_uv = L9963F_ReadRegister(ID, 0x43);
    uint32_t cell_ov = L9963F_ReadRegister(ID, 0x44);
    uint32_t gpio_faults = L9963F_ReadRegister(ID, 0x45);
    uint32_t cell_bal_uv = L9963F_ReadRegister(ID, 0x46);
    for(int i = 17; i >= 0; i--) Serial.print((faults1 >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((faults2 >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((cell_uv >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((cell_ov >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((cell_bal_uv >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((cell_open >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((bal_open >> i) & 1);
    Serial.println();
    for(int i = 17; i >= 0; i--) Serial.print((gpio_faults >> i) & 1);
    Serial.println();


    //Starts an on-demand conversion by setting SOC bit to 1, and CONF_CYCLIC_EN bit to 0. Both are set in the same write
    //This clears the OVR_LATCH error
    registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);
    uint32_t CONF_CYCLIC_EN_MASK = (1UL << 13U);
    registerData &= ~CONF_CYCLIC_EN_MASK;
    uint32_t SOC_MASK = (1UL << SOC_BIT);
    registerData |= SOC_MASK;
    L9963F_WriteRegister(ID, REG_ADCV_CONV, registerData);

    //Wait for the on demand conversion to finish
    timeout = 100000UL;
    registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);
    while((((registerData & DUTY_ON_MASK) != 0UL) || ((registerData & SOC_MASK) != 0UL))){
        if (timeout == 0UL){
            return false;
        }
        timeout--;
        registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);
    }

    //If the OVR_LATCH error is still set, the fault is detected again
    if ((registerData & OVR_LATCH_MASK) != 0UL) {
        return false;
    }

    //Read the faults registers again to clear any latched errors
    L9963F_ReadRegister(ID, REG_Faults1); 
    L9963F_ReadRegister(ID, REG_Faults2);
    L9963F_ReadRegister(ID, 0x3E);
    L9963F_ReadRegister(ID, 0x42);
    L9963F_ReadRegister(ID, 0x43);
    L9963F_ReadRegister(ID, 0x44);
    L9963F_ReadRegister(ID, 0x45);
    L9963F_ReadRegister(ID, 0x46);

    return true;
}

//Reads the error registers two times as some errors are only clreared during reads
boolean BMS_ErrorRead(){
    boolean FaultsFlag;
    //Reads the two faults registers two times, as errors are only cleared after being read
    uint32_t Faults1Data = L9963F_ReadRegister(ID, REG_Faults1);
    uint32_t Faults2Data = L9963F_ReadRegister(ID, REG_Faults2);
    Faults1Data = L9963F_ReadRegister(ID, REG_Faults1); 
    Faults2Data = L9963F_ReadRegister(ID, REG_Faults2); 

    //Checks for errors
    if(!(Faults1Data == 0x00) && (Faults2Data == 0x1000)){
        FaultsFlag = false;
        for(int i = 17; i >= 0; i--) Serial.print((Faults1Data >> i) & 1);
        Serial.println();
        for(int i = 17; i >= 0; i--) Serial.print((Faults2Data >> i) & 1);
        Serial.println();

    } else{
        FaultsFlag = true;
    }

    return FaultsFlag;
}

//Starts a Synchronized measurement
boolean BMS_StartSynchronizedMeasurement(){
    //Reads the register that holdes the ADC configuration bits
    uint32_t registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);

    //Check for communication error
    if(registerData == 0xFFFFFFFF){
        return false;
    }

    //Clear the bits taht are related to cyclic conversion, GPIO conversion, balancing and hardware checks
    uint32_t clear_mask = (1UL << 4) | (1UL << 5) | (1UL << 6) | (1UL << 7) | (1UL << 8) | (1UL << 13);
    registerData &= ~clear_mask;
    //Sets the SOC BIT which triggers an on demand conversion
    registerData |= (1UL << 15);

    return L9963F_WriteRegister(ID, REG_ADCV_CONV, registerData);
}

//Waits for conversion to finish
boolean BMS_WaitForConversion(uint32_t timeoutMs){
    uint32_t startTime = millis();

    //Checks that communiation is not timed out
    while((millis() - startTime) < timeoutMs){
        if(BMS_ConversionComplete()){
            
            return true;
        }
        
        delayMicroseconds(10);
    }

    Serial.println("Waiting for conversion timed out");

    return false;
}

//Conversion flag that tells when the measurement is done
boolean BMS_ConversionComplete(){
    uint32_t registerData = L9963F_ReadRegister(ID, REG_ADCV_CONV);

    if(registerData == 0xFFFFFFFF){
        return false;
    }
    //Checks if the DUTY_ON bit is high, which means the conversion is still happening
    boolean conversionRunning = (registerData & (1UL << DUTY_ON_BIT)) != 0;
    return !conversionRunning;
}

//Reads the registers of all cell voltages
void BMS_ReadAllCellVoltage(float* cellVoltages){
    uint8_t index = 0;

    //Loops through all the cells that is enabled
    for(uint8_t cell = 1; cell <= 14; cell++){
        if(EnableCellMask & (1UL << (cell - 1))){
            cellVoltages[index++] = BMS_ReadCellVoltage(cell);
        }
    }
}

//Reads the voltage stored on a specific register
float BMS_ReadCellVoltage(uint8_t cellNumber){
    //Checks if the cellNumber is valid, returns zero if not
    if(cellNumber < 1 || cellNumber > 14){
        return -1;
    }

    //The first cell voltage is stored on 0x21, second is 0x22, and so on, while the last is 0x2E,
    uint8_t address = 0x21 + (cellNumber-1);

    //Returns the data stored on register
    uint32_t registerData = L9963F_ReadRegister(ID, address);

    if(registerData == 0xFFFFFFFF){
        return NAN;
    }

    //Converts the register data to an voltage
    uint16_t adcCode = registerData & 0xFFFF;
    float cellVoltage = ((float)adcCode) * VCellRes;

    return cellVoltage;
}

//Reads the register of the current
//Current measurements stored in this register is syched to voltage measurements on the cells
float BMS_ReadCurrent(){
    //Gets the raw data from the register
    uint32_t rawData = L9963F_ReadRegister(ID, REG_IBATTERY_SYNCH);
    if(rawData == 0xFFFFFFFF){
        return NAN;
    }

    //Sign-extend the 18-bit two's-complement value
    int32_t signedCode;
    if(rawData & (1UL << 17)){
        signedCode = (int32_t)(rawData | 0xFFFC0000);
    }
    else{
        signedCode = (int32_t)rawData;
    }

    //Conversion from signedCode to Amps
    float Vsense = ((float)signedCode * VISENSE_RES);
    float current = Vsense / RSHUNT;
    
    //The current is multiplied by 136.017 to compensate for the error on the shunt resistor
    return current*136.017; 
}

boolean BMS_KeepAlive() {
    static uint32_t last = 0;
    uint32_t now = millis();
    if (now - last < KEEPALIVE_PERIOD_MS) return true;   // not due yet, not an error
    last = now;

    uint32_t fsm = L9963F_ReadRegister(ID, REG_FSM);     // adjust to your function's signature
    uint8_t state = (fsm >> 8) & FSM_STATUS_MASK;

    if (state != FSM_NORMAL) {
        Serial.print("BMS not in Normal state, FSMstatus = 0x");
        Serial.println(state, HEX);
        // re-run wake-up + address assignment here
        return false;
    }
    return true;
}
