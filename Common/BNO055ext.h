#ifndef BNO055ext_H
#define	BNO055ext_H

#include <stdint.h>

#include <BNO055.h>

/**
 * @brief Changes the BNO055 to a different mode
 * @param mode new mode to set
 * @return the previous mode
 */
uint8_t BNO055_SetMode(uint8_t mode);

/**
 * @brief Prints the calibration variables 
 */
void BNO055_printCalibrationVars(void);

/**
 * @brief Run the calibration procedure. Sensor need to be rotated slowly into multiple positions and remain stable in some positions. Prints calibration status during this process. Fully calibrated when all values are 3.
 */
void BNO055_Calibrate(void);


// void BNO055_LoadCalibrationVars(int MagRadius, int AccRadius);

int BNO055_ReadEulerRoll(void);
int BNO055_ReadEulerPitch(void);
int BNO055_ReadEulerYaw(void);

int BNO055_ReadCalStatus(void);

int BNO055_ReadMagRadius(void);
int BNO055_ReadAccRadius(void);

int BNO055_ReadGyroOffsetX(void);
int BNO055_ReadGyroOffsetY(void);
int BNO055_ReadGyroOffsetZ(void);

void BNO055_ReadGyroOffsets(int* x, int* y, int* z);

int BNO055_ReadMagOffsetX(void);
int BNO055_ReadMagOffsetY(void);
int BNO055_ReadMagOffsetZ(void);

void BNO055_ReadMagOffsets(int* x, int* y, int* z);

int BNO055_ReadAccOffsetX(void);
int BNO055_ReadAccOffsetY(void);
int BNO055_ReadAccOffsetZ(void);

void BNO055_ReadAccOffsets(int* x, int* y, int* z);

void BNO055_SetMagRadius(int norm);
void BNO055_SetAccRadius(int norm);

void BNO055_SetGyroOffsets(int x, int y, int z);
void BNO055_SetMagOffsets(int x, int y, int z);
void BNO055_SetAccOffsets(int x, int y, int z);

void BNO055_ReadLinearAccels(int* x, int* y, int* z);

void BNO055_SetUnits(uint8_t units);

void BNO055_SetAxisRemap(uint8_t x, uint8_t y, uint8_t z);

void BNO055_SetAxisSign(uint8_t x, uint8_t y, uint8_t z);


void BNO055_ResetRemaps(void);

#endif