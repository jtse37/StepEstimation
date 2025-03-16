#ifndef BNO055ext_H
#define	BNO055ext_H

#include <stdint.h>

#include <BNO055.h>


int8_t BNO055_InitInMode(uint8_t mode, uint8_t units);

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

void BNO055_POST(void);


void BNO055_LoadCalibrationVars(int16_t Radius[], int16_t Gyro[], int16_t Acc[], int16_t Mag[]);

int BNO055_ReadEulerRoll(void);
int BNO055_ReadEulerPitch(void);
int BNO055_ReadEulerYaw(void);

int BNO055_ReadCalStatus(void);

int BNO055_ReadMagRadius(void);
int BNO055_ReadAccRadius(void);

int BNO055_ReadGyroOffsetX(void);
int BNO055_ReadGyroOffsetY(void);
int BNO055_ReadGyroOffsetZ(void);

void BNO055_ReadGyroOffsets(int16_t* x, int16_t* y, int16_t* z);

int BNO055_ReadMagOffsetX(void);
int BNO055_ReadMagOffsetY(void);
int BNO055_ReadMagOffsetZ(void);

void BNO055_ReadMagOffsets(int16_t* x, int16_t* y, int16_t* z);

int BNO055_ReadAccOffsetX(void);
int BNO055_ReadAccOffsetY(void);
int BNO055_ReadAccOffsetZ(void);

void BNO055_ReadAccOffsets(int16_t* x, int16_t* y, int16_t* z);

void BNO055_SetMagRadius(int16_t norm);
void BNO055_SetAccRadius(int16_t norm);

void BNO055_SetGyroOffsets(int16_t x, int16_t y, int16_t z);
void BNO055_SetMagOffsets(int16_t x, int16_t y, int16_t z);
void BNO055_SetAccOffsets(int16_t x, int16_t y, int16_t z);

int BNO055_ReadLinearAccelX(void);
int BNO055_ReadLinearAccelY(void);
int BNO055_ReadLinearAccelZ(void);

void BNO055_ReadLinearAccels(int* x, int* y, int* z);

/**
 * @brief Set the units
 * @param a Accelerometer units (0 = m/s^2, 1 = mg)
 * @param g Gyroscope units (0 = deg/s, 1 = rad/s)
 * @param e Euler angle units (0 = deg, 1 = rad)
 * @param t Temperature units (0 = C, 1 = F)
 * @param o Orientation mode (0 = windows, 1 = android)
 */
void BNO055_SetUnits(uint8_t a, uint8_t g, uint8_t e, uint8_t t, uint8_t o);

/**
 * @brief Remap an axis to another (0b00 = x, 0b01 = y, 0b10 = z)
 * @param x Axis to remap x to
 * @param y Axis to remap y to
 * @param z Axis to remap z to
 */
void BNO055_SetAxisRemap(uint8_t x, uint8_t y, uint8_t z);

/**
 * @brief Change the sign for an axis (0 = positive, 1 = negative)
 * @param x Sign for x axis
 * @param y Sign for y axis
 * @param z Sign for z axis
 */
void BNO055_SetAxisSign(uint8_t x, uint8_t y, uint8_t z);

/**
 * @brief Resets the axis and sign maps to default values
 */
void BNO055_ResetRemaps(void);



void BNO055_ConfigAccAMInt(uint8_t axis, uint8_t threshold, uint8_t duration);

#endif