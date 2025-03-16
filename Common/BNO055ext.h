#ifndef BNO055ext_H
#define	BNO055ext_H

#include <stdint.h>

#include <BNO055.h>

/**
 * @brief Initialize BNO055 sensor in a certain mode and units
 * @param mode Mode to start the sensor in
 * @param units Units to start the sensor in
 * @return [SUCCESS, ERROR]
 */
int8_t BNO055_InitInMode(uint8_t mode, uint8_t units);

/**
 * @brief Print the results of the Power On Self Test (POST) 
 */
void BNO055_POST(void);

/**
 * @brief Changes the BNO055 to a different mode
 * @param mode new mode to set
 * @return the previous mode
 */
uint8_t BNO055_SetMode(uint8_t mode);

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
 * @brief Reset the axis and sign maps to default values
 */
void BNO055_ResetRemaps(void);

/**
 * @brief Set up the accelerometer Any Motion interrupt (Not fully tested)
 * @param axis Axis to use. Combinations are allowed (0b001 = x, 0b010 = y, 0b100 = z)
 * @param threshold Threshold value
 * @param duration Duration axis needs to be above threshold (2 bits only)
 */
void BNO055_ConfigAccAMInt(uint8_t axis, uint8_t threshold, uint8_t duration);

/**
 * @brief Run the calibration procedure. Sensor need to be rotated slowly into multiple positions and remain stable in some positions. Prints calibration status during this process. Fully calibrated when all values are 3.
 */
void BNO055_Calibrate(void);

/**
 * @brief Prints the calibration variables
 */
void BNO055_printCalibrationVars(void);

/**
 * @brief Load the calibration variables into the BNO055 registers
 * @param Radius Accelerometer and magnetometer radius calibration
 * @param Gyro Gyroscope offset calibration
 * @param Acc Accelerometer offset calibration
 * @param Mag Magnetometer offset calibration
 */
void BNO055_LoadCalibrationVars(int16_t Radius[2], int16_t Gyro[3], int16_t Acc[3], int16_t Mag[3]);

/**
 * @brief Read the calibrations status register
 * @return Calibration status
 */
uint8_t BNO055_ReadCalStatus(void);

/**
 * @brief Reads magnetometer radius calibration
 * @return Magnetometer radius
 */
int BNO055_ReadMagRadius(void);

/**
 * @brief Reads accelerometer radius calibration
 * @return Accelerometer radius
 */
int BNO055_ReadAccRadius(void);

/**
 * @brief Read gyroscope offset calibration variables
 * @param offset Array of x, y, z gyroscope offsets
 */
void BNO055_ReadGyroOffsets(int16_t offsets[3]);

/**
 * @brief Read magnetometer offset calibration variables
 * @param offset Array of x, y, z magnetometer offsets
 */
void BNO055_ReadMagOffsets(int16_t offsets[3]);

/**
 * @brief Read accelerometer offset calibration variables
 * @param offset Array of x, y, z accelerometer offsets
 */
void BNO055_ReadAccOffsets(int16_t offsets[3]);

/**
 * @brief Set magnetometer radius calibration
 */
void BNO055_SetMagRadius(int16_t norm);

/**
 * @brief Set accelerometer radius calibration
 */
void BNO055_SetAccRadius(int16_t norm);

/**
 * @brief Set gyroscope offset calibration registers
 */
void BNO055_SetGyroOffsets(int16_t offsets[3]);

/**
 * @brief Set magnetometer offset calibration registers
 */
void BNO055_SetMagOffsets(int16_t offsets[3]);

/**
 * @brief Set accelerometer offset calibration registers
 */
void BNO055_SetAccOffsets(int16_t offsets[3]);

/**
 * @brief Reads raw Euler roll angle 
 * @return Raw Euler roll angle
 */
int BNO055_ReadEulerRoll(void);

/**
 * @brief Reads raw Euler pitch angle 
 * @return Raw Euler pitch angle
 */
int BNO055_ReadEulerPitch(void);

/**
 * @brief Reads raw Euler yaw angle 
 * @return Raw Euler yaw angle
 */
int BNO055_ReadEulerYaw(void);

/**
 * @brief Read raw quaternion data
 * @param quat Array of quaternion data [w, x, y, z]
 */
void BNO055_ReadQuaternion(int quat[4]);

/**
 * @brief Read raw linear acceleration in the x axis
 * @return X axis linear acceleration
 */
int BNO055_ReadLinearAccelX(void);

/**
 * @brief Read raw linear acceleration in the y axis
 * @return Y axis linear acceleration
 */
int BNO055_ReadLinearAccelY(void);

/**
 * @brief Read raw linear acceleration in the z axis
 * @return Z axis linear acceleration
 */
int BNO055_ReadLinearAccelZ(void);

/**
 * @brief Read raw linear acceleration for all three axes 
 * @param x Pointer to store x axis linear acceleration data in
 * @param y Pointer to store y axis linear acceleration data in
 * @param z Pointer to store z axis linear acceleration data in
 */
void BNO055_ReadLinearAccels(int* x, int* y, int* z);

/**
 * @brief Read raw gravity for all three axes
 * @param x Pointer to store x axis gravity data in
 * @param y Pointer to store y axis gravity data in
 * @param z Pointer to store z axis gravity data in
 */
void BNO055_ReadGravity(int* x, int* y, int* z);


#endif