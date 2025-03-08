/**
 * @file    BNO055.h
 *
 * Software module to communicate with the IMU over I2C.
 * Provides access to each raw sensor axis along with raw temperature.
 *
 * @author  Aaron Hunter
 * @author  Adam Korycki
 *
 * @date    11 Apr 2022
 */

 #ifndef BNO055_H
 #define	BNO055_H

 #include <stdint.h>


 /*  MODULE-LEVEL DEFINITIONS, MACROS    */
 /** BNO055 Address A: when ADR (COM3) pin is tied to ground (default). **/
 #define BNO055_ADDRESS_A (0x28)
 /** BNO055 Address B: when ADR (COM3) pin is tied to +3.3V. **/
 #define BNO055_ADDRESS_B (0x29)
 /** BNO055 ID **/
 #define BNO055_ID (0xA0)
 // Page numbers.
 #define BNO055_PAGE0 0
 #define BNO055_PAGE1 1
 /** Sensor configuration values:
  * ACC_PWR_Mode <2:0> ACC_BW <2:0> ACC_Range <1:0>
  * 64Hz [GYR_Config_0]: xx110xxxb | 250 dps [GYR_Config_0]: xxxxx011b
  **/
 #define ACC_CONFIG_PARAMS (0x18) // +/-2g, 62.5 Hz BW
 #define GYRO_CONFIG_PARAMS_0 (0x33)
 #define UNITS_PARAM (0x01)

 /** Operation mode settings **/
 static enum{
     OPERATION_MODE_CONFIG = 0X00,
     OPERATION_MODE_ACCONLY = 0X01,
     OPERATION_MODE_MAGONLY = 0X02,
     OPERATION_MODE_GYRONLY = 0X03,
     OPERATION_MODE_ACCMAG = 0X04,
     OPERATION_MODE_ACCGYRO = 0X05,
     OPERATION_MODE_MAGGYRO = 0X06,
     OPERATION_MODE_AMG = 0X07,
     OPERATION_MODE_IMUPLUS = 0X08,
     OPERATION_MODE_COMPASS = 0X09,
     OPERATION_MODE_M4G = 0X0A,
     OPERATION_MODE_NDOF_FMC_OFF = 0X0B,
     OPERATION_MODE_NDOF = 0X0C
 } BNO055_opmode;


 /*  PROTOTYPES  */
 /** BNO055_Init()
  *
  * Initializes the BNO055 for usage.
  * Sensors will be at:
  *  + Accel: 2g
  *  + Gyro: 250dps
  *
  * @return  (int8_t)    [SUCCESS, ERROR]
  */
 int8_t BNO055_Init(void);

 /** BNO055_ReadAccelX()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadAccelX(void);

 /** BNO055_ReadAccelY()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadAccelY(void);

 /**
  * BNO055_ReadAccelZ()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadAccelZ(void);

 /** BNO055_ReadGyroX()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadGyroX(void);

 /** BNO055_ReadGyroY()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadGyroY(void);

 /** BNO055_ReadGyroZ()
  *
  * Reads sensor axis as given by name.
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadGyroZ(void);

 /** BNO055_ReadMagX()
  *
  * Reads sensor axis as given by name.
  *
  * @return  (int)   Returns raw sensor reading as an int.
  */
 int BNO055_ReadMagX(void);

 /** BNO055_ReadMagY()
  *
  * Reads sensor axis as given by name.
  *
  * @return  (int)   Returns raw sensor reading as an int.
  */
 int BNO055_ReadMagY(void);

 /** BNO055_ReadMagZ()
  *
  * Reads sensor axis as given by name
  *
  * @return	(int)	Returns raw sensor reading as an int.
  */
 int BNO055_ReadMagZ(void);

 /** BNO055_ReadTemp()
  *
  * @brief Reads sensor axis as given by name.
  *
  * @return  (int)   Returns raw sensor reading as an int.
  */
 int BNO055_ReadTemp(void);


 int BNO055_ReadEulerRoll(void);
 int BNO055_ReadEulerPitch(void);
 int BNO055_ReadEulerYaw(void);

 int BNO055_ReadCalStatus(void);

 int BNO055_ReadMagRadius(void);
 int BNO055_ReadAccRadius(void);

 //wasn't in previously?
 void BNO055_SetGyroOffsets(int x, int y, int z);
 void BNO055_SetMagOffsets(int x, int y, int z);
 void BNO055_SetAccOffsets(int x, int y, int z);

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

 void BNO055_ReadLinearAccels(int* x, int* y, int* z);

 uint8_t BNO055_SetMode(uint8_t mode);



 #endif  /*  BNO055_H    */
