/**
 * @file    BNO055ext.c

 * @author  Alexander Rochelle
 * @author  James Tse
 *
 * @date   2025-03
 */

#include <stdio.h>
#include <I2C.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <timers.h>
#include <Board.h>


/*  MODULE-LEVEL DEFINITIONS, MACROS    */
// Boolean defines for TRUE, FALSE, SUCCESS and ERROR.
#ifndef FALSE
#define FALSE ((int8_t) 0)
#endif  /*  FALSE   */
#ifndef TRUE
#define TRUE ((int8_t) 1)
#endif  /*  TRUE    */
#ifndef ERROR
#define ERROR ((int8_t) -1)
#endif  /*  ERROR   */
#ifndef SUCCESS
#define SUCCESS ((int8_t) 1)
#endif  /*  SUCCESS */

/**
 * Register address copied from Adafruit Github
 * https://github.com/adafruit/Adafruit_BNO055/blob/master/Adafruit_BNO055.h
 */
static enum{
    /* PAGE0 REGISTER DEFINITION START*/
    BNO055_CHIP_ID_ADDR = 0x00,
    BNO055_ACCEL_REV_ID_ADDR = 0x01,
    BNO055_MAG_REV_ID_ADDR = 0x02,
    BNO055_GYRO_REV_ID_ADDR = 0x03,
    BNO055_SW_REV_ID_LSB_ADDR = 0x04,
    BNO055_SW_REV_ID_MSB_ADDR = 0x05,
    BNO055_BL_REV_ID_ADDR = 0X06,

    /* Page id register definition */
    BNO055_PAGE_ID_ADDR = 0X07,

    /* Accel data register */
    BNO055_ACC_DATA_X_LSB_ADDR = 0X08,
    BNO055_ACC_DATA_X_MSB_ADDR = 0X09,
    BNO055_ACC_DATA_Y_LSB_ADDR = 0X0A,
    BNO055_ACC_DATA_Y_MSB_ADDR = 0X0B,
    BNO055_ACC_DATA_Z_LSB_ADDR = 0X0C,
    BNO055_ACC_DATA_Z_MSB_ADDR = 0X0D,

    /* Mag data register */
    BNO055_MAG_DATA_X_LSB_ADDR = 0X0E,
    BNO055_MAG_DATA_X_MSB_ADDR = 0X0F,
    BNO055_MAG_DATA_Y_LSB_ADDR = 0X10,
    BNO055_MAG_DATA_Y_MSB_ADDR = 0X11,
    BNO055_MAG_DATA_Z_LSB_ADDR = 0X12,
    BNO055_MAG_DATA_Z_MSB_ADDR = 0X13,

    /* Gyro data registers */
    BNO055_GYR_DATA_X_LSB_ADDR = 0X14,
    BNO055_GYR_DATA_X_MSB_ADDR = 0X15,
    BNO055_GYR_DATA_Y_LSB_ADDR = 0X16,
    BNO055_GYR_DATA_Y_MSB_ADDR = 0X17,
    BNO055_GYR_DATA_Z_LSB_ADDR = 0X18,
    BNO055_GYR_DATA_Z_MSB_ADDR = 0X19,

    /* Euler data registers */
    BNO055_EULER_H_LSB_ADDR = 0X1A,
    BNO055_EULER_H_MSB_ADDR = 0X1B,
    BNO055_EULER_R_LSB_ADDR = 0X1C,
    BNO055_EULER_R_MSB_ADDR = 0X1D,
    BNO055_EULER_P_LSB_ADDR = 0X1E,
    BNO055_EULER_P_MSB_ADDR = 0X1F,

    /* Quaternion data registers */
    BNO055_QUATERNION_DATA_W_LSB_ADDR = 0X20,
    BNO055_QUATERNION_DATA_W_MSB_ADDR = 0X21,
    BNO055_QUATERNION_DATA_X_LSB_ADDR = 0X22,
    BNO055_QUATERNION_DATA_X_MSB_ADDR = 0X23,
    BNO055_QUATERNION_DATA_Y_LSB_ADDR = 0X24,
    BNO055_QUATERNION_DATA_Y_MSB_ADDR = 0X25,
    BNO055_QUATERNION_DATA_Z_LSB_ADDR = 0X26,
    BNO055_QUATERNION_DATA_Z_MSB_ADDR = 0X27,

    /* Linear acceleration data registers */
    BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR = 0X28,
    BNO055_LINEAR_ACCEL_DATA_X_MSB_ADDR = 0X29,
    BNO055_LINEAR_ACCEL_DATA_Y_LSB_ADDR = 0X2A,
    BNO055_LINEAR_ACCEL_DATA_Y_MSB_ADDR = 0X2B,
    BNO055_LINEAR_ACCEL_DATA_Z_LSB_ADDR = 0X2C,
    BNO055_LINEAR_ACCEL_DATA_Z_MSB_ADDR = 0X2D,

    /* Gravity data registers */
    BNO055_GRAVITY_DATA_X_LSB_ADDR = 0X2E,
    BNO055_GRAVITY_DATA_X_MSB_ADDR = 0X2F,
    BNO055_GRAVITY_DATA_Y_LSB_ADDR = 0X30,
    BNO055_GRAVITY_DATA_Y_MSB_ADDR = 0X31,
    BNO055_GRAVITY_DATA_Z_LSB_ADDR = 0X32,
    BNO055_GRAVITY_DATA_Z_MSB_ADDR = 0X33,

    /* Temperature data register */
    BNO055_TEMP_ADDR = 0X34,

    /* Status registers */
    BNO055_CALIB_STAT_ADDR = 0X35,
    BNO055_SELFTEST_RESULT_ADDR = 0X36,
    BNO055_INTR_STAT_ADDR = 0X37,

    BNO055_SYS_CLK_STAT_ADDR = 0X38,
    BNO055_SYS_STAT_ADDR = 0X39,
    BNO055_SYS_ERR_ADDR = 0X3A,

    /* Unit selection register */
    BNO055_UNIT_SEL_ADDR = 0X3B,

    /* Mode registers */
    BNO055_OPR_MODE_ADDR = 0X3D,
    BNO055_PWR_MODE_ADDR = 0X3E,

    BNO055_SYS_TRIGGER_ADDR = 0X3F,
    BNO055_TEMP_SOURCE_ADDR = 0X40,

    /* Axis remap registers */
    BNO055_AXIS_MAP_CONFIG_ADDR = 0X41,
    BNO055_AXIS_MAP_SIGN_ADDR = 0X42,

    /* SIC registers */
    BNO055_SIC_MATRIX_0_LSB_ADDR = 0X43,
    BNO055_SIC_MATRIX_0_MSB_ADDR = 0X44,
    BNO055_SIC_MATRIX_1_LSB_ADDR = 0X45,
    BNO055_SIC_MATRIX_1_MSB_ADDR = 0X46,
    BNO055_SIC_MATRIX_2_LSB_ADDR = 0X47,
    BNO055_SIC_MATRIX_2_MSB_ADDR = 0X48,
    BNO055_SIC_MATRIX_3_LSB_ADDR = 0X49,
    BNO055_SIC_MATRIX_3_MSB_ADDR = 0X4A,
    BNO055_SIC_MATRIX_4_LSB_ADDR = 0X4B,
    BNO055_SIC_MATRIX_4_MSB_ADDR = 0X4C,
    BNO055_SIC_MATRIX_5_LSB_ADDR = 0X4D,
    BNO055_SIC_MATRIX_5_MSB_ADDR = 0X4E,
    BNO055_SIC_MATRIX_6_LSB_ADDR = 0X4F,
    BNO055_SIC_MATRIX_6_MSB_ADDR = 0X50,
    BNO055_SIC_MATRIX_7_LSB_ADDR = 0X51,
    BNO055_SIC_MATRIX_7_MSB_ADDR = 0X52,
    BNO055_SIC_MATRIX_8_LSB_ADDR = 0X53,
    BNO055_SIC_MATRIX_8_MSB_ADDR = 0X54,

    /* Accelerometer Offset registers */
    ACC_OFFSET_X_LSB_ADDR = 0X55,
    ACC_OFFSET_X_MSB_ADDR = 0X56,
    ACC_OFFSET_Y_LSB_ADDR = 0X57,
    ACC_OFFSET_Y_MSB_ADDR = 0X58,
    ACC_OFFSET_Z_LSB_ADDR = 0X59,
    ACC_OFFSET_Z_MSB_ADDR = 0X5A,

    /* Magnetometer Offset registers */
    MAG_OFFSET_X_LSB_ADDR = 0X5B,
    MAG_OFFSET_X_MSB_ADDR = 0X5C,
    MAG_OFFSET_Y_LSB_ADDR = 0X5D,
    MAG_OFFSET_Y_MSB_ADDR = 0X5E,
    MAG_OFFSET_Z_LSB_ADDR = 0X5F,
    MAG_OFFSET_Z_MSB_ADDR = 0X60,

    /* Gyroscope Offset register s*/
    GYR_OFFSET_X_LSB_ADDR = 0X61,
    GYR_OFFSET_X_MSB_ADDR = 0X62,
    GYR_OFFSET_Y_LSB_ADDR = 0X63,
    GYR_OFFSET_Y_MSB_ADDR = 0X64,
    GYR_OFFSET_Z_LSB_ADDR = 0X65,
    GYR_OFFSET_Z_MSB_ADDR = 0X66,

    /* Radius registers */
    ACC_RADIUS_LSB_ADDR = 0X67,
    ACC_RADIUS_MSB_ADDR = 0X68,
    MAG_RADIUS_LSB_ADDR = 0X69,
    MAG_RADIUS_MSB_ADDR = 0X6A
} BNO055_P0_REGISTERS;

static enum{
    /* PAGE1 REGISTER DEFINITION START*/
    /*sensor configurations*/
    BNO055_ACC_CONFIG = 0x08,
    BNO055_MAG_CONFIG = 0x09,
    BNO055_GYR_CONFIG_0 = 0x0A,
    BNO055_GYR_CONFIG_1 = 0x0B,
    BNO055_ACC_SLEEP_CONFIG = 0x0C,
    BNO055_GYR_SLEEP_CONFIG = 0x0D,
    BNO055_INT_MSK = 0x0F,
    BNO055_INT_EN = 0x10,
    BNO055_ACC_AM_THRES = 0x11,
    BNO055_ACC_INT_SETTINGS = 0x12,
    BNO055_ACC_HG_DURATION = 0x13,
    BNO055_ACC_HG_THRES = 0x14,
    BNO055_ACC_NM_THRES = 0x15,
    BNO055_ACC_NM_SET = 0x16,
    BNO055_GYR_INT_SETTINGS = 0x17,
    BNO055_GYR_HR_X_SET = 0x18,
    BNO055_GYR_DUR_X = 0x19,
    BNO055_GYR_HR_Y_SET = 0x1A,
    BNO055_GYR_DUR_Y = 0x1B,
    BNO055_GYR_HR_Z_SET = 0x1C,
    BNO055_GYR_DUR_Z = 0x1D,
    BNO055_GYR_AM_THRES = 0x1E,
    BNO055_GYR_AM_SET = 0x1F
} BNO055_P1_REGISTERS;


extern void DelayMicros();// use function from original BNO055

/** BNO055 power settings */
static enum{
    POWER_MODE_NORMAL = 0X00,
    POWER_MODE_LOWPOWER = 0X01,
    POWER_MODE_SUSPEND = 0X02
} BNO055_powermode;


/**
 * @brief Initialize BNO055 sensor in a certain mode and units
 * @param mode Mode to start the sensor in
 * @param units Units to start the sensor in
 * @return [SUCCESS, ERROR]
 */
int8_t BNO055_InitInMode(uint8_t mode, uint8_t units){
    BOARD_Init(); // Initialize board and printf functionality.
    TIMER_Init(); // Initialize timer module for delay functions.
    if (I2C_Init() != SUCCESS){
        printf("I2C initialization error\r\n");
        return ERROR;
    }

    unsigned char byteReturn;
    // Delaying to ensure that successive programs do not glitch the sensor.
    DelayMicros(1000000);

    // Reset the device to allow for device reflashing without communication
    // breakdowns (they're always the same )':).
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_SYS_TRIGGER_ADDR, 0x20);
    DelayMicros(1000000);

    // Read chip ID to verify sensor connection.
    byteReturn = I2C_ReadRegister(BNO055_ADDRESS_A, BNO055_CHIP_ID_ADDR);
    if (byteReturn != BNO055_ID){
        return ERROR;
    }

    /**
     * Default state is in CONFIG_MODE. This is the only mode in which all the
     * writable register map entries can be changed. (Exceptions from this rule
     * are the interrupt registers (INT and INT_MSK) and the operation mode
     * register (OPR_MODE), which can be modified in any operation mode.)
     */
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_OPR_MODE_ADDR, OPERATION_MODE_CONFIG);
    // Delay between changing op modes > 19 msec.
    DelayMicros(25000);
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_PWR_MODE_ADDR, POWER_MODE_NORMAL);
    // Set the register page to page 1.
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_PAGE_ID_ADDR, BNO055_PAGE1);
    // Config gyro for 250 dps.
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_GYR_CONFIG_0, GYRO_CONFIG_PARAMS_0);
    // Config accelerometer to +/- 2g.
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_ACC_CONFIG, ACC_CONFIG_PARAMS);
    // Set the register page to page 0.
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_PAGE_ID_ADDR, BNO055_PAGE0);
    // Set units.
    DelayMicros(20000);
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_UNIT_SEL_ADDR, units);
    // Set operation mode to AMG.
    byteReturn = I2C_WriteReg(BNO055_ADDRESS_A, BNO055_OPR_MODE_ADDR, mode);
    DelayMicros(30000);
    return byteReturn;

}

/**
 * @brief Print the results of the Power On Self Test (POST) 
 */
void BNO055_POST(void){
    uint8_t res = I2C_ReadRegister(BNO055_ADDRESS_A, BNO055_SELFTEST_RESULT_ADDR);
    printf("POST result: 0x%x\n\n", res);
}

/**
 * @brief Sets the mode for the BNO055 to operate in
 * @param mode The mode to set
 * @return The previous mode
 */
uint8_t BNO055_SetMode(uint8_t mode){
    uint8_t currentMode = I2C_ReadRegister(BNO055_ADDRESS_A, BNO055_OPR_MODE_ADDR);
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_OPR_MODE_ADDR, mode);
    DelayMicros(30000);
    return currentMode;
}

/**
 * @brief Set the units
 * @param a Accelerometer units (0 = m/s^2, 1 = mg)
 * @param g Gyroscope units (0 = deg/s, 1 = rad/s)
 * @param e Euler angle units (0 = deg, 1 = rad)
 * @param t Temperature units (0 = C, 1 = F)
 * @param o Orientation mode (0 = windows, 1 = android)
 */
void BNO055_SetUnits(uint8_t a, uint8_t g, uint8_t e, uint8_t t, uint8_t o){
    uint8_t units = (a & 0x1) | (g & 0x1)<<1 | (e & 0x1)<<2 | (t & 0x1)<<4 | (o&0x1)<<7;
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_UNIT_SEL_ADDR, units);
}

/**
 * @brief Remap an axis to another (0b00 = x, 0b01 = y, 0b10 = z)
 * @param x Axis to remap x to
 * @param y Axis to remap y to
 * @param z Axis to remap z to
 */
void BNO055_SetAxisRemap(uint8_t x, uint8_t y, uint8_t z){
    uint8_t remaps = (x & 0x3) | (y & 0x3)<<2 | (z & 0x3)<<4;
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_AXIS_MAP_CONFIG_ADDR, remaps);
}

/**
 * @brief Change the sign for an axis (0 = positive, 1 = negative)
 * @param x Sign for x axis
 * @param y Sign for y axis
 * @param z Sign for z axis
 */
void BNO055_SetAxisSign(uint8_t x, uint8_t y, uint8_t z){
    uint8_t signs = (z & 0x1) | (y & 0x1)<<1 | (x & 0x1)<<2;
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_AXIS_MAP_SIGN_ADDR, signs);
}

/**
 * @brief Reset the axis and sign maps to default values
 */
void BNO055_ResetRemaps(void){
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_AXIS_MAP_CONFIG_ADDR, 0x24);
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_AXIS_MAP_SIGN_ADDR, 0x00);
}

/**
 * @brief Set up the accelerometer Any Motion interrupt (Not fully tested)
 * @param axis Axis to use. Combinations are allowed (0b001 = x, 0b010 = y, 0b100 = z)
 * @param threshold Threshold value
 * @param duration Duration axis needs to be above threshold (2 bits only)
 */
void BNO055_ConfigAccAMInt(uint8_t axis, uint8_t threshold, uint8_t duration){
    uint8_t intConfig = (duration & 0x3) | (axis & 0x7)<<2;
    if(I2C_ReadRegister(BNO055_ADDRESS_A, BNO055_PAGE_ID_ADDR) == 0x00){
        I2C_WriteReg(BNO055_ADDRESS_A, BNO055_PAGE_ID_ADDR, BNO055_PAGE1);
    }
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_ACC_INT_SETTINGS, intConfig);
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_ACC_AM_THRES, threshold);
    I2C_WriteReg(BNO055_ADDRESS_A, BNO055_PAGE_ID_ADDR, BNO055_PAGE0);
}

/**
 * @brief Run the calibration procedure
 */
void BNO055_Calibrate(void){
    //read current calibration status
    uint8_t status = BNO055_ReadCalStatus();
    uint8_t sys = (status & 0b11000000) >> 6;
    uint8_t gyro = (status & 0b00110000) >> 4;
    uint8_t acc = (status & 0b00001100) >> 2;
    uint8_t mag = status & 0b00000011;

    // keep going until fully calibrated
    while(status != 0xff){
        //read current calibration status
        status = BNO055_ReadCalStatus();
        sys = (status & 0b11000000) >> 6;
        gyro = (status & 0b00110000) >> 4;
        acc = (status & 0b00001100) >> 2;
        mag = status & 0b00000011;

        //print out calibration status
        printf("sys: %d\tgyro: %d\tacc: %d\tmag: %d\n", sys, gyro, acc, mag);
    }
    
    uint8_t currentMode = BNO055_SetMode(OPERATION_MODE_CONFIG);//set mode to CONFIG and save previous mode

    BNO055_printCalibrationVars();//read and print calibration variables
    
    BNO055_SetMode(currentMode);//set mode back to previous mode
}

/**
 * @brief Print the radius and offset calibration variables 
 */
void BNO055_printCalibrationVars(void){
    int16_t offsets[3];

    printf("\n\nCopy and paste the following variables into your program:\n\n");

    printf("int16_t Radius[] = {0x%x, 0x%x};\n", BNO055_ReadMagRadius(), BNO055_ReadAccRadius());

    BNO055_ReadGyroOffsets(offsets);
    printf("int16_t GyroOffsets[] = {0x%x, 0x%x, 0x%x};\n", offsets[0], offsets[1], offsets[2]);

    BNO055_ReadAccOffsets(offsets);
    printf("int16_t AccOffsets[] = {0x%x, 0x%x, 0x%x};\n", offsets[0], offsets[1], offsets[2]);

    BNO055_ReadMagOffsets(offsets);
    printf("int16_t MagOffsets[] = {0x%x, 0x%x, 0x%x};\n", offsets[0], offsets[1], offsets[2]);
    printf("\n");

    printf("Copy and paste the following line into your program somewhere after init but before calibration:\n\n");
    printf("BNO055_LoadCalibrationVars(Radius, GyroOffsets, AccOffsets, MagOffsets);\n");
}

/**
 * @brief Load the calibration variables into the BNO055 registers
 * @param Radius Accelerometer and magnetometer radius calibration
 * @param Gyro Gyroscope offset calibration
 * @param Acc Accelerometer offset calibration
 * @param Mag Magnetometer offset calibration
 */
void BNO055_LoadCalibrationVars(int16_t Radius[2], int16_t Gyro[3], int16_t Acc[3], int16_t Mag[3]){
    uint8_t currentMode = BNO055_SetMode(OPERATION_MODE_CONFIG);

    BNO055_SetMagRadius(Radius[0]);
    BNO055_SetAccRadius(Radius[1]);
    BNO055_SetGyroOffsets(Gyro);
    BNO055_SetAccOffsets(Acc);
    BNO055_SetMagOffsets(Mag);

    BNO055_SetMode(currentMode);
}

/**
 * @brief Read the calibrations status register
 * @return Calibration status
 */
uint8_t BNO055_ReadCalStatus(void){
    return (I2C_ReadRegister(BNO055_ADDRESS_A, BNO055_CALIB_STAT_ADDR));
}

/**
 * @brief Reads magnetometer radius calibration
 * @return Magnetometer radius
 */
int BNO055_ReadMagRadius(void){
    return (I2C_ReadInt(BNO055_ADDRESS_A, MAG_RADIUS_LSB_ADDR, 0));
}

/**
 * @brief Reads accelerometer radius calibration
 * @return Accelerometer radius
 */
int BNO055_ReadAccRadius(void){
    return (I2C_ReadInt(BNO055_ADDRESS_A, ACC_RADIUS_LSB_ADDR, 0));
}

/**
 * @brief Read gyroscope offset calibration variables
 * @param offset Array of x, y, z gyroscope offsets
 */
void BNO055_ReadGyroOffsets(int16_t offset[3]){
    offset[0] = I2C_ReadInt(BNO055_ADDRESS_A, GYR_OFFSET_X_LSB_ADDR, 0);
    offset[1] = I2C_ReadInt(BNO055_ADDRESS_A, GYR_OFFSET_Y_LSB_ADDR, 0);
    offset[2] = I2C_ReadInt(BNO055_ADDRESS_A, GYR_OFFSET_Z_LSB_ADDR, 0);
}

/**
 * @brief Read magnetometer offset calibration variables
 * @param offset Array of x, y, z magnetometer offsets
 */
void BNO055_ReadMagOffsets(int16_t offset[3]){
    offset[0] = I2C_ReadInt(BNO055_ADDRESS_A, MAG_OFFSET_X_LSB_ADDR, 0);
    offset[1] = I2C_ReadInt(BNO055_ADDRESS_A, MAG_OFFSET_Y_LSB_ADDR, 0);
    offset[2] = I2C_ReadInt(BNO055_ADDRESS_A, MAG_OFFSET_Z_LSB_ADDR, 0);
}

/**
 * @brief Read accelerometer offset calibration variables
 * @param offset Array of x, y, z accelerometer offsets
 */
void BNO055_ReadAccOffsets(int16_t offset[3]){
    offset[0] = I2C_ReadInt(BNO055_ADDRESS_A, ACC_OFFSET_X_LSB_ADDR, 0);
    offset[1] = I2C_ReadInt(BNO055_ADDRESS_A, ACC_OFFSET_Y_LSB_ADDR, 0);
    offset[2] = I2C_ReadInt(BNO055_ADDRESS_A, ACC_OFFSET_Z_LSB_ADDR, 0);
}

/**
 * @brief Set magnetometer radius calibration
 */
void BNO055_SetMagRadius(int16_t norm){
    I2C_WriteInt(BNO055_ADDRESS_A, MAG_RADIUS_LSB_ADDR, norm, 0);
}

/**
 * @brief Set accelerometer radius calibration
 */
void BNO055_SetAccRadius(int16_t norm){
    I2C_WriteInt(BNO055_ADDRESS_A, ACC_RADIUS_LSB_ADDR, norm, 0);
}

/**
 * @brief Set gyroscope offset calibration registers
 */
void BNO055_SetGyroOffsets(int16_t offsets[3]){
    I2C_WriteInt(BNO055_ADDRESS_A, GYR_OFFSET_X_LSB_ADDR, offsets[0], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, GYR_OFFSET_Y_LSB_ADDR, offsets[1], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, GYR_OFFSET_Z_LSB_ADDR, offsets[2], 0);
}

/**
 * @brief Set magnetometer offset calibration registers
 */
void BNO055_SetMagOffsets(int16_t offsets[3]){
    I2C_WriteInt(BNO055_ADDRESS_A, MAG_OFFSET_X_LSB_ADDR, offsets[0], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, MAG_OFFSET_Y_LSB_ADDR, offsets[1], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, MAG_OFFSET_Z_LSB_ADDR, offsets[2], 0);
}

/**
 * @brief Set accelerometer offset calibration registers
 */
void BNO055_SetAccOffsets(int16_t offsets[3]){
    I2C_WriteInt(BNO055_ADDRESS_A, ACC_OFFSET_X_LSB_ADDR, offsets[0], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, ACC_OFFSET_Y_LSB_ADDR, offsets[1], 0);
    I2C_WriteInt(BNO055_ADDRESS_A, ACC_OFFSET_Z_LSB_ADDR, offsets[2], 0);
}

/**
 * @brief Read raw Euler roll angle 
 * @return Raw Euler roll angle
 */
int BNO055_ReadEulerRoll(void){
    return (I2C_ReadInt(BNO055_ADDRESS_A, BNO055_EULER_R_LSB_ADDR, 0));
}

/**
 * @brief Read raw Euler pitch angle 
 * @return Raw Euler pitch angle
 */
int BNO055_ReadEulerPitch(void){
    return (I2C_ReadInt(BNO055_ADDRESS_A, BNO055_EULER_P_LSB_ADDR, 0));
}

/**
 * @brief Read raw Euler yaw angle 
 * @return Raw Euler yaw angle
 */
int BNO055_ReadEulerYaw(void){
    return (I2C_ReadInt(BNO055_ADDRESS_A, BNO055_EULER_H_LSB_ADDR, 0));
}

/**
 * @brief Read raw quaternion data
 * @param quat Array of quaternion data [w, x, y, z]
 */
void BNO055_ReadQuaternion(int quat[4]){
    quat[0] = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_QUATERNION_DATA_W_LSB_ADDR, 0);
    quat[1] = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_QUATERNION_DATA_X_LSB_ADDR, 0);
    quat[2] = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_QUATERNION_DATA_Y_LSB_ADDR, 0);
    quat[3] = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_QUATERNION_DATA_Z_LSB_ADDR, 0);
}

/**
 * @brief Read raw linear acceleration in the x axis
 * @return X axis linear acceleration
 */
int BNO055_ReadLinearAccelX(void) {
    return I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR, 0);
}

/**
 * @brief Read raw linear acceleration in the y axis
 * @return Y axis linear acceleration
 */
int BNO055_ReadLinearAccelY(void) {
    return I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_Y_LSB_ADDR, 0);
}

/**
 * @brief Read raw linear acceleration in the z axis
 * @return Z axis linear acceleration
 */
int BNO055_ReadLinearAccelZ(void) {
    return I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_Z_LSB_ADDR, 0);
}

/**
 * @brief Read raw linear acceleration for all three axes 
 * @param x Pointer to store x axis linear acceleration data in
 * @param y Pointer to store y axis linear acceleration data in
 * @param z Pointer to store z axis linear acceleration data in
 */
void BNO055_ReadLinearAccels(int* x, int* y, int* z){
    *x = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR, 0);
    *y = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_Y_LSB_ADDR, 0);
    *z = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_LINEAR_ACCEL_DATA_Z_LSB_ADDR, 0);
}

/**
 * @brief Read raw gravity for all three axes
 * @param x Pointer to store x axis gravity data in
 * @param y Pointer to store y axis gravity data in
 * @param z Pointer to store z axis gravity data in
 */
void BNO055_ReadGravity(int* x, int* y, int* z){
    *x = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_GRAVITY_DATA_X_LSB_ADDR, 0);
    *y = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_GRAVITY_DATA_Y_LSB_ADDR, 0);
    *z = I2C_ReadInt(BNO055_ADDRESS_A, BNO055_GRAVITY_DATA_Z_LSB_ADDR, 0);
}

