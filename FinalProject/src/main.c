#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <Board.h>
#include <BNO055.h>
#include <timers.h>
#include <Oled.h>
//#include <PositionTracking.h>

    int MagRadius = 0x1e0;
    int AccRadius = 0x3e8;
    int GyroOffsetX = 0xfffffffe;
    int GyroOffsetY = 0xfffffffd;
    int GyroOffsetZ = 0x0;
    int AccOffsetX = 0x0;
    int AccOffsetY = 0xffffffe3;
    int AccOffsetZ = 0xffffffe8;
    int MagOffsetX = 0xfffffda5;
    int MagOffsetY = 0xfffffd68;
    int MagOffsetZ = 0x329;


double roll = 0;
double pitch = 0;
double yaw = 0;

uint32_t time = 0, lastTime = 0;
/**
 * @details
 */
int main(void) {
	//init all required functions
	BOARD_Init();
    printf("mario");
	TIMER_Init();

    printf("bean");

    BNO055_Init();

    printf("bald");

    BNO055_SetMode(OPERATION_MODE_CONFIG);

    BNO055_SetMagRadius(MagRadius);
    BNO055_SetAccRadius(AccRadius);
    BNO055_SetGyroOffsets(GyroOffsetX, GyroOffsetY, GyroOffsetZ);
    BNO055_SetAccOffsets(AccOffsetX, AccOffsetY, AccOffsetZ);
    BNO055_SetMagOffsets(MagOffsetX, MagOffsetY, MagOffsetZ);

    BNO055_SetMode(OPERATION_MODE_NDOF);



    uint8_t status = BNO055_ReadCalStatus();
    uint8_t gyro = (status & 0b00110000)>>4;
    uint8_t acc = (status & 0b00001100)>>2;
    uint8_t mag = status & 0b00000011;

    while(gyro!=3 || acc!=3 || mag!=3){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= 100){
            status = BNO055_ReadCalStatus();
            gyro = (status & 0b00110000)>>4;
            acc = (status & 0b00001100)>>2;
            mag = status & 0b00000011;
            printf("gyro: %d\tacc: %d\tmag: %d\n", gyro, acc, mag);
            lastTime = time;
        }
    }
    uint8_t currentMode = BNO055_SetMode(OPERATION_MODE_CONFIG);

    printf("Mag Radius: %x\n", BNO055_ReadMagRadius());
    printf("Acc Radius: %x\n", BNO055_ReadAccRadius());
    printf("\n");

    int x=0, y=0, z=0;
    BNO055_ReadGyroOffsets(&x, &y, &z);
    printf("Gyro X Offset: %x\n", x);
    printf("Gyro Y Offset: %x\n", y);
    printf("Gyro Z Offset: %x\n", z);
    printf("\n");


    BNO055_ReadAccOffsets(&x, &y, &z);
    printf("Acc X Offset: %x\n", x);
    printf("Acc Y Offset: %x\n", y);
    printf("Acc Z Offset: %x\n", z);
    printf("\n");

    BNO055_ReadMagOffsets(&x, &y, &z);
    printf("Mag X Offset: %x\n", x);
    printf("Mag Y Offset: %x\n", y);
    printf("Mag Z Offset: %x\n", z);
    printf("\n");

    BNO055_SetMode(currentMode);

    float posX, posY, posZ;
    while(TRUE){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= 100){
            roll = BNO055_ReadEulerRoll()/16.0;
            pitch = BNO055_ReadEulerPitch()/16.0;
            yaw = BNO055_ReadEulerYaw()/16.0;
            printf("roll: %3.4f\tpitch: %3.4f\tyaw: %3.4f\n", roll, pitch, yaw);

            //PositionTracking_IntegratePosition(0.1);
            //PositionTracking_getAllPositions(&posX, &posY, &posZ);

            //printf("X: %3.4f\tY: %3.4f\tZ: %3.4f\n", posX, posY, posZ);

            lastTime = time;
        }

    }
}

