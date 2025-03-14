#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <Board.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <timers.h>
#include <Oled.h>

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
	TIMER_Init();

    BNO055_Init();

    BNO055_SetMode(OPERATION_MODE_CONFIG);

    // BNO055_SetMagRadius(MagRadius);
    // BNO055_SetAccRadius(AccRadius);
    // BNO055_SetGyroOffsets(GyroOffsetX, GyroOffsetY, GyroOffsetZ);
    // BNO055_SetAccOffsets(AccOffsetX, AccOffsetY, AccOffsetZ);
    // BNO055_SetMagOffsets(MagOffsetX, MagOffsetY, MagOffsetZ);

    BNO055_SetMode(OPERATION_MODE_NDOF);

    BNO055_Calibrate();

    while(TRUE){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= 100){
            roll = BNO055_ReadEulerRoll()/16.0;
            pitch = BNO055_ReadEulerPitch()/16.0;
            yaw = BNO055_ReadEulerYaw()/16.0;
            printf("roll: %3.4f\tpitch: %3.4f\tyaw: %3.4f\n", roll, pitch, yaw);
            lastTime = time;
        }

    }
}

