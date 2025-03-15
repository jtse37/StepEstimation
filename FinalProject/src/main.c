#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <Board.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <timers.h>
#include <Oled.h>
#include <PositionTracking.h>
#include <StepEstimation.h>

#define TIMESTEP 10

#define ALEX

#ifdef ALEX
// Alex imu calibratrion
int MagRadius = 0x2e2;
int AccRadius = 0x3e8;
int GyroOffsetX = 0xfffffffd;
int GyroOffsetY = 0xfffffffd;
int GyroOffsetZ = 0x0;
int AccOffsetX = 0xffffffd3;
int AccOffsetY = 0x25;
int AccOffsetZ = 0x7;
int MagOffsetX = 0xfffffd9e;
int MagOffsetY = 0xfffffd7c;
int MagOffsetZ = 0x327;
#else
// james 301 readings
// int MagRadius = 0x2b0;
// int AccRadius = 0x3e8;
// int GyroOffsetX = 0xffffffff;
// int GyroOffsetY = 0x0;
// int GyroOffsetZ = 0xffffffff;
// int AccOffsetX = 0xffffffe5;
// int AccOffsetY = 0xffffffc4;
// int AccOffsetZ = 0xffffffe6;
// int MagOffsetX = 0xffffff71;
// int MagOffsetY = 0x36;
// int MagOffsetZ = 0xfffffdfa;

int MagRadius = 0x275;
int AccRadius = 0x3e8;
int GyroOffsetX = 0xffffffff;
int GyroOffsetY = 0xffffffff;
int GyroOffsetZ = 0xfffffffe;
int AccOffsetX = 0xfffffff7;
int AccOffsetY = 0xffffffb6;
int AccOffsetZ = 0xffffffee;
int MagOffsetX = 0xffffff6b;
int MagOffsetY = 0x2e;
int MagOffsetZ = 0xfffffe05;
#endif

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

    BNO055_InitInMode(OPERATION_MODE_NDOF, 0);


    BNO055_SetMode(OPERATION_MODE_CONFIG);

    //BNO055_SetUnits(0, 0, 0, 0, 0);
    // HAL_Delay(30);

    // BNO055_ResetRemaps();
    // HAL_Delay(30);

    BNO055_SetMagRadius(MagRadius);
    BNO055_SetAccRadius(AccRadius);
    BNO055_SetGyroOffsets(GyroOffsetX, GyroOffsetY, GyroOffsetZ);
    BNO055_SetAccOffsets(AccOffsetX, AccOffsetY, AccOffsetZ);
    BNO055_SetMagOffsets(MagOffsetX, MagOffsetY, MagOffsetZ);

    BNO055_SetMode(OPERATION_MODE_NDOF);



    //BNO055_Calibrate();


    //StepEstimation_Calibrate();
    //StepEstimation_Init(6.732000, 0.506000);
    //StepEstimation_Init(4.760000, 0.504000);

    HAL_Delay(3000);
    PositionTracking_Init();

    float roll, pitch, yaw;
    float posX, posY, posZ;
    int linAccelX, linAccelY, linAccelZ;
    while(TRUE){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= TIMESTEP){
            //roll = BNO055_ReadEulerRoll()/16.0;
            //pitch = BNO055_ReadEulerPitch()/16.0;
            //yaw = BNO055_ReadEulerYaw()/16.0;
            //printf("roll: %3.4f\tpitch: %3.4f\tyaw: %3.4f\n", roll, pitch, yaw);

            //StepEstimation_TrackPosition();
            //StepEstimation_getAllPositions(&posX, &posY, &posZ);
            //printf("posit: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", posX, posY, posZ);
            PositionTracking_IntegratePosition(TIMESTEP/1000.0);

            //PositionTracking_getAllPositions(&posX, &posY, &posZ);
            //printf("posit: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", posX, posY, posZ);

            //printf("Velocity: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", PositionTracking_getXVelocity(), PositionTracking_getYVelocity(), PositionTracking_getZVelocity());
            //BNO055_ReadLinearAccels(&linAccelX, &linAccelY, &linAccelZ);
            //printf("Accel: X: %d\tY: %d\tZ: %d\n", linAccelX, linAccelY, linAccelZ);
            //printf("Accel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", (linAccelX/ 1000.0) * 9.8, (linAccelY/ 1000.0) * 9.8, (linAccelZ/ 1000.0) * 9.8);

            lastTime = time;
        }
    }
}

