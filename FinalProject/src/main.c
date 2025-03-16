#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <Board.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <timers.h>
#include <buttons.h>
#include <Oled.h>
#include <PositionTracking.h>
#include <StepEstimation.h>

#define TIMESTEP 10

//#define EULER
#define STEPEST
#define POSIT

//#define ALEX

#ifdef ALEX
int16_t Radius[] = {0x4af, 0x3e8};
int16_t GyroOffsets[] = {0xfffe, 0xfffd, 0x0};
int16_t AccOffsets[] = {0xffd3, 0x25, 0x7};
int16_t MagOffsets[] = {0xfd9e, 0xfd7c, 0x327};

#else
// int16_t MagRadius = 0x30d;
// int16_t AccRadius = 0x3e8;
// int16_t GyroOffsetX = 0xfffd;
// int16_t GyroOffsetY = 0xfffc;
// int16_t GyroOffsetZ = 0x0;
// int16_t AccOffsetX = 0xffed;
// int16_t AccOffsetY = 0xfff9;
// int16_t AccOffsetZ = 0xffef;
// int16_t MagOffsetX = 0xfda4;
// int16_t MagOffsetY = 0xfd6f;
// int16_t MagOffsetZ = 0x32b;

int16_t Radius[] = {0x498, 0x3e8};
int16_t GyroOffsets[] = {0xfffe, 0x0, 0xfffe};
int16_t AccOffsets[] = {0xffed, 0xff94, 0xfff3};
int16_t MagOffsets[] = {0xfe3e, 0x28, 0xfe1c};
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
    BUTTONS_Init();

    BNO055_InitInMode(OPERATION_MODE_NDOF, 0);

    BNO055_POST();


    // BNO055_SetMode(OPERATION_MODE_CONFIG);
    // // BNO055_ConfigAccAMInt(0b111,1,1);

    // // BNO055_SetUnits(0, 0, 0, 0, 0);
    // // HAL_Delay(30);

    // // BNO055_ResetRemaps();
    // // HAL_Delay(30);

    BNO055_LoadCalibrationVars(Radius, GyroOffsets, AccOffsets, MagOffsets);

    BNO055_SetMode(OPERATION_MODE_NDOF);

    BNO055_Calibrate();

    while(buttons_state()==0xf);


    //High Threshold: 3.416000
    //Low Threshold: -2.373000
    //High Threshold: 5.187000
    //Low Threshold: -2.555000
    #ifdef STEPEST
    //StepEstimation_Calibrate();
    StepEstimation_Init(3.4 , -2);
    #endif

    #ifdef POSIT
    PositionTracking_Init();
    #else
    HAL_Delay(1000);
    #endif

    float roll, pitch, yaw;
    float posX, posY, posZ;
    int linAccelX, linAccelY, linAccelZ;
    while(TRUE){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= TIMESTEP){
            #ifdef EULER
            roll = BNO055_ReadEulerRoll()/16.0;
            pitch = BNO055_ReadEulerPitch()/16.0;
            yaw = BNO055_ReadEulerYaw()/16.0;
            printf("%3.4f %3.4f %3.4f\n", yaw, pitch, roll);
            //printf("roll: %3.4f\tpitch: %3.4f\tyaw: %3.4f\n", roll, pitch, yaw);
            #endif

            #ifdef STEPEST
            StepEstimation_TrackPosition();
            StepEstimation_getAllPositions(&posX, &posY, &posZ);
            // printf("posit: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", posX, posY, posZ);
            printf("%3.4f,%3.4f,%3.4f,", posX, posY, posZ);
            #endif

            #ifdef POSIT
            PositionTracking_IntegratePosition(TIMESTEP/1000.0);
            // PositionTracking_getAllPositions(&posX, &posY, &posZ);
            // printf("posit: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", posX, posY, posZ);
            #endif
            // printf("Velocity: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", PositionTracking_getXVelocity(), PositionTracking_getYVelocity(), PositionTracking_getZVelocity());
            // BNO055_ReadLinearAccels(&linAccelX, &linAccelY, &linAccelZ);
            // printf("Accel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", (linAccelX/ 100.0), (linAccelY/ 100.0) , (linAccelZ/ 100.0));

            lastTime = time;
        }
    }
}

