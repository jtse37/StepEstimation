#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <Board.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <timers.h>
#include <buttons.h>
#include <Oled.h>
#include <StepPositionTracking.h>

#define TIMESTEP 10

//#define ALEX

#ifdef ALEX
int16_t Radius[] = {0x4af, 0x3e8};
int16_t GyroOffsets[] = {0xfffe, 0xfffd, 0x0};
int16_t AccOffsets[] = {0xffd3, 0x25, 0x7};
int16_t MagOffsets[] = {0xfd9e, 0xfd7c, 0x327};

#else
int16_t Radius[] = {0x498, 0x3e8};
int16_t GyroOffsets[] = {0xfffe, 0x0, 0xfffe};
int16_t AccOffsets[] = {0xffed, 0xff94, 0xfff3};
int16_t MagOffsets[] = {0xfe3e, 0x28, 0xfe1c};

// int16_t Radius[] = {0x38b, 0x3e8};
// int16_t GyroOffsets[] = {0xfffffffe, 0x0, 0xfffffffe};
// int16_t AccOffsets[] = {0xfffffff7, 0xffffff9d, 0xfffffff1};
// int16_t MagOffsets[] = {0xffffff3c, 0x33, 0xfffffda3};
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

    // BNO055_SetMagRadius(MagRadius);
    // BNO055_SetAccRadius(AccRadius);
    // BNO055_SetGyroOffsets(GyroOffsetX, GyroOffsetY, GyroOffsetZ);
    // BNO055_SetAccOffsets(AccOffsetX, AccOffsetY, AccOffsetZ);
    // BNO055_SetMagOffsets(MagOffsetX, MagOffsetY, MagOffsetZ);

    BNO055_LoadCalibrationVars(Radius, GyroOffsets, AccOffsets, MagOffsets);

    BNO055_SetMode(OPERATION_MODE_NDOF);



    BNO055_Calibrate();

    while(buttons_state()==0xf);


    //High Threshold: 3.416000
    //Low Threshold: -2.373000
    //High Threshold: 5.187000
    //Low Threshold: -2.555000
    float high, low;
    //StepPositionTracking_Calibrate(&high, &low);
    StepPositionTracking_Init(2, -2);

    HAL_Delay(1000);

    float pos[3];
    while(TRUE){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= TIMESTEP){
            StepPositionTracking_IntegratePosition(TIMESTEP/1000.0);
            StepPositionTracking_getAllPositions(pos, pos+1, pos+2);

            printf("%3.4f,%3.4f,%3.4f\n", pos[0], pos[1], pos[2]);

            lastTime = time;
        }
    }
}

