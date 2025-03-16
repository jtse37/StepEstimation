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

#define ALEX

#ifdef ALEX
int16_t Radius[] = {0x4af, 0x3e8};
int16_t GyroOffsets[] = {0xfffe, 0xfffd, 0x0};
int16_t AccOffsets[] = {0xffd3, 0x25, 0x7};
int16_t MagOffsets[] = {0xfd9e, 0xfd7c, 0x327};

#else
// int16_t MagRadius = 0x268;
// int16_t AccRadius = 0x3e8;
// int16_t GyroOffsetX = 0xfffe;
// int16_t GyroOffsetY = 0xffff;
// int16_t GyroOffsetZ = 0xfffe;
// int16_t AccOffsetX = 0xffdf;
// int16_t AccOffsetY = 0x9;
// int16_t AccOffsetZ = 0xffdf;
// int16_t MagOffsetX = 0xff72;
// int16_t MagOffsetY = 0x28;
// int16_t MagOffsetZ = 0xfe11;

int16_t MagRadius = 0x30d;
int16_t AccRadius = 0x3e8;
int16_t GyroOffsetX = 0xfffd;
int16_t GyroOffsetY = 0xfffc;
int16_t GyroOffsetZ = 0x0;
int16_t AccOffsetX = 0xffed;
int16_t AccOffsetY = 0xfff9;
int16_t AccOffsetZ = 0xffef;
int16_t MagOffsetX = 0xfda4;
int16_t MagOffsetY = 0xfd6f;
int16_t MagOffsetZ = 0x32b;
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
    StepPositionTracking_Calibrate(&high, &low);
    StepPositionTracking_Init(high, low);

    HAL_Delay(1000);

    float roll, pitch, yaw;
    float posX, posY, posZ;
    int linAccelX, linAccelY, linAccelZ;
    while(buttons_state()==0xf){
        time = TIMERS_GetMilliSeconds();
        if(time-lastTime >= TIMESTEP){

            lastTime = time;
        }
    }
}

