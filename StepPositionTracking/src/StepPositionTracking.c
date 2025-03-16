#include <StepPositionTracking.h>
#include <MatrixMath.h>
#include <stdlib.h>
#include <stdio.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <I2C.h>
#include <math.h>
#include <buttons.h>
#include <timers.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 6 ft male approx step length in meters
//#define STEP 0.758952
#define STEP 0.73152

float stepVector[DIM] = {STEP, 0, 0};

float stepHighThreshold = -1/0.0; //set threshold -infinity
float stepLowThreshold = 1/0.0; //set threshold +infinity

//#define LINEAR_BIAS_SAMPLES 100
//float linearBias[DIM];

float currAcceleration[DIM];
float currVelocity[DIM];
float currPosition[DIM];

float rot[DIM][DIM];

float currTime = 0;
float lastStepTime = 0;

void StepPosition_GenerateRotationMatrix() {
    float psi, theta, phi;

    psi = (BNO055_ReadEulerYaw() * M_PI / 16.0) / 180.0;
    theta = 0;//(BNO055_ReadEulerPitch() * M_PI / 16.0) / 180.0;
    phi = 0;//(BNO055_ReadEulerRoll() * M_PI / 16.0) / 180.0;

    //printf("angel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", psi, theta, phi);

    rot[0][0] = cos(theta) * cos(psi);
    rot[0][1] = cos(theta) * sin(psi);
    rot[0][2] = -sin(theta);
    rot[1][0] = (sin(phi) * sin(theta) * cos(psi)) - (cos(phi) * sin(psi));
    rot[1][1] = (sin(phi) * sin(theta) * sin(psi)) + (cos(phi) * cos(psi));
    rot[1][2] = sin(phi) * cos(theta);
    rot[2][0] = (cos(phi) * sin(theta) * cos(psi)) + (sin(phi) * sin(psi));
    rot[2][1] = (cos(phi) * sin(theta) * sin(psi)) - (sin(phi) * cos(psi));
    rot[2][2] = cos(phi) * cos(theta);

    return;
}

void StepPositionTracking_Calibrate(float* high, float* low) {
    BUTTONS_Init();
    while ((buttons_state() & 0b0001) != 0b0) { //button 1 pressed
        float temp = BNO055_ReadLinearAccelZ() / 100.0;
        if (temp < stepLowThreshold) {
            stepLowThreshold = temp;
        }
        if (temp > stepHighThreshold) {
            stepHighThreshold = temp;
        }
        printf("High Threshold temp: %f\nLow Threshold temp: %f\n", stepHighThreshold, stepLowThreshold);
    }
    // maybe attempt to find step length or just get measure on your own

    stepHighThreshold *= .7; //set high threshold to some percent of highest val seen
    stepLowThreshold += fabs(stepLowThreshold) * 0.3; //set high threshold above some percent of lowest val seen ->potential issue if lowest is negative

    printf("High Threshold: %f\nLow Threshold: %f\n", stepHighThreshold, stepLowThreshold);
    while ((buttons_state() & 0b0010) != 0b0) {
        printf("High Threshold: %f\nLow Threshold: %f\n", stepHighThreshold, stepLowThreshold);
    }

    *high = stepHighThreshold;
    *low = stepLowThreshold;
}


void StepPositionTracking_Init(float high, float low) {
    TIMER_Init();

    stepHighThreshold = high;
    stepLowThreshold = low;
    //maybe take a step length?

    //shouldn't need bias if rate limiting with acceleration
    /*
    int x,y,z;
    for (int i = 0; i < LINEAR_BIAS_SAMPLES; i++) {
        BNO055_ReadLinearAccels(&x, &y, &z);
        linearBias[0] += (x * 1.0) / LINEAR_BIAS_SAMPLES;
        linearBias[1] += (y * 1.0) / LINEAR_BIAS_SAMPLES;
        linearBias[2] += (z * 1.0) / LINEAR_BIAS_SAMPLES;
        HAL_Delay(10);
    }
        */

    for (int i = 0; i < DIM; i++) {
        currAcceleration[i] = 0;
        currVelocity[i] = 0;
        currPosition[i] = 0;
    }
}

int state = 0; //state 0 -> wait for step high // state 1 ->wat for step low
uint8_t StepPositionTracking_TrackPosition(void) {
    uint8_t step_update = 0;

    float result[DIM];
    float tempVelocity[DIM];

    float reading = BNO055_ReadLinearAccelZ() / 100.0;
    switch (state)
    {
    case 0:
        if (reading > stepHighThreshold) {
            MatrixVectorMultiply(rot, stepVector, result);

            for (int i = 0; i < DIM; i++) {
                //currPosition[i] += result[i];
                tempVelocity[i] = result[i] / (currTime - lastStepTime);
                currAcceleration[i] = (tempVelocity[i] - currVelocity[i]) / (currTime - lastStepTime);
                currVelocity[i] = tempVelocity[i];
            }

            lastStepTime = currTime;
            state = 1;
            step_update = 1;
        }
        break;
    case 1:
        if (reading < stepLowThreshold) {
            state = 0;
        }
    default:
        break;
    }

    return step_update;
}

void StepPositionTracking_DoIntegration(float timestep) {
    GenerateRotationMatrix();

    int rawLinAccel[DIM];
    BNO055_ReadLinearAccels(rawLinAccel, rawLinAccel + 1, rawLinAccel + 2);

    float linAccel[DIM];
    for (int i = 0; i < DIM; i++) {
        linAccel[i] = (rawLinAccel[i])/100.0; //this is m/s^2
    }

    linAccel[2] = 0;
    float result[DIM];
    MatrixVectorMultiply(rot, linAccel, result);

    for (int i = 0; i < DIM; i++) {
        if ( (result[i] < -0.2) || (0.2 < result[i]) ) {
            //printf("%d %3.4f\n", i, result[i]);
            currPosition[i] = ((0.1 * result[i]) + (0.9 * currAcceleration[i])) * timestep * timestep;
        }
    }

    //printf("%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f\n", rawLinAccel[0]/100.0, rawLinAccel[1]/100.0, rawLinAccel[2]/100.0,
    //                                                                BNO055_ReadEulerRoll()/16.0, BNO055_ReadEulerPitch()/16.0, BNO055_ReadEulerYaw()/16.0,
    //                                                                xPos, yPos, zPos);

    return;
}

void StepPositionTracking_IntegratePosition(float timestep) {
    currTime = TIMERS_GetMicroSeconds() / 1000000.0;

    StepPositionTracking_TrackPosition();
    StepPositionTracking_DoIntegration(timestep);

    lastStepTime = currTime;

}
void StepPositionTracking_getAllPositions(float* x, float* y, float* z) {
    *x = currPosition[0];
    *y = currPosition[1];
    *z = currPosition[2];
}

float StepPositionTracking_getXPosition() {
    return currPosition[0];
}
float StepPositionTracking_getYPosition() {
    return currPosition[1];
}
float StepPositionTracking_getZPosition() {
    return currPosition[2];
}

float StepPositionTracking_getXVelocity(void) {
    return currVelocity[0];
}
float StepPositionTracking_getYVelocity(void) {
    return currVelocity[1];
}
float StepPositionTracking_getZVelocity(void) {
    return currVelocity[2];
}

float StepPositionTracking_getXAcceleration(void) {
    return currAcceleration[0];
}
float StepPositionTracking_getYAcceleration(void) {
    return currAcceleration[1];
}
float StepPositionTracking_getZAcceleration(void) {
    return currAcceleration[2];
}