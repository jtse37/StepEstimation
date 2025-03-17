/**
 * @file    StepEstimation.c
 * @author  James Tse
 * @author  Alexander Rochelle
 *
 * @date    March 14, 2025
 */

#include <StepEstimation.h>
#include <MatrixMath.h>
#include <stdlib.h>
#include <stdio.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <I2C.h>
#include <math.h>
#include <buttons.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 6 ft male approx step length in meters
//#define STEP 0.758952
#define STEP 0.73152

float stepVector[DIM] = {STEP, 0, 0};

float stepHighThreshold = -1/0.0; //set threshold -infinity
float stepLowThreshold = 1/0.0; //set threshold +infinity

float posX = 0;
float posY = 0;
float posZ = 0;

/**
 * @brief Generate the rotation matrix
 * @param rot array to store matrix in 
 */
void StepEstimation_GenerateRotationMatrix(float rot[DIM][DIM]) {
    float psi, theta, phi;

    //read and convert euler angles (some not needed for 2D)
    psi = (BNO055_ReadEulerYaw() * M_PI / 16.0) / 180.0; 
    theta = 0;//(BNO055_ReadEulerPitch() * M_PI / 16.0) / 180.0;
    phi = 0; //(BNO055_ReadEulerRoll() * M_PI / 16.0) / 180.0;

    //printf("angel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", psi, theta, phi);

    //create the rotation matrix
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

/**
 * @brief Calibrate the acceleration thresholds for a person
 */
void StepEstimation_Calibrate() {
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
    while ((buttons_state() & 0b0010) != 0b0);
}

/**
 * @brief Set the threshold values for step estimation
 * @param high Positive acceleration threshold
 * @param low Negative acceleration threshold
 */
void StepEstimation_Init(float high, float low) {
    stepHighThreshold = high;
    stepLowThreshold = low;
}

int state = 0; //state 0 -> wait for step high // state 1 ->wat for step low

/**
 * @brief Tracks position based on steps and direction
 */
void StepEstimation_TrackPosition(void) {
    float rot[DIM][DIM];
    float result[DIM];
    float reading = BNO055_ReadLinearAccelZ() / 100.0;
    
    //step is taken when acceleration goes above high threshold and then below low threshold
    switch (state){
    case 0:
        if (reading > stepHighThreshold) {
            StepEstimation_GenerateRotationMatrix(rot);
            MatrixVectorMultiply(rot, stepVector, result);
            posX += result[0];
            posY += result[1];
            posZ += result[2];
            state = 1;
        }
        break;
    case 1:
        if (reading < stepLowThreshold) {
            state = 0;
        }
    default:
        break;
    }
}

/**
* @brief Gets position estimates for all three axes
* @param x Pointer for x axis
* @param y Pointer for y axis
* @param z Pointer for z axis
*/
void StepEstimation_getAllPositions(float* x, float* y, float* z) {
    *x = posX;
    *y = posY;
    *z = posZ;
}

//return x position estimate
float StepEstimation_getXPosition() {
    return posX;
}

//return y position estimate
float StepEstimation_getYPosition() {
    return posY;
}

//return z position estimate
float StepEstimation_getZPosition() {
    return posZ;
}