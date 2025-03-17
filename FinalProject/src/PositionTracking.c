/**
 * @file    PositionTracking.c
 * @author  James Tse
 * @author Alexander Rochelle
 *
 * @date    March 6, 2025
 */

#include <Board.h>
#include <PositionTracking.h>
#include <MatrixMath.h>
#include <stdlib.h>
#include <stdio.h>
#include <BNO055.h>
#include <BNO055ext.h>
#include <I2C.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

//#define THREE_DIM

float xVelocity = 0;
float yVelocity = 0;
float zVelocity = 0;

float xPos = 0;
float yPos = 0;
float zPos = 0;

/**
 * @brief Generate the rotation matrix
 * @param rot array to store matrix in 
 */
void GenerateRotationMatrix(float rot[DIM][DIM]) {
    float psi, theta, phi;

    //read and convert yaw angle
    psi = (BNO055_ReadEulerYaw() * M_PI / 16.0) / 180.0;

    //use theta in phi (roll and pitch) for 3D but not for 2D
    #ifdef THREE_DIM
        theta = (BNO055_ReadEulerPitch() * M_PI / 16.0) / 180.0;
        phi = (BNO055_ReadEulerRoll() * M_PI / 16.0) / 180.0;
    #else
        theta = 0;
        phi = 0;
    #endif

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

#define LINEAR_BIAS_SAMPLES 100
float linearBias[DIM];

/**
 * @brief Initialize the position tracking program. Take bias readings.
 */
void PositionTracking_Init() {
    //take a second of bias data
    int x,y,z;
    for (int i = 0; i < LINEAR_BIAS_SAMPLES; i++) {
        BNO055_ReadLinearAccels(&x, &y, &z);
        linearBias[0] += (x * 1.0) / LINEAR_BIAS_SAMPLES;
        linearBias[1] += (y * 1.0) / LINEAR_BIAS_SAMPLES;
        linearBias[2] += (z * 1.0) / LINEAR_BIAS_SAMPLES;
        HAL_Delay(10);
    }
    xVelocity = 0;
    yVelocity = 0;
    zVelocity = 0;
    xPos = 0;
    yPos = 0;
    zPos = 0;
}

/**
 * @brief Integrate position to velocity and then integral velocity to position
 * @param timestep The time between data points
 */
void PositionTracking_IntegratePosition(float timestep) {
    float rot[DIM][DIM];
    GenerateRotationMatrix(rot);

    //read linear acceleration values
    int rawLinAccel[DIM];
    BNO055_ReadLinearAccels(rawLinAccel, rawLinAccel + 1, rawLinAccel + 2);

    //apply bias calibration
    float linAccel[DIM];
    for (int i = 0; i < DIM; i++) {
        // linAccel[i] = ((rawLinAccel[i] - linearBias[i]) / 1000.0) * 9.8; // assuming units are mg rn this converts to m/s^2
        linAccel[i] = (rawLinAccel[i] - linearBias[i])/100.0; //this is m/s^2
        //linAccel[i] = rawLinAccel[i] / 100.0;

    }
    //printf("Accel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", linAccel[0], linAccel[1], linAccel[2]);

    #ifndef THREE_DIM
    linAccel[2] = 0;
    #endif

    //apply rotation matrix
    float result[DIM];
    MatrixVectorMultiply(rot, linAccel, result);

    //printf("Rot Accel: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", result[0], result[1], result[2]);

    //Apply deadband to limit drift 
    if ( (result[0] < -0.2) || (0.2 < result[0]) ) {
        //printf("x %3.4f\n", result[0]);
        xVelocity += result[0] * timestep;
        xPos += xVelocity * timestep;
    }
    if ( (result[1] < -0.2) || (0.2 < result[1]) ) {
        //printf("y %3.4f\n", result[1]);
        yVelocity += result[1] * timestep;
        yPos += yVelocity * timestep;
    }
    #ifdef THREE_DIM
    if ( (result[2] < -0.2) || (0.2 < result[2]) ) {
        //printf("z %3.4f\n", result[2]);
        zVelocity += result[2] * timestep;
        zPos += zVelocity * timestep;
    }
    #endif

    // printf("posit: X: %3.4f\tY: %3.4f\tZ: %3.4f\n", xPos, yPos, zPos);

    // xVelocity += result[0] * timestep;
    // xPos += xVelocity * timestep;
    // yVelocity += result[1] * timestep;
    // yPos += yVelocity * timestep;
    // zVelocity += result[2] * timestep;
    // zPos += zVelocity * timestep;

    //print out data for matlab
    printf("%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f,%3.4f\n", linAccel[0], linAccel[1], linAccel[2],
                                                                    BNO055_ReadEulerRoll()/16.0, BNO055_ReadEulerPitch()/16.0, BNO055_ReadEulerYaw()/16.0,
                                                                    xPos, yPos, zPos);

    return;
}

/**
 * @brief Gets position estimates for all three axes
 * @param x Pointer for x axis
 * @param y Pointer for y axis
 * @param z Pointer for z axis
 */
void PositionTracking_getAllPositions(float* x, float* y, float* z) {
    *x = xPos;
    *y = yPos;
    *z = zPos;
}

//return x position estimate
float PositionTracking_getXPosition() {
    return xPos;
}

//return y position estimate
float PositionTracking_getYPosition() {
    return yPos;
}

//return z position estimate
float PositionTracking_getZPosition() {
    return zPos;
}

//return x axis velocity estimate
float PositionTracking_getXVelocity() {
    return xVelocity;
}

//return y axis velocity estimate
float PositionTracking_getYVelocity() {
    return yVelocity;
}

//return z axis velocity estimate
float PositionTracking_getZVelocity() {
    return zVelocity;
}