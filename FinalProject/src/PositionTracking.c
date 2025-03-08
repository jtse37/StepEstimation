//assumes linear acceleration is in mg
//assumes angles are in degrees

#include <PositionTracking.h>
#include <MatrixMath.h>
#include <stdlib.h>
#include <stdio.h>
#include <BNO055.h>
#include <I2C.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int xVelocity = 0;
int yVelocity = 0;
int zVelocity = 0;

int xPos = 0;
int yPos = 0;
int zPos = 0;

void GenerateRotationMatrix(float rot[DIM][DIM]) {
    float psi, theta, phi;

    psi = (BNO055_ReadEulerRoll() * M_PI / 16.0) / 180.0;
    theta = (BNO055_ReadEulerPitch() * M_PI / 16.0) / 180.0;
    phi = (BNO055_ReadEulerYaw() * M_PI / 16.0) / 180.0;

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

void PositionTracking_IntegratePosition(int timestep) {
    float rot[DIM][DIM];
    GenerateRotationMatrix(rot);

    int rawLinAccel[DIM];
    BNO055_ReadLinearAccels(rawLinAccel, rawLinAccel + 1, rawLinAccel + 2);

    float linAccel[DIM];
    for (int i = 0; i < DIM; i++) {
        linAccel[i] = (rawLinAccel[i] / 1000.0) * 9.8; // assuming units are mg rn this converts to m/s^2
    }

    float result[DIM];
    MatrixVectorMultiply(rot, linAccel, result);

    xVelocity += result[0] * timestep;
    yVelocity += result[1] * timestep;
    zVelocity += result[2] * timestep;

    xPos += xVelocity * timestep;
    yPos += yVelocity * timestep;
    zPos += zVelocity * timestep;
    return;
}

void PositionTracking_getAllPositions(int* x, int* y, int* z) {
    *x = xPos;
    *y = yPos;
    *z = zPos;
}

int PositionTracking_getXPosition() {
    return xPos;
}
int PositionTracking_getYPosition() {
    return yPos;
}
int PositionTracking_getZPosition() {
    return zPos;
}