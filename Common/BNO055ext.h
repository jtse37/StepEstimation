#ifndef BNO055_H
#define	BNO055_H

#include <stdint.h>

#include "BNO055.h"


uint8_t BNO055_SetMode(uint8_t mode);


int BNO055_ReadEulerRoll(void);
int BNO055_ReadEulerPitch(void);
int BNO055_ReadEulerYaw(void);

int BNO055_ReadCalStatus(void);

int BNO055_ReadMagRadius(void);
int BNO055_ReadAccRadius(void);

int BNO055_ReadGyroOffsetX(void);
int BNO055_ReadGyroOffsetY(void);
int BNO055_ReadGyroOffsetZ(void);

void BNO055_ReadGyroOffsets(int* x, int* y, int* z);

int BNO055_ReadMagOffsetX(void);
int BNO055_ReadMagOffsetY(void);
int BNO055_ReadMagOffsetZ(void);

void BNO055_ReadMagOffsets(int* x, int* y, int* z);

int BNO055_ReadAccOffsetX(void);
int BNO055_ReadAccOffsetY(void);
int BNO055_ReadAccOffsetZ(void);

void BNO055_ReadAccOffsets(int* x, int* y, int* z);

void BNO055_SetMagRadius(int norm);
void BNO055_SetAccRadius(int norm);




#endif