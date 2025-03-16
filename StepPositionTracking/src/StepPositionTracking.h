/**
 * @file    StepPositionTracking.h
 * @author  James Tse and Alexander Rochelle
 *
 * @date    March 15, 2025
 */

 #ifndef StepPositionTracking_h
 #define StepPositionTracking_h

 void StepPositionTracking_Calibrate(float* high, float* low);
 void StepPositionTracking_Init(float high, float low);

 //void StepPositionTracking_TrackPosition(void);
 void StepPositionTracking_IntegratePosition(float timestep);
 void StepPositionTracking_getAllPositions(float* x, float* y, float* z);

 float StepPositionTracking_getXAcceleration(void);
 float StepPositionTracking_getYAcceleration(void);
 float StepPositionTracking_getZAcceleration(void);

 float StepPositionTracking_getXVelocity(void);
 float StepPositionTracking_getYVelocity(void);
 float StepPositionTracking_getZVelocity(void);

 float StepPositionTracking_getXPosition(void);
 float StepPositionTracking_getYPosition(void);
 float StepPositionTracking_getZPosition(void);
 #endif