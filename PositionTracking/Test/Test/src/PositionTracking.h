/**
 * @file    PositionTracking.h
 * @author  James Tse and Alexander Rochelle
 *
 * @date    March 6, 2025
 */

#ifndef PositionTracking_h
    #define PositionTracking_h

    void PositionTracking_Init();

    void PositionTracking_IntegratePosition(float timestep);
    void PositionTracking_getAllPositions(float* x, float* y, float* z);

    float PositionTracking_getXVelocity();
    float PositionTracking_getYVelocity();
    float PositionTracking_getZVelocity();

    float PositionTracking_getXPosition();
    float PositionTracking_getYPosition();
    float PositionTracking_getZPosition();
#endif