/**
 * @file    PositionTracking.h
 * @author  James Tse and Alexander Rochelle
 *
 * @date    March 6, 2025
 */

#ifndef PositionTracking_h
    #define PositionTracking_h
    void PositionTracking_IntegratePosition(int timestep);
    void PositionTracking_getAllPositions(int* x, int* y, int* z);

    int PositionTracking_getXVelocity();
    int PositionTracking_getYVelocity();
    int PositionTracking_getZVelocity();

    int PositionTracking_getXPosition();
    int PositionTracking_getYPosition();
    int PositionTracking_getZPosition();
#endif