/**
 * @file    PositionTracking.h
 * @author  James Tse
 * @author Alexander Rochelle
 *
 * @date    March 6, 2025
 */

#ifndef PositionTracking_h
#define PositionTracking_h
    /**
     * @brief Initialize the position tracking program. Take bias readings.
     */
    void PositionTracking_Init();

    /**
     * @brief Integrate position to velocity and then integral velocity to position
     * @param timestep The time between data points
     */
    void PositionTracking_IntegratePosition(float timestep);

    /**
     * @brief Gets position estimates for all three axes
     * @param x Pointer for x axis
     * @param y Pointer for y axis
     * @param z Pointer for z axis
     */
    void PositionTracking_getAllPositions(float* x, float* y, float* z);

    //return x position estimate
    float PositionTracking_getXVelocity();

    //return y position estimate
    float PositionTracking_getYVelocity();

    //return z position estimate
    float PositionTracking_getZVelocity();

    //return x axis velocity estimate
    float PositionTracking_getXPosition();

    //return y axis velocity estimate
    float PositionTracking_getYPosition();

    //return z axis velocity estimate
    float PositionTracking_getZPosition();
#endif