/**
 * @file    StepEstimation.h
 * @author  James Tse
 * @author  Alexander Rochelle
 *
 * @date    March 14, 2025
 */

#ifndef StepEstimation_h
#define StepEstimation_h

/**
 * @brief Calibrate the acceleration thresholds for a person
 */
void StepEstimation_Calibrate();

/**
 * @brief Set the threshold values for step estimation
 * @param high Positive acceleration threshold
 * @param low Negative acceleration threshold
 */
void StepEstimation_Init(float high, float low);

/**
 * @brief Tracks position based on steps and direction
 */
void StepEstimation_TrackPosition(void);

/**
* @brief Gets position estimates for all three axes
* @param x Pointer for x axis
* @param y Pointer for y axis
* @param z Pointer for z axis
*/
void StepEstimation_getAllPositions(float* x, float* y, float* z);

//return x position estimate
float StepEstimation_getXPosition();

//return y position estimate
float StepEstimation_getYPosition();

//return z position estimate
float StepEstimation_getZPosition();
#endif