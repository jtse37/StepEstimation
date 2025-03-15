/**
 * @file    StepEstimation.h
 * @author  James Tse and Alexander Rochelle
 *
 * @date    March 14, 2025
 */

#ifndef StepEstimation_h
#define StepEstimation_h

void StepEstimation_Calibrate();
void StepEstimation_Init(float high, float low);

void StepEstimation_TrackPosition(void);
void StepEstimation_getAllPositions(float* x, float* y, float* z);

float StepEstimation_getXPosition();
float StepEstimation_getYPosition();
float StepEstimation_getZPosition();
#endif