/*
 * imuController.c
 *
 *  Created on: Oct 14, 2025
 *      Author: Rachi
 */


#include "imuController.h"

HAL_StatusTypeDef calcNextResponse(IMUDataTypeDef* imuOptions, float_t* outResponse, float_t measuredAngle, float_t setAngle) {
	// Get error & change in error
	float_t error = measuredAngle - setAngle;
	float_t deltaError = error - imuOptions -> lastError;
	imuOptions -> lastError = error;

	// Get timestep
	uint32_t currTimeStamp = HAL_GetTick();
	uint32_t deltaTime = currTimeStamp - imuOptions -> lastTimeStamp;
	imuOptions -> lastTimeStamp = currTimeStamp;

	// Abort if no time has passed
	if (deltaTime == 0)
		return HAL_ERROR;

	// Calculate P, I and D
	float_t p = IMU_K_PROPORTIONAL * error;
	imuOptions -> i += IMU_K_INTEGRAL * deltaError * deltaTime;
	float_t d = IMU_K_DERIVATIVE * deltaError / deltaTime;

	// Limit I
	if (imuOptions -> i > IMU_LIMIT_INTEGRAL) {
		imuOptions -> i = IMU_LIMIT_INTEGRAL;
	}
	else if (imuOptions -> i < -IMU_LIMIT_INTEGRAL) {
		imuOptions -> i = -IMU_LIMIT_INTEGRAL;
	}

	// G = P + I + D
	float_t g = p + imuOptions -> i + d;

	// Limit G
	if (g > IMU_LIMIT_G) {
		g = IMU_LIMIT_G;
	}
	else if (g < -IMU_LIMIT_G) {
		g = -IMU_LIMIT_G;
	}

	// Angle in degrees
	g = IMU_SCALE_G * g;

	// Limit output angle
	if (g > IMU_LIMIT_ANGLE) {
		g = IMU_LIMIT_ANGLE;
	}
	else if (g < -IMU_LIMIT_ANGLE) {
		g = -IMU_LIMIT_ANGLE;
	}

	// Set output variable and return
	*outResponse = g;
	return HAL_OK;
}
