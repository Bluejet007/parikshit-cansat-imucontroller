/*
 * imuController.h
 *
 *  Created on: Oct 15, 2025
 *      Author: Rachi
 */

#ifndef SRC_IMUCONTROLLER_H_
#define SRC_IMUCONTROLLER_H_

#include "stm32h7xx_hal.h"

// PID constants
#define IMU_K_PROPORTIONAL 1
#define IMU_K_INTEGRAL 1
#define IMU_K_DERIVATIVE 1

// I, G and angle limits
#define IMU_LIMIT_INTEGRAL 10
#define IMU_LIMIT_G 5
#define IMU_LIMIT_ANGLE 5

// Scaling constant for G to final angle
#define IMU_SCALE_G 1

typedef struct {
	uint32_t lastTimeStamp;
	float lastError, i;
} IMUDataTypeDef;


HAL_StatusTypeDef calcNextResponse(IMUDataTypeDef* imuOptions, float_t* outResponse, float_t measuredAngle, float_t setAngle);

#endif /* SRC_IMUCONTROLLER_H_ */
