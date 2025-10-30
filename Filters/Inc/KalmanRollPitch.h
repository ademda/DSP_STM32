/*
 * KalmanRollPitch.h
 *
 *  Created on: Oct 26, 2025
 *      Author: dalya
 */

#ifndef INC_KALMANROLLPITCH_H_
#define INC_KALMANROLLPITCH_H_

#include "main.h"
#define g ((float) 9.80665f)

#define KALMAN_P_INIT 0.01f     
#define KALMAN_Q 0.005f    
#define KALMAN_R 17.01f

#define KALMAN_PREDICT_PERIOD_MS 		10
#define KALMAN_UPDATE_PERIOD_MS			10
#define LOGGING_PERIOD_MS				10
//K :kalman gain 2*3
typedef struct {
	float phi_rad; //roll
	float theta_rad; //pitch

	float P[4];//estimation covariance: 2*2
	float Q[4];//process noise :2*2
	float R[9];//measurment noise :3*3
} KalmanRollPitch_t;

void KalmanRollPitch_Init(KalmanRollPitch_t *kal, float Pinit, float *Q, float *R);
void KalmanRollPitch_Predict(KalmanRollPitch_t *kal, MPU6050_t *imu, float T);
void KalmanRollPitch_Update(KalmanRollPitch_t *kal, MPU6050_t *imu);

#endif /* INC_KALMANROLLPITCH_H_ */
