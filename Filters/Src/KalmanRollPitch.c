/*
 * KalmanRollPitch.c
 *
 *  Created on: Oct 26, 2025
 *      Author: dalya
 */

#include "KalmanRollPitch.h"

#ifndef M_PI
#define M_PI 3.14159265359f
#endif

void angle_round(float *angle) {
    if (angle == NULL) {
        printf("Error: Null pointer passed to angle_round\n");
        return;
    }

    while (*angle > M_PI) {
        *angle -= 2.0f * M_PI;
    }
    while (*angle < -M_PI) {
        *angle += 2.0f * M_PI;
    }
}

float predicted_phi, predicted_theta;
float measured_phi, measured_theta;
//C: accel jacobian
//F: gyro jacobian
//S: estimation Covariance (update stage)
//kal->P: estimation covariance (prediction stage)
void KalmanRollPitch_Init(KalmanRollPitch_t *kal, float Pinit, float *Q, float *R){
	kal->phi_rad = 0.0f;
	kal->theta_rad = 0.0f;

	kal->P[0] = Pinit;
	kal->P[1] = 0.0f;
	kal->P[2] = 0.0f;
	kal->P[3] = Pinit;

	kal->Q[0] = Q[0];
	kal->Q[1] = Q[1];
	kal->Q[2] = Q[2];
	kal->Q[3] = Q[3];

	kal->R[0] = R[0];
	kal->R[1] = R[1];
	kal->R[2] = R[2];
	kal->R[3] = R[3];
	kal->R[4] = R[4];
	kal->R[5] = R[5];
	kal->R[6] = R[6];
	kal->R[7] = R[7];
	kal->R[8] = R[8];
}
void KalmanRollPitch_Predict(KalmanRollPitch_t *kal, MPU6050_t *imu, float T){
	/*Extract gyro measurments*/

	float p = imu->Gx;
	float q = imu->Gy;
	float r = imu->Gz;
	/* Predict */
//	printf("gyro readings:\n");
//    printf("[%.6f, %.6f, %.6f]\n", p, q, r);
//	if (kal->phi_rad>M_PI || kal->phi_rad<-M_PI){
//		printf("phi out of range ");
//	}
//	if (kal->theta_rad>M_PI || kal->theta_rad<-M_PI ){
//		printf("theta out of range ");
//	}
	angle_round(&kal->phi_rad);
	angle_round(&kal->theta_rad);
	float sp = sinf(kal->phi_rad); float cp = cosf(kal->phi_rad);
	float tt = tanf(kal->theta_rad);
	/* x[n+1] = x[n] + T* f(x[n],u) */
	kal->phi_rad = kal->phi_rad + T*(p+tt*(sp*q + cp*r));
	kal->theta_rad = kal->theta_rad + T*(cp*q - sp*r);
    predicted_phi = kal->phi_rad;
    predicted_theta = kal->theta_rad;

	/*Recompute the trig functions of roll and pitch*/
	sp = sinf(kal->phi_rad); cp = cosf(kal->phi_rad);
	tt = tanf(kal->theta_rad);

	/*Compute the jacobian of gyro*/
	float F[4] = {tt *(cp*q - sp*r), (r*cp+q*sp)*(tt*tt+1.0f),
	-(r*cp+q*sp),0.0f};
	
	/*printf("Jacobian gyro matrix:\n");
    printf("[%.6f, %.6f]\n", F[0], F[1]);
    printf("[%.6f, %.6f]\n", F[2], F[3]);*/

	/*Predict Covariance Matrix*/
	/*P+ = FP-F' + Q*/

	float F_P[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(F,kal->P,F_P,2,2,2);

	float Ft[4] = {0.0f,0.0f,0.0f,0.0f};
	_transpose(F,Ft,2,2);

	float F_P_Ft[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(F_P,Ft,F_P_Ft,2,2,2);
	//float Ptmp[4] = {0.0f,0.0f,0.0f,0.0f};
	_addmat(F_P_Ft,kal->Q,kal->P,2,2);
	/*printf("Cov Pred matrix:\n");
    printf("[%.6f, %.6f]\n", F_P_Ft[0], F_P_Ft[1]);
    printf("[%.6f, %.6f]\n", F_P_Ft[2], F_P_Ft[3]);*/

}
void KalmanRollPitch_Update(KalmanRollPitch_t *kal, MPU6050_t *imu){
    float phi = kal->phi_rad;
    float theta = kal->theta_rad;

    float sp = sinf(phi), cp = cosf(phi);
    float st = sinf(theta), ct = cosf(theta);

    // Expected accelerometer readings (measurement model)
    float h[3] = {g*st,-g*ct*sp,-g*ct*cp};
    // Innovation y = z - h
    float y[3] = {imu->Ax - h[0],imu->Ay - h[1],imu->Az - h[2]};
	/*printf("Accel values matrix:\n");
	printf("[%.6f, %.6f, %.6f]\n", imu->Ax, imu->Ay, imu->Az);

	printf("innovation matrix:\n");
	printf("[%.6f, %.6f, %.6f]\n", y[0], y[1], y[2]);*/
    
    // Jacobian C (3x2) - partial derivatives of h with respect to state [phi, theta]
    float C[6] ={0.0f,g*ct,
    		-g*ct*cp,g*st*sp,
			g*ct*sp,g*st*cp};
	/*printf("Jacobian accel matrix:\n");
    printf("[%.6f, %.6f]\n", C[0], C[1]);
    printf("[%.6f, %.6f]\n", C[2], C[3]);
    printf("[%.6f, %.6f]\n", C[4], C[5]);	*/
    /******************* Kalman Gain calculation  ********************/
    // K = (P)*C'[(C*P*C' + R)^-1]

    float Ct[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _transpose(C,Ct,3,2);

    float C_P[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _mulmat(C,kal->P,C_P,3,2,2);

    float C_P_Ct[9] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _mulmat(C_P,Ct,C_P_Ct,3,2,3);

    float C_P_Ct_R[9] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _addmat(C_P_Ct,kal->R,C_P_Ct_R,3,3);

    // Print C_P_Ct_R matrix (3x3)
    /*printf("C_P_Ct_R matrix:\n");
    printf("[%.6f, %.6f, %.6f]\n", C_P_Ct_R[0], C_P_Ct_R[1], C_P_Ct_R[2]);
    printf("[%.6f, %.6f, %.6f]\n", C_P_Ct_R[3], C_P_Ct_R[4], C_P_Ct_R[5]);
    printf("[%.6f, %.6f, %.6f]\n", C_P_Ct_R[6], C_P_Ct_R[7], C_P_Ct_R[8]);*/

    float C_P_Ct_R_inv[9] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};

    bool invert_success = invert(C_P_Ct_R,C_P_Ct_R_inv,3);	
	if (!invert_success) {
    	//printf("Matrix inversion failed, skipping update\n");
    	return;  // Skip this update
	}	

    float P_Ct[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _mulmat(kal->P,Ct,P_Ct,2,2,3);

    float K[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
    _mulmat(P_Ct,C_P_Ct_R_inv,K,2,3,3);

    /******************* Space State Update ************************/
    // Update state: x = x + K * y
	kal->phi_rad   += K[0]*y[0] + K[1]*y[1] + K[2]*y[2];
	kal->theta_rad += K[3]*y[0] + K[4]*y[1] + K[5]*y[2];

	/*************** Estimation Covariance Update *****************/
    // Update covariance: P = (I-K*C)*P*(I-KC)' + K*R*K'
	float K_Cneg[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(K,C,K_Cneg,2,3,2);
	_negate(K_Cneg,2,2);

	float I[4] = {1.0f,0.0f,0.0f,1.0f};
	float I_K_C[4] = {0.0f,0.0f,0.0f,0.0f};
	_addmat(I,K_Cneg,I_K_C,2,2);

	float I_K_Ct[4] = {0.0f,0.0f,0.0f,0.0f};
	_transpose(I_K_C,I_K_Ct,2,2);

	float IKC_P[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(I_K_C,kal->P,IKC_P,2,2,2);

	float IKC_P_IKCt[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(IKC_P,I_K_Ct,IKC_P_IKCt,2,2,2);

	float K_R[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
	_mulmat(K,kal->R,K_R,2,3,3);

	float Kt[6] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
	_transpose(K,Kt,2,3);
	float K_R_Kt[4] = {0.0f,0.0f,0.0f,0.0f};
	_mulmat(K_R,Kt,K_R_Kt,2,3,2);

	_addmat(IKC_P_IKCt,K_R_Kt,kal->P,2,2);
    // 1. Log Kalman Gain (should be ~0.1 to 0.9)
    //printf("K_gain: %.6f, %.6f\n", K00, K11);

    // 2. Log Covariance Matrix Trace (should decrease then stabilize)
    //float P_trace =kal->P[0] + kal->P[2];
	angle_round(&kal->phi_rad);
	angle_round(&kal->theta_rad);
    printf("%.3f,%.3f\r\n", (kal->phi_rad*180), (kal->theta_rad*180));
	//printf("P_trace: %.6f\n", P_trace);

    // 3. Log Innovation (measurement - prediction, should be small)

    //printf("Innovation: %.3f, %.3f\n", h0, imu->Ax);
    // Convert accelerometer to angles first
   // float meas_phi = atan2f(-imu->Ay, -imu->Az);
    //float meas_theta = atan2f(imu->Ax, sqrtf(imu->Ay*imu->Ay + imu->Az*imu->Az));
    // 4. Log Prediction vs Measurement
    /*printf("Out: %.1f°, %.1f° | Meas: %.1f°, %.1f°\n",
       kal->phi_rad * 180.0f/3.14159f, 
       kal->theta_rad * 180.0f/3.14159f,
       meas_phi * 180.0f/3.14159f, 
       meas_theta * 180.0f/3.14159f);*/
    //printf("Pred: %.3f, %.3f | Meas: %.3f, %.3f\n", predicted_phi, predicted_theta, measured_phi, measured_theta);
    // Optional: Add process noise (small constant to prevent covariance collapse)
    //kal->P[0] += kal->Q[0];
    //kal->P[3] += kal->Q[1];
}
