/*
 * KalmanRollPitch.c
 */

#include "KalmanRollPitch.h"
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// Normalizes angle to [-π, π] range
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

// Initializes Kalman filter with initial covariance and noise matrices
// Q is 2x2, R is 3x3
void KalmanRollPitch_Init(KalmanRollPitch_t *kal, float Pinit, float *Q, float *R){
    kal->phi_rad = 0.0f;
    kal->theta_rad = 0.0f;

    // P as 2x2 stored row-major
    kal->P[0] = Pinit;
    kal->P[1] = 0.0f;
    kal->P[2] = 0.0f;
    kal->P[3] = Pinit;

    // Q is 2x2
    kal->Q[0] = Q[0];
    kal->Q[1] = Q[1];
    kal->Q[2] = Q[2];
    kal->Q[3] = Q[3];

    // R is 3x3
    for (int i = 0; i < 9; ++i) kal->R[i] = R[i];
}

// Predicts roll/pitch angles using gyroscope data and updates covariance matrix
// Predict step: x_{k+1} = x_k + T * f(x_k, u), P_{k+1} = A * P_k * A' + Q
// where A = I + T * F (F = df/dx continuous-time Jacobian)
void KalmanRollPitch_Predict(KalmanRollPitch_t *kal, MPU6050_t *imu, float T){
    float p = imu->Gx;
    float q = imu->Gy;
    float r = imu->Gz;

    float sp = sinf(kal->phi_rad);
    float cp = cosf(kal->phi_rad);
    float tt = tanf(kal->theta_rad);

    // State prediction: f1 = p + tan(theta)*(sin(phi)*q + cos(phi)*r), f2 = cos(phi)*q - sin(phi)*r
    kal->phi_rad   = kal->phi_rad + T * (p + tt * (sp * q + cp * r));
    kal->theta_rad = kal->theta_rad + T * (cp * q - sp * r);

    predicted_phi = kal->phi_rad;
    predicted_theta = kal->theta_rad;

    sp = sinf(kal->phi_rad);
    cp = cosf(kal->phi_rad);
    tt = tanf(kal->theta_rad);

    // Continuous-time Jacobian F (2x2): F = [df1/dphi, df1/dtheta; df2/dphi, df2/dtheta]
    float Fcont[4];
    Fcont[0] = tt * (cp * q - sp * r);
    Fcont[1] = ( (tt*tt + 1.0f) * (sp * q + cp * r) );
    Fcont[2] = -(q * sp + r * cp);
    Fcont[3] = 0.0f;

    // Discrete-time transition matrix A = I + T * Fcont (2x2)
    float A[4];
    A[0] = 1.0f + T * Fcont[0];
    A[1] = T * Fcont[1];
    A[2] = T * Fcont[2];
    A[3] = 1.0f + T * Fcont[3];

    // Predict covariance: P = A * P * A' + Q (all 2x2 matrices)
    float AP[4] = {0};
    _mulmat(A, kal->P, AP, 2, 2, 2);
    float At[4] = {0};
    _transpose(A, At, 2, 2);
    float APAt[4] = {0};
    _mulmat(AP, At, APAt, 2, 2, 2);
    _addmat(APAt, kal->Q, kal->P, 2, 2);
}

// Corrects predicted angles using accelerometer measurements
// Update step: y = z - h(x), S = C P C' + R, K = P C' S^{-1}, x = x + K y, P = (I - K C) P (I - K C)' + K R K'
// Measurement model h = [g*sin(theta), -g*cos(theta)*sin(phi), -g*cos(theta)*cos(phi)]
void KalmanRollPitch_Update(KalmanRollPitch_t *kal, MPU6050_t *imu){
    float phi = kal->phi_rad;
    float theta = kal->theta_rad;

    float sp = sinf(phi), cp = cosf(phi);
    float st = sinf(theta), ct = cosf(theta);

    float h[3] = { g * st,
                  -g * ct * sp,
                  -g * ct * cp };

    float y[3] = { imu->Ax - h[0], imu->Ay - h[1], imu->Az - h[2] };

    // Jacobian C (3x2): dh/dx for [phi, theta]
    float C[6] = {
        0.0f,        g * ct,
        -g * ct * cp, g * st * sp,
         g * ct * sp, g * st * cp
    };

    // Compute K = P * C' * inv(C * P * C' + R)
    float Ct[6] = {0};
    _transpose(C, Ct, 3, 2); // Ct is 2x3

    float C_P[6] = {0};
    _mulmat(C, kal->P, C_P, 3, 2, 2); // 3x2 = C(3x2) * P(2x2)

    float C_P_Ct[9] = {0};
    _mulmat(C_P, Ct, C_P_Ct, 3, 2, 3); // 3x3

    float C_P_Ct_R[9] = {0};
    _addmat(C_P_Ct, kal->R, C_P_Ct_R, 3, 3); // S = C P C' + R

    float S_inv[9] = {0};
    bool ok = invert(C_P_Ct_R, S_inv, 3);
    if (!ok) {
    	printf("non inversible");
        return;
    }

    float P_Ct[6] = {0}; // 2x3 = P(2x2) * Ct(2x3)
    _mulmat(kal->P, Ct, P_Ct, 2, 2, 3);

    float K[6] = {0}; // 2x3 = P_Ct(2x3) * S_inv(3x3)
    _mulmat(P_Ct, S_inv, K, 2, 3, 3);

    // State update: x = x + K * y
    kal->phi_rad   += K[0] * y[0] + K[1] * y[1] + K[2] * y[2];
    kal->theta_rad += K[3] * y[0] + K[4] * y[1] + K[5] * y[2];

    // Covariance update: P = (I - K C) P (I - K C)' + K R K'
    float K_C[4] = {0}; // 2x2 = K(2x3) * C(3x2)
    _mulmat(K, C, K_C, 2, 3, 2);

    float negK_C[4] = {0};
    _negate(K_C, 2, 2);

    float I[4] = {1.0f, 0.0f, 0.0f, 1.0f};
    float I_minus_KC[4] = {0};
    _addmat(I, negK_C, I_minus_KC, 2, 2);
    _mulmat(I_minus_KC, kal->P, kal->P, 2, 2, 2);
}
