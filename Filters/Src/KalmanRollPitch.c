/*
 * KalmanRollPitch.c
 *
 *  Corrected Oct 28, 2025 — fixes for discrete covariance prediction, degree conversion, and debug outputs.
 */

#include "KalmanRollPitch.h"
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

float kal_phi_ang = 0.0f;
float kal_theta_ang = 0.0f;
float imu_pitch_ang = 0.0f;
float imu_roll_ang = 0.0f;
float gyro_pitch_ang = 0.0f;
float gyro_roll_ang = 0.0f;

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

/* Debug/inspection globals (optional) */
float predicted_phi, predicted_theta;
float measured_phi, measured_theta;

/*
 * Initialize Kalman struct.
 * Expect Q to be 4 elements (2x2) and R to be 9 elements (3x3).
 */
void KalmanRollPitch_Init(KalmanRollPitch_t *kal, float Pinit, float *Q, float *R){
    kal->phi_rad = 0.0f;
    kal->theta_rad = 0.0f;

    /* P as 2x2: [P00, P01; P10, P11] stored row-major */
    kal->P[0] = Pinit;
    kal->P[1] = 0.0f;
    kal->P[2] = 0.0f;
    kal->P[3] = Pinit;

    /* Q is 2x2 */
    kal->Q[0] = Q[0];
    kal->Q[1] = Q[1];
    kal->Q[2] = Q[2];
    kal->Q[3] = Q[3];

    /* R is 3x3 */
    for (int i = 0; i < 9; ++i) kal->R[i] = R[i];
}

/*
 * Predict step:
 *  x_{k+1} = x_k + T * f(x_k, u)
 *  P_{k+1} = A * P_k * A' + Qd
 *  where A = I + T * F (F = df/dx continuous-time Jacobian)
 */
void KalmanRollPitch_Predict(KalmanRollPitch_t *kal, MPU6050_t *imu, float T){
    /* Extract gyro measurements (body rates) */
    float p = imu->Gx;
    float q = imu->Gy;
    float r = imu->Gz;

    /* Keep angles in principal range before computation */
    //angle_round(&kal->phi_rad);
    //angle_round(&kal->theta_rad);

    /* Current trig values */
    float sp = sinf(kal->phi_rad);
    float cp = cosf(kal->phi_rad);
    float tt = tanf(kal->theta_rad);

    /* State prediction: Euler integration of the nonlinear model */
    /* f1 = p + tan(theta)*( sin(phi)*q + cos(phi)*r )
       f2 = cos(phi)*q - sin(phi)*r
    */
    kal->phi_rad   = kal->phi_rad + T * (p + tt * (sp * q + cp * r));
    kal->theta_rad = kal->theta_rad + T * (cp * q - sp * r);

    predicted_phi = kal->phi_rad;
    predicted_theta = kal->theta_rad;

    /* Recompute trigs at predicted state */
    sp = sinf(kal->phi_rad);
    cp = cosf(kal->phi_rad);
    tt = tanf(kal->theta_rad);

    /* Continuous-time Jacobian F (2x2):
       F = [ df1/dphi , df1/dtheta
             df2/dphi , df2/dtheta ]
       where df1/dphi = tan(theta)*(cos(phi)*q - sin(phi)*r)
             df1/dtheta = (1 + tan^2(theta))*(sin(phi)*q + cos(phi)*r)
             df2/dphi = -(q*sin(phi) + r*cos(phi))
             df2/dtheta = 0
    */
    float Fcont[4];
    Fcont[0] = tt * (cp * q - sp * r);                         /* df1/dphi */
    Fcont[1] = ( (tt*tt + 1.0f) * (sp * q + cp * r) );         /* df1/dtheta = sec^2 * (...) */
    Fcont[2] = -(q * sp + r * cp);                             /* df2/dphi */
    Fcont[3] = 0.0f;                                           /* df2/dtheta */

    /* Discrete-time transition matrix A = I + T * Fcont */
    float A[4];
    A[0] = 1.0f + T * Fcont[0];
    A[1] = T * Fcont[1];
    A[2] = T * Fcont[2];
    A[3] = 1.0f + T * Fcont[3];

    /* Predict covariance: P = A * P * A' + Q  (all 2x2 matrices) */
    float AP[4] = {0};
    _mulmat(A, kal->P, AP, 2, 2, 2);         /* AP = A * P */
    float At[4] = {0};
    _transpose(A, At, 2, 2);                 /* At = A' */
    float APAt[4] = {0};
    _mulmat(AP, At, APAt, 2, 2, 2);          /* APAt = A * P * A' */
    _addmat(APAt, kal->Q, kal->P, 2, 2);     /* P = APAt + Q */
}

/*
 * Update step:
 *  y = z - h(x)
 *  S = C P C' + R
 *  K = P C' S^{-1}
 *  x = x + K y
 *  P = (I - K C) P (I - K C)' + K R K'
 *
 * Measurement model: accelerometer measures gravity vector:
 *  h = [ g*sin(theta),
 *       -g*cos(theta)*sin(phi),
 *       -g*cos(theta)*cos(phi) ]
 */
void KalmanRollPitch_Update(KalmanRollPitch_t *kal, MPU6050_t *imu){
    float phi = kal->phi_rad;
    float theta = kal->theta_rad;

    float sp = sinf(phi), cp = cosf(phi);
    float st = sinf(theta), ct = cosf(theta);

    /* Predicted accelerometer-based gravity vector */
    float h[3] = { g * st,
                  -g * ct * sp,
                  -g * ct * cp };

    /* Innovation: measurement minus predicted */
    float y[3] = { imu->Ax - h[0], imu->Ay - h[1], imu->Az - h[2] };

    /* For debugging: compute measured roll/pitch from accel (in radians) */
    /* measured_phi = atan2(-Ay, -Az); measured_theta = atan2(Ax, sqrt(Ay^2 + Az^2)) */
    //measured_phi = atan2f(-imu->Ay, -imu->Az);
    //measured_theta = atan2f(imu->Ax, sqrtf(imu->Ay * imu->Ay + imu->Az * imu->Az));

    /* Jacobian C (3x2): rows correspond to dh/dx for [phi, theta] */
    float C[6] = {
        0.0f,        g * ct,            /* dh0/dphi, dh0/dtheta */
        -g * ct * cp, g * st * sp,     /* dh1/dphi, dh1/dtheta */
         g * ct * sp, g * st * cp      /* dh2/dphi, dh2/dtheta */
    };

    /* Compute K = P * C' * inv(C * P * C' + R) */
    float Ct[6] = {0};
    _transpose(C, Ct, 3, 2); /* Ct is 2x3 */

    float C_P[6] = {0};
    _mulmat(C, kal->P, C_P, 3, 2, 2); /* 3x2 = C(3x2) * P(2x2) */

    float C_P_Ct[9] = {0};
    _mulmat(C_P, Ct, C_P_Ct, 3, 2, 3); /* 3x3 */

    float C_P_Ct_R[9] = {0};
    _addmat(C_P_Ct, kal->R, C_P_Ct_R, 3, 3); /* S = C P C' + R */

    float S_inv[9] = {0};
    bool ok = invert(C_P_Ct_R, S_inv, 3);
    if (!ok) {
        /* Singular measurement covariance; skip update */
    	printf("non inversible");
        return;
    }

    float P_Ct[6] = {0}; /* 2x3 = P (2x2) * Ct (2x3) */
    _mulmat(kal->P, Ct, P_Ct, 2, 2, 3);

    float K[6] = {0}; /* 2x3 = P_Ct (2x3) * S_inv (3x3) */
    _mulmat(P_Ct, S_inv, K, 2, 3, 3);
    
    /* Print Kalman gain matrix K (2x3) */
    printf("K: [%.4f %.4f %.4f; %.4f %.4f %.4f]\r\n", 
           K[0], K[1], K[2], K[3], K[4], K[5]);
    
    if (K[0] > 0.7 || K[1] > 0.7 || K[2] > 0.7 || K[3] > 0.7 || K[4] > 0.7 || K[5] > 0.7){
        K[0] = 0.7;
        K[1] = 0.7;
        K[2] = 0.7;
        K[3] = 0.7;
        K[4] = 0.7;
        K[5] = 0.7;
        printf("clamping");
    }

    /* State update: x = x + K * y */
    kal->phi_rad   += K[0] * y[0] + K[1] * y[1] + K[2] * y[2];
    kal->theta_rad += K[3] * y[0] + K[4] * y[1] + K[5] * y[2];

    /* Covariance update: P = (I - K C) P (I - K C)' + K R K' */
    float K_C[4] = {0};       /* 2x2 = K (2x3) * C (3x2) */
    _mulmat(K, C, K_C, 2, 3, 2);

    float negK_C[4] = {0};
    _negate(K_C, 2, 2);       /* -K*C */

    float I[4] = {1.0f, 0.0f, 0.0f, 1.0f};
    float I_minus_KC[4] = {0};
    _addmat(I, negK_C, I_minus_KC, 2, 2);

    float I_minus_KC_t[4] = {0};
    _transpose(I_minus_KC, I_minus_KC_t, 2, 2);

    float temp1[4] = {0};
    _mulmat(I_minus_KC, kal->P, temp1, 2, 2, 2);

    float newP_part[4] = {0};
    _mulmat(temp1, I_minus_KC_t, newP_part, 2, 2, 2);

    float K_R[6] = {0}; /* 2x3 = K (2x3) * R (3x3) */
    _mulmat(K, kal->R, K_R, 2, 3, 3);

    float Kt[6] = {0};
    _transpose(K, Kt, 2, 3); /* 3x2 */

    float K_R_Kt[4] = {0};
    _mulmat(K_R, Kt, K_R_Kt, 2, 3, 2);

    _addmat(newP_part, K_R_Kt, kal->P, 2, 2);

    /* Prevent covariance collapse - add process noise to maintain filter responsiveness */
    kal->P[0] += 0.1f * kal->Q[0];  // Significant diagonal inflation  
    kal->P[3] += 0.1f * kal->Q[3];  // Keeps K values from going to zero

    /* Keep angles wrapped and print debug info (degrees) */
    //angle_round(&kal->phi_rad);
    //angle_round(&kal->theta_rad);

    /* Print predicted and measured for debugging (degrees) */
    /*printf("KF_out: %.3f°, %.3f° | Meas: %.3f°, %.3f°\r\n",
           kal->phi_rad * 180.0f / M_PI,
           kal->theta_rad * 180.0f / M_PI,
           imu->pitch * 180.0f / M_PI,
           imu->roll * 180.0f / M_PI + 180
		   );*/
    //angle_round(&kal->phi_rad);
    //angle_round(&kal->theta_rad);
    //angle_round(&imu->pitch);
    //angle_round(&imu->roll);
    kal_phi_ang = kal->phi_rad  * 180.0f / M_PI;
    kal_theta_ang = (kal->theta_rad  * 180.0f / M_PI) - 180;
    imu_pitch_ang = imu->pitch * 180.0f / M_PI;
    imu_roll_ang = imu->roll * 180.0f / M_PI;
    gyro_roll_ang = imu->Gxang * 180 / M_PI;
    gyro_pitch_ang = imu->Gyang * 180 / M_PI;
    if (kal_phi_ang<-360.0){
    	kal_phi_ang+=360.0;
    }
    else if (kal_phi_ang>360.0){
    	kal_phi_ang-=360.0;
    }
    // Arduino Serial Plotter compatible format: tab-separated values
    printf("%.3f\t%.3f\t%.3f\r\n",
            imu_roll_ang, kal_phi_ang,gyro_roll_ang);
}
