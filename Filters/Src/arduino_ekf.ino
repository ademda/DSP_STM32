#include <Wire.h>
#include <math.h>

// ---- Global IMU data ----
float RateRoll, RatePitch, RateYaw; // deg/s
float AccX, AccY, AccZ;
float AngleRoll_deg, AnglePitch_deg; // accelerometer-derived (degrees)
float RateCalibrationRoll = 0.0f, RateCalibrationPitch = 0.0f, RateCalibrationYaw = 0.0f;
int RateCalibrationNumber;

// ---- EKF variables ----
const float dt = 0.004f; // 4 ms loop time

// State [phi, theta] in radians
float X[2] = {0.0f, 0.0f};

// Gyro-only integrated angles (radians) for diagnostics
float Ggyro[2] = {0.0f, 0.0f};

// Covariance matrix P (2x2)
float P[2][2] = {
  // smaller initial uncertainty (radians^2). Previously 4.0 (very large) which makes
  // Kalman gain ~= I and causes the filter to copy measurements (overfitting).
  {0.0005f, 0.0f},
  {0.0f, 0.0005f}
};

// Process noise covariance Q (tune these)
float Q[2][2] = {
  // smaller process noise; increase if you want the filter to follow gyro-driven model more
  {0.0001f, 0.0f},
  {0.0f, 0.0001f}
};

// Measurement noise covariance R (since we treat measurement = angles directly, R is 2x2)
float Rm[2][2] = {
  // measurement noise (angle from accelerometer). Set to a reasonable value (deg^2 -> rad^2).
  // Here we start with 4 deg^2 converted to rad^2. Increase to give less weight to accel.
  { 0.038f, 0.0f },
  { 0.0f, 0.038f }
};
/*{ 0.0076154f, 0.0f },
  { 0.0f, 0.0076154f }*/
uint32_t LoopTimer;

// ---------------------------------------------------
void gyro_signals(void) {
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();

  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);
  int16_t GyroX = Wire.read() << 8 | Wire.read();
  int16_t GyroY = Wire.read() << 8 | Wire.read();
  int16_t GyroZ = Wire.read() << 8 | Wire.read();

  // MPU6050 with FS=500 deg/s -> sensitivity 65.5 LSB/(deg/s)
  RateRoll  = (float)GyroX / 65.5f;
  RatePitch = (float)GyroY / 65.5f;
  RateYaw   = (float)GyroZ / 65.5f;

  // Accelerometer: assuming FS = +/-8g (your scaling used 4096) - keep same
  AccX = (float)AccXLSB / 4096.0f;
  AccY = (float)AccYLSB / 4096.0f;
  AccZ = (float)AccZLSB / 4096.0f;

  // Calculate roll and pitch from accelerometer (in degrees as before)
  AngleRoll_deg  = atan2f(AccY, sqrtf(AccX * AccX + AccZ * AccZ)) * (180.0f / M_PI);
  AnglePitch_deg = -atan2f(AccX, sqrtf(AccY * AccY + AccZ * AccZ)) * (180.0f / M_PI);
}

// ---------------------------------------------------
// EKF step: uses gyro rates (deg/s) and accelerometer angles (deg)
void ekf_step(float g_roll_deg, float g_pitch_deg, float g_yaw_deg, float meas_roll_deg, float meas_pitch_deg) {
  // Convert to radians
  float p = g_roll_deg  * (M_PI / 180.0f); // rad/s
  float q = g_pitch_deg * (M_PI / 180.0f);
  float r = g_yaw_deg   * (M_PI / 180.0f);

  // Convert measurements to radians
  float z[2];
  z[0] = meas_roll_deg  * (M_PI / 180.0f);
  z[1] = meas_pitch_deg * (M_PI / 180.0f);

  // Check accelerometer magnitude to detect large linear accelerations.
  // The accelerometer is expected to measure ~1 g when only gravity acts on it.
  // If the magnitude deviates significantly from 1g, the computed "meas_roll_deg"/"meas_pitch_deg"
  // are unreliable and we should skip the measurement update (i.e. only predict).
  float acc_mag = sqrtf(AccX*AccX + AccY*AccY + AccZ*AccZ);
  const float acc_mag_threshold = 0.25f; // allow +/- 0.25 g tolerance (tune as needed)
  bool useAccel = (fabsf(acc_mag - 1.0f) <= acc_mag_threshold);

  // --- Prediction (nonlinear) ---
  float phi = X[0];
  float theta = X[1];

  // Avoid cos(theta) too close to 0
  float cos_t = cosf(theta);
  if (fabsf(cos_t) < 1e-4f) {
    // clamp a little to avoid numerical blowups
    if (theta > 0) cos_t = 1e-4f;
    else cos_t = -1e-4f;
  }
  float tan_t = tanf(theta);
  float sec_t = 1.0f / cos_t;
  float sec_t_sq = sec_t * sec_t;

  // continuous-time nonlinear dynamics:
  // phi_dot   = p + sin(phi)*tan(theta)*q + cos(phi)*tan(theta)*r
  // theta_dot = cos(phi)*q - sin(phi)*r
  float f1 = p + sinf(phi) * tan_t * q + cosf(phi) * tan_t * r;
  float f2 = cosf(phi) * q - sinf(phi) * r;

  // discrete Euler integration
  X[0] = X[0] + dt * f1;
  X[1] = X[1] + dt * f2;

  // Jacobian J = df/dx (2x2)
  // df1/dphi = cos(phi)*tan(theta)*q - sin(phi)*tan(theta)*r
  float df1_dphi = cosf(phi) * tan_t * q - sinf(phi) * tan_t * r;
  // df1/dtheta = (sin(phi)*q + cos(phi)*r) * sec^2(theta)
  float df1_dtheta = (sinf(phi) * q + cosf(phi) * r) * sec_t_sq;
  // df2/dphi = -sin(phi)*q - cos(phi)*r
  float df2_dphi = -sinf(phi) * q - cosf(phi) * r;
  float df2_dtheta = 0.0f;

  // Discrete-time state transition matrix F = I + dt * J
  float F[2][2];
  F[0][0] = 1.0f + dt * df1_dphi;
  F[0][1] = dt * df1_dtheta;
  F[1][0] = dt * df2_dphi;
  F[1][1] = 1.0f + dt * df2_dtheta;

  // Predict covariance: P = F * P * F^T + Q
  // temp = F * P
  float tmp[2][2];
  tmp[0][0] = F[0][0]*P[0][0] + F[0][1]*P[1][0];
  tmp[0][1] = F[0][0]*P[0][1] + F[0][1]*P[1][1];
  tmp[1][0] = F[1][0]*P[0][0] + F[1][1]*P[1][0];
  tmp[1][1] = F[1][0]*P[0][1] + F[1][1]*P[1][1];

  // P = tmp * F^T + Q
  float P_pred[2][2];
  P_pred[0][0] = tmp[0][0]*F[0][0] + tmp[0][1]*F[0][1] + Q[0][0];
  P_pred[0][1] = tmp[0][0]*F[1][0] + tmp[0][1]*F[1][1] + Q[0][1];
  P_pred[1][0] = tmp[1][0]*F[0][0] + tmp[1][1]*F[0][1] + Q[1][0];
  P_pred[1][1] = tmp[1][0]*F[1][0] + tmp[1][1]*F[1][1] + Q[1][1];

  // replace P
  P[0][0] = P_pred[0][0];
  P[0][1] = P_pred[0][1];
  P[1][0] = P_pred[1][0];
  P[1][1] = P_pred[1][1];
  // --- Measurement update (only if accelerometer looks reliable) ---
  if (useAccel) {
    // We are treating measurement model h(x) = x (i.e. accelerometer-derived angles directly observe state)
    // so H = I (2x2)
    // Innovation y = z - H * X = z - X
    float y0 = z[0] - X[0];
    float y1 = z[1] - X[1];

    // S = H * P * H^T + Rm = P + Rm
    float S00 = P[0][0] + Rm[0][0];
    float S01 = P[0][1] + Rm[0][1];
    float S10 = P[1][0] + Rm[1][0];
    float S11 = P[1][1] + Rm[1][1];

    // Compute inverse of S (2x2)
    float detS = S00 * S11 - S01 * S10;
    if (fabsf(detS) < 1e-12f) detS = (detS >= 0) ? 1e-12f : -1e-12f;
    float invS00 =  S11 / detS;
    float invS01 = -S01 / detS;
    float invS10 = -S10 / detS;
    float invS11 =  S00 / detS;

    // Kalman gain K = P * H^T * S^-1 = P * S^-1 (since H = I)
    float K00 = P[0][0]*invS00 + P[0][1]*invS10;
    float K01 = P[0][0]*invS01 + P[0][1]*invS11;
    float K10 = P[1][0]*invS00 + P[1][1]*invS10;
    float K11 = P[1][0]*invS01 + P[1][1]*invS11;

    // Optional: clamp Kalman gain elements to avoid extreme trust in measurement
    const float K_clamp = 0.95f;
    if (K00 > K_clamp) K00 = K_clamp; if (K00 < 0.0f) K00 = 0.0f;
    if (K11 > K_clamp) K11 = K_clamp; if (K11 < 0.0f) K11 = 0.0f;
    if (K01 > K_clamp) K01 = K_clamp; if (K01 < -K_clamp) K01 = -K_clamp;
    if (K10 > K_clamp) K10 = K_clamp; if (K10 < -K_clamp) K10 = -K_clamp;

    // Update state
    X[0] = X[0] + K00 * y0 + K01 * y1;
    X[1] = X[1] + K10 * y0 + K11 * y1;

    // Update covariance: P = (I - K*H) * P = (I - K) * P  (since H=I)
    float I_K00 = 1.0f - K00;
    float I_K01 =     - K01;
    float I_K10 =     - K10;
    float I_K11 = 1.0f - K11;

    float P_upd00 = I_K00*P[0][0] + I_K01*P[1][0];
    float P_upd01 = I_K00*P[0][1] + I_K01*P[1][1];
    float P_upd10 = I_K10*P[0][0] + I_K11*P[1][0];
    float P_upd11 = I_K10*P[0][1] + I_K11*P[1][1];

    P[0][0] = P_upd00;
    P[0][1] = P_upd01;
    P[1][0] = P_upd10;
    P[1][1] = P_upd11;
  } else {
    // Skip measurement update when accel is unreliable. Optionally increase P to reflect
    // that uncertainty is higher when skipping updates (simple heuristic):
    P[0][0] += 0.5f * Q[0][0];
    P[1][1] += 0.5f * Q[1][1];
  }
}

// ---------------------------------------------------
void setup() {
  Serial.begin(57600);
  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);
  Wire.setClock(400000);
  Wire.begin();

  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Gyro calibration
  RateCalibrationRoll = RateCalibrationPitch = RateCalibrationYaw = 0.0f;
  for (RateCalibrationNumber = 0; RateCalibrationNumber < 2000; RateCalibrationNumber++) {
    gyro_signals();
    RateCalibrationRoll  += RateRoll;
    RateCalibrationPitch += RatePitch;
    RateCalibrationYaw   += RateYaw;
    delay(1);
  }
  RateCalibrationRoll  /= 2000.0f;
  RateCalibrationPitch /= 2000.0f;
  RateCalibrationYaw   /= 2000.0f;

  LoopTimer = micros();

  // Header for plotter: Acc (raw), EKF, Gyro-only, per axis
  Serial.println("AccRoll\tKalRoll\tGyroRoll\tAccPitch\tKalPitch\tGyroPitch");
}

// ---------------------------------------------------
void loop() {
  gyro_signals();

  // ...existing code...
  // Remove calibration offsets (still in deg/s)
  RateRoll  -= RateCalibrationRoll;
  RatePitch -= RateCalibrationPitch;
  RateYaw   -= RateCalibrationYaw;

  // --- gyro-only integration using the same nonlinear kinematic model (rad) ---
  static float Gmodel[2] = {0.0f, 0.0f}; // phi, theta (rad)
  // convert body rates deg/s -> rad/s
  float p = RateRoll  * (M_PI / 180.0f);
  float q = RatePitch * (M_PI / 180.0f);
  float r = RateYaw   * (M_PI / 180.0f);
  float phi_m = Gmodel[0];
  float theta_m = Gmodel[1];
  float cos_t = cosf(theta_m);
  if (fabsf(cos_t) < 1e-6f) cos_t = (theta_m > 0) ? 1e-6f : -1e-6f;
  float tan_t = tanf(theta_m);
  // kinematics identical to ekf_step prediction
  float f1m = p + sinf(phi_m) * tan_t * q + cosf(phi_m) * tan_t * r;
  float f2m = cosf(phi_m) * q - sinf(phi_m) * r;
  Gmodel[0] += dt * f1m;
  Gmodel[1] += dt * f2m;
  // ...existing code...

  // Run EKF (we pass gyro rates in deg/s and acc angles in deg)
  ekf_step(RateRoll, RatePitch, RateYaw, AngleRoll_deg, AnglePitch_deg);

  // ---- Print for Arduino Serial Plotter ----
  // Order matches header: AccRoll, KalRoll, GyroRoll, AccPitch, KalPitch, GyroPitch
  Serial.print(AngleRoll_deg);   Serial.print("\t");  // Raw accelerometer roll (deg)
  Serial.print(X[0] * (180.0f / M_PI));  Serial.print("\t");  // Filtered roll (deg)
  Serial.print(Gmodel[0] * (180.0f / M_PI)); Serial.print("\t"); // Gyro-only roll (deg)
  Serial.print(AnglePitch_deg);  Serial.print("\t");  // Raw accelerometer pitch (deg)
  Serial.print(X[1] * (180.0f / M_PI));  Serial.print("\t");  // Filtered pitch (deg)
  Serial.println(Gmodel[1] * (180.0f / M_PI));                         // Gyro-only pitch (deg)

  // Maintain 4 ms loop time
  while (micros() - LoopTimer < 4000);
  LoopTimer = micros();
}
