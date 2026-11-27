#ifndef COG_MATRIX_FILTER_H
#define COG_MATRIX_FILTER_H

#include <Arduino.h>
#include <math.h>

struct Vec3 {
  float x, y, z;
};

// ============================================================
// 1. 2-STATE MATRIX KALMAN FILTER (Angle + Gyro Bias)
// State x = [angle; bias], F = [[1, -dt], [0, 1]], H = [1, 0]
// ============================================================
class Kalman1D {
public:
  float angle = 0.0f; // Estimated angle (rad)
  float bias  = 0.0f; // Estimated gyro bias (rad/s)

  // 2x2 Error Covariance Matrix P
  float P[2][2] = { {0.0f, 0.0f}, {0.0f, 0.0f} };

  // Process noise covariance Q & measurement noise R (tune for BAJA vibration)
  float Q_angle = 0.001f;
  float Q_bias  = 0.003f;
  float R_meas  = 0.05f;

  float update(float accelAngle, float gyroRate, float dt) {
    // --- PREDICT STEP: x_k = F * x_{k-1} + B * u ---
    float rate = gyroRate - bias;
    angle += dt * rate;

    // P_k = F * P_{k-1} * F^T + Q
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // --- UPDATE STEP: Innovation y = z - H * x ---
    float y = accelAngle - angle;

    // Innovation covariance S = H * P * H^T + R
    float S = P[0][0] + R_meas;

    // Kalman Gain K = P * H^T * S^-1
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    // Update state: x = x + K * y
    angle += K0 * y;
    bias  += K1 * y;

    // Update covariance: P = (I - K * H) * P
    float P00_temp = P[0][0];
    float P01_temp = P[0][1];

    P[0][0] -= K0 * P00_temp;
    P[0][1] -= K0 * P01_temp;
    P[1][0] -= K1 * P00_temp;
    P[1][1] -= K1 * P01_temp;

    return angle;
  }
};

// ============================================================
// 2. RIGID-BODY CoG TRANSFORM & MATRIX PIPELINE
// ============================================================
class CoGKinematicsFilter {
private:
  float R_mount[3][3];   // 3x3 Mounting rotation matrix (IMU -> Chassis)
  Vec3 r_lever;          // Position vector from CoG to IMU (metres)
  Vec3 omega_prev = {0, 0, 0};
  Vec3 omega_filt = {0, 0, 0};
  const float GYRO_ALPHA = 0.25f; // Low-pass before differentiating for alpha

  Kalman1D kfRoll;
  Kalman1D kfPitch;

  Vec3 cross(const Vec3 &a, const Vec3 &b) {
    return {
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x
    };
  }

  Vec3 matMul3x3(const float M[3][3], const Vec3 &v) {
    return {
      M[0][0] * v.x + M[0][1] * v.y + M[0][2] * v.z,
      M[1][0] * v.x + M[1][1] * v.y + M[1][2] * v.z,
      M[2][0] * v.x + M[2][1] * v.y + M[2][2] * v.z
    };
  }

public:
  // Initialize with mounting misalignment angles (radians) and lever arm (metres)
  void init(float mountRoll, float mountPitch, float mountYaw, Vec3 leverArmMeters) {
    r_lever = leverArmMeters;

    float cr = cosf(mountRoll),  sr = sinf(mountRoll);
    float cp = cosf(mountPitch), sp = sinf(mountPitch);
    float cy = cosf(mountYaw),   sy = sinf(mountYaw);

    // ZYX Euler Rotation Matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)
    R_mount[0][0] = cy * cp;
    R_mount[0][1] = cy * sp * sr - sy * cr;
    R_mount[0][2] = cy * sp * cr + sy * sr;

    R_mount[1][0] = sy * cp;
    R_mount[1][1] = sy * sp * sr + cy * cr;
    R_mount[1][2] = sy * sp * cr - cy * sr;

    R_mount[2][0] = -sp;
    R_mount[2][1] = cp * sr;
    R_mount[2][2] = cp * cr;
  }

  // Inputs: raw calibrated accel (m/s^2), raw calibrated gyro (rad/s), dt (sec)
  // Output: linear acceleration at CoG in chassis frame (m/s^2), gravity removed
  Vec3 computeCoGLinearAccel(Vec3 a_raw, Vec3 w_raw, float dt) {
    // Step 1: Rotate IMU readings into chassis-aligned frame
    Vec3 a_imu = matMul3x3(R_mount, a_raw);
    Vec3 w_imu = matMul3x3(R_mount, w_raw);

    // Step 2: Filter angular velocity & compute angular acceleration (alpha)
    omega_filt.x = GYRO_ALPHA * w_imu.x + (1.0f - GYRO_ALPHA) * omega_filt.x;
    omega_filt.y = GYRO_ALPHA * w_imu.y + (1.0f - GYRO_ALPHA) * omega_filt.y;
    omega_filt.z = GYRO_ALPHA * w_imu.z + (1.0f - GYRO_ALPHA) * omega_filt.z;

    Vec3 alpha = {
      (omega_filt.x - omega_prev.x) / dt,
      (omega_filt.y - omega_prev.y) / dt,
      (omega_filt.z - omega_prev.z) / dt
    };
    omega_prev = omega_filt;

    // Step 3: Lever-arm compensation: a_CoG = a_IMU - (alpha x r) - w x (w x r)
    Vec3 tang = cross(alpha, r_lever);
    Vec3 cent = cross(omega_filt, cross(omega_filt, r_lever));

    Vec3 a_cog = {
      a_imu.x - tang.x - cent.x,
      a_imu.y - tang.y - cent.y,
      a_imu.z - tang.z - cent.z
    };

    // Step 4: Kalman Filter for Roll & Pitch to strip gravity
    float accelRoll  = atan2f(a_cog.y, a_cog.z);
    float accelPitch = atan2f(-a_cog.x, sqrtf(a_cog.y * a_cog.y + a_cog.z * a_cog.z));

    float roll  = kfRoll.update(accelRoll, omega_filt.x, dt);
    float pitch = kfPitch.update(accelPitch, omega_filt.y, dt);

    // Step 5: Subtract gravity projection (g = 9.81 m/s^2)
    const float G = 9.81f;
    Vec3 g_body = {
      -G * sinf(pitch),
       G * cosf(pitch) * sinf(roll),
       G * cosf(pitch) * cosf(roll)
    };

    return {
      a_cog.x - g_body.x,
      a_cog.y - g_body.y,
      a_cog.z - g_body.z
    };
  }
};

#endif