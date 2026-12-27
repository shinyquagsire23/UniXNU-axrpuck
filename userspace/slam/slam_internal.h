// What slam_open fills in by itself; the tests change it to measure settings and to prove that wrong calibrations are noticed.
#pragma once
#include "slam_core.h"

struct SlamCamera {
  double fx, fy, cx, cy;
  double kb4[4];
  double q_imu_cam[4];  // x y z w, Hamilton, camera (x right, y down, z forward) to IMU_0
  double p_imu_cam[3];  // metres
};

struct SlamOptions {
  SlamCamera cameras[2];
  double imu_hz;
  // Continuous-time densities: noise per sqrt(Hz), bias walk per sqrt(s) (see README)
  double accel_noise, accel_bias_walk, gyro_noise, gyro_bias_walk;
  int threads;          // that compute: optical flow, solver, and more for oneTBB if above 2
  int grid;             // one tracked point per grid x grid pixels
  int levels;           // image pyramid levels above full size
  int flow_iterations;  // per level
  double flow_min_step;  // pixels: a smaller step ends the iterations of a level; 0: always do all
  int solver_iterations;
  int keyframes, states;
  double noisy;         // grey levels of noise (sigma) from which a picture is smoothed first; 0: never
  double first_gyro_bias, first_accel_bias;  // rad/s, m/s^2: how far from 0 the biases may be at the start (sigma)
};

SlamOptions slam_default_options(const AxrpuckCalibration *glasses = nullptr);
void *slam_open_with(const SlamOptions &options, char *error, size_t capacity);
void slam_force_reset(void *slam);  // start over at the next frame, as after an internal failure
unsigned slam_resets(void *slam);
