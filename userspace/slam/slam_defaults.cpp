// The headset's calibration and the settings slam_open uses.
#include "slam_internal.h"

SlamOptions slam_default_options() {
  SlamOptions o = {};
  // Factory calibration of the headset, as in the Monado driver for it (BSL-1.0): xreal_aura/aura_shared.c,
  // aura_shared_setup_slam_and_hand_tracking. cam0 = trackingC, cam1 = trackingD.
  const double fx0 = 238.72111511230469, fy0 = 238.69480895996094, fx1 = 237.59829711914062, fy1 = 237.77188110351562;
  o.cameras[0] = {fx0,
                  fy0,
                  326.76925659179688 + fx0 * 0.0013584927655756474,
                  253.16748046875 + fy0 * 0.0029332190752029419,
                  {-0.00045283, 0.00796613, -0.00834916, 0.00129955},
                  {-0.99989544, -0.01273086, 0.00228055, 0.00646761},
                  {-0.00786451, 0.00292922, -0.00235690}};
  o.cameras[1] = {fx1,
                  fy1,
                  311.32843017578125 + fx1 * -0.00090400263434275985,
                  261.78457641601562 + fy1 * 0.0014266053913161159,
                  {0.01001440, -0.00900410, 0.00138913, -0.00052878},
                  {-0.99610518, -0.00671478, -0.08757431, 0.00775432},
                  {0.12819241, 0.00543593, 0.00866463}};
  o.imu_hz = 500;
  o.accel_noise = 0.00244;
  o.accel_bias_walk = 0.00281;
  o.gyro_noise = 0.00019;
  o.gyro_bias_walk = 0.000033;

  o.threads = 2;
  o.grid = 50;
  o.levels = 3;
  o.flow_iterations = 8;
  o.flow_min_step = 0.01;
  o.solver_iterations = 5;
  o.keyframes = 7;
  o.states = 3;
  o.noisy = 3.5;
  o.first_gyro_bias = 0.02;
  o.first_accel_bias = 0.316;
  return o;
}
