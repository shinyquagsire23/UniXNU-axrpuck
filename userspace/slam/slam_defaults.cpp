// The headset's calibration and the settings slam_open uses.
#include "slam_internal.h"
#include "../../package/AxrpuckCalibration.h"

SlamOptions slam_default_options(const AxrpuckCalibration *glasses) {
  static const AxrpuckCalibration built_in = AXRPUCK_CALIBRATION_DEFAULT;
  SlamOptions o = {};
  for (int i = 0; i < 2; ++i) {     // 0: trackingC, the left one; 1: trackingD
    const AxrpuckLens &l = (glasses ? glasses : &built_in)->tracking[i];
    SlamCamera &c = o.cameras[i];
    c.fx = l.fx;
    c.fy = l.fy;
    c.cx = l.cx;
    c.cy = l.cy;
    for (int n = 0; n < 4; ++n) c.kb4[n] = l.k[n];
    for (int n = 0; n < 4; ++n) c.q_imu_cam[n] = l.q[n];
    for (int n = 0; n < 3; ++n) c.p_imu_cam[n] = l.p[n];
  }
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
