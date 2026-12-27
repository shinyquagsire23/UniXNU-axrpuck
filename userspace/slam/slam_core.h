// 6DoF head tracking for the Aura: Basalt's visual-inertial tracker behind a small C interface.
// See README.md.
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct slam_pose {
  int64_t ns;             // time of the camera frame this state belongs to: carry it forward with the motion sensor to draw
  double position[3];     // IMU_0 in the world, metres; world is Z-up, starts at 0 with arbitrary yaw
  double orientation[4];  // x y z w, turns IMU_0 vectors into world vectors
  double velocity[3];     // world, m/s
  double gyro_bias[3];    // rad/s, subtract from slam_imu's gyro
  double accel_bias[3];   // m/s^2, subtract from slam_imu's accel
  uint32_t frames;        // stereo frames tracked since slam_open
  uint32_t dropped;       // stereo frames not used: tracker behind, time not increasing, or no IMU samples yet
  float mean, contrast, noise;  // the newest left picture as it came, in grey levels (contrast and noise: sigma)
  uint32_t smoothed;      // it had so much noise that it was smoothed first
  float ms_per_frame;     // smoothed time spent on one stereo frame, waiting not counted
};

// Threads: slam_imu and slam_frame may be called from two different threads, but each from one thread at a time.
// slam_pose may be called from any thread. slam_close must be the last call.

// NULL on failure, with the reason in error. Environment: SLAM_THREADS (default 2) = threads that compute; more than 2 shortens the latency;
// SLAM_PRIORITY = a fixed priority for its threads (round robin), else they keep the usual one.
// glasses: their calibration (package/AxrpuckCalibration.h); NULL: the built-in one.
struct AxrpuckCalibration;
void *slam_open(const struct AxrpuckCalibration *glasses, char *error, size_t capacity);
// rad/s and m/s^2 in the IMU_0 frame, factory bias and scale already applied; ns strictly increasing. An accelerometer at rest
// reads +9.81 along the axis that points up.
void slam_imu(void *slam, int64_t ns, const double gyro[3], const double accel[3]);
// 640x512, 8 bits each, no padding. left = cam0 (trackingC). ns = mid-exposure on the clock of slam_imu. Copies and returns.
void slam_frame(void *slam, int64_t ns, const uint8_t *left, const uint8_t *right);
// Newest state; 0 when there is none yet.
int slam_pose(void *slam, struct slam_pose *out);
void slam_close(void *slam);

#ifdef __cplusplus
}
#endif
