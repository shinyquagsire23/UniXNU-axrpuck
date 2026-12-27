// The same recording through a Basalt library as Monado loads it (libbasalt.dylib with OpenCV, VIT interface), to compare its error
// with ours. reference_test DIR /path/to/libbasalt.dylib. Its messages go to stdout; the result is the last line.
#include <dlfcn.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "../slam_internal.h"
#include "scene.h"
#include "vit_interface.h"

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  void *library = dlopen(argv[2], RTLD_NOW | RTLD_LOCAL);
  if (!library) return fprintf(stderr, "%s\n", dlerror()), 2;
#define GET(name) const auto name = reinterpret_cast<PFN_vit_##name>(dlsym(library, "vit_" #name))
  GET(tracker_create);
  GET(tracker_start);
  GET(tracker_stop);
  GET(tracker_add_imu_calibration);
  GET(tracker_add_camera_calibration);
  GET(tracker_push_imu_sample);
  GET(tracker_push_img_sample);
  GET(tracker_pop_pose);
  GET(pose_get_data);
  GET(pose_destroy);

  const Sequence s = make_sequence(argv[1], 30);
  const SlamOptions o = slam_default_options();
  vit_config_t config = {};
  config.cam_count = 2;
  vit_tracker_t *tracker = nullptr;
  if (tracker_create(&config, &tracker) != VIT_SUCCESS) return 2;
  for (int c = 0; c < 2; c++) {
    const SlamCamera &from = o.cameras[c];
    vit_camera_calibration_t to = {};
    to.camera_index = c, to.width = kW, to.height = kH, to.frequency = 30;
    to.fx = from.fx, to.fy = from.fy, to.cx = from.cx, to.cy = from.cy;
    to.model = VIT_CAMERA_DISTORTION_KB4, to.distortion_count = 4;
    std::copy(from.kb4, from.kb4 + 4, to.distortion);
    const Mat r = from_quaternion(from.q_imu_cam[0], from.q_imu_cam[1], from.q_imu_cam[2], from.q_imu_cam[3]);
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) to.transform[i * 4 + j] = r.m[i][j];
      to.transform[i * 4 + 3] = from.p_imu_cam[i];
    }
    to.transform[15] = 1;
    tracker_add_camera_calibration(tracker, &to);
  }
  vit_imu_calibration_t imu_calibration = {};
  imu_calibration.frequency = o.imu_hz;
  for (int i = 0; i < 3; i++) {
    imu_calibration.accel.transform[i * 4] = imu_calibration.gyro.transform[i * 4] = 1;
    imu_calibration.accel.noise_std[i] = o.accel_noise, imu_calibration.accel.bias_std[i] = o.accel_bias_walk;
    imu_calibration.gyro.noise_std[i] = o.gyro_noise, imu_calibration.gyro.bias_std[i] = o.gyro_bias_walk;
  }
  tracker_add_imu_calibration(tracker, &imu_calibration);
  if (tracker_start(tracker) != VIT_SUCCESS) return 2;

  FILE *f = fopen(s.pixels.c_str(), "rb");
  std::vector<uint8_t> pixels(size_t(2) * kW * kH);
  size_t imu = 0;
  bool aligned = false;
  Mat turn = {};
  Vec shift = {};
  double position_sum = 0, position_max = 0, angle_sum = 0, angle_max = 0;
  int count = 0;
  for (int64_t ns : s.frame_ns) {
    if (fread(pixels.data(), pixels.size(), 1, f) != 1) return 2;
    for (; imu < s.imu.size() && s.imu[imu].ns <= ns + 12'000'000; imu++) {
      const ImuSample &i = s.imu[imu];
      vit_imu_sample_t sample = {};
      sample.timestamp = i.ns;
      sample.ax = i.accel.x, sample.ay = i.accel.y, sample.az = i.accel.z;
      sample.wx = i.gyro.x, sample.wy = i.gyro.y, sample.wz = i.gyro.z;
      tracker_push_imu_sample(tracker, &sample);
    }
    for (int c = 0; c < 2; c++) {
      vit_img_sample_t sample = {};
      sample.cam_index = c, sample.timestamp = ns, sample.data = pixels.data() + c * kW * kH;
      sample.width = kW, sample.height = kH, sample.stride = kW, sample.size = kW * kH, sample.format = VIT_IMAGE_FORMAT_L8;
      tracker_push_img_sample(tracker, &sample);
    }
    vit_pose_t *pose = nullptr;
    for (int wait = 0; wait < 10000 && !pose; wait++) {
      tracker_pop_pose(tracker, &pose);
      if (!pose) usleep(100);
    }
    if (!pose) continue;
    vit_pose_data_t d = {};
    pose_get_data(pose, &d);
    pose_destroy(pose);
    const Pose truth = true_pose(Sequence::seconds(d.timestamp));
    const Mat r = from_quaternion(d.ox, d.oy, d.oz, d.ow);
    const Vec p = {d.px, d.py, d.pz};
    if (!aligned) {
      const Mat e = truth.r * transpose(r);
      turn = rotation(2, std::atan2(e.m[1][0] - e.m[0][1], e.m[0][0] + e.m[1][1]));
      shift = truth.p - turn * p;
      aligned = true;
    }
    const double position = norm(turn * p + shift - truth.p);
    const double angle = norm(rotation_vector(turn * r * transpose(truth.r))) * 180 / M_PI;
    position_sum += position * position, angle_sum += angle * angle, count++;
    position_max = std::max(position_max, position), angle_max = std::max(angle_max, angle);
  }
  tracker_stop(tracker);
  printf("reference library: position rms %.4f max %.4f m, angle rms %.3f max %.3f deg, %d frames\n",
         std::sqrt(position_sum / count), position_max, std::sqrt(angle_sum / count), angle_max, count);
  fflush(stdout);
  _exit(0);
}
