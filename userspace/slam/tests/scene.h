// A synthetic recording with known truth: a furnished room seen by the headset's two fisheye cameras and its motion sensor.
// Everything here is written independently of Basalt and of slam_core.cpp, including the copy of the calibration.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

constexpr int kW = 640, kH = 512;

struct Vec {
  double x, y, z;
};
struct Mat {
  double m[3][3];
};
Vec operator+(Vec a, Vec b);
Vec operator-(Vec a, Vec b);
Vec operator*(Vec a, double s);
double dot(Vec a, Vec b);
double norm(Vec a);
Vec operator*(const Mat &m, Vec v);
Mat operator*(const Mat &a, const Mat &b);
Mat transpose(const Mat &m);
Mat rotation(int axis, double angle);           // about x, y or z
Mat from_quaternion(double x, double y, double z, double w);
Vec rotation_vector(const Mat &m);

struct Pose {
  Mat r;  // IMU_0 to world (Z up)
  Vec p;
};

struct ImuSample {
  int64_t ns;
  Vec gyro, accel;     // with bias and noise
  Vec true_accel_up;   // the part of accel that is gravity's, to build the wrong-sign variant
};

constexpr double kStart = 1.0;  // seconds of rest before moving
Pose true_pose(double t, bool shake = false);

struct Sequence {
  std::vector<ImuSample> imu;
  std::vector<int64_t> frame_ns;
  std::string pixels;  // file: left, right for each frame
  static constexpr int64_t kEpoch = 1'000'000'000'000;
  static double seconds(int64_t ns) { return double(ns - kEpoch) * 1e-9; }
};

// Renders into directory (or reuses what is there)
Sequence make_sequence(const std::string &directory, double seconds, bool shake = false);
