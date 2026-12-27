#include "scene.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <thread>

Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec operator*(Vec a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double norm(Vec a) { return std::sqrt(dot(a, a)); }
Vec operator*(const Mat &m, Vec v) {
  return {m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z, m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
          m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z};
}
Mat operator*(const Mat &a, const Mat &b) {
  Mat r = {};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      for (int k = 0; k < 3; k++) r.m[i][j] += a.m[i][k] * b.m[k][j];
  return r;
}
Mat transpose(const Mat &m) {
  Mat r;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) r.m[i][j] = m.m[j][i];
  return r;
}
Mat rotation(int axis, double angle) {
  const int i = (axis + 1) % 3, j = (axis + 2) % 3;
  Mat r = {};
  r.m[axis][axis] = 1;
  r.m[i][i] = r.m[j][j] = std::cos(angle);
  r.m[j][i] = std::sin(angle);
  r.m[i][j] = -r.m[j][i];
  return r;
}
Mat from_quaternion(double x, double y, double z, double w) {
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  x /= n, y /= n, z /= n, w /= n;
  return {{{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
           {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
           {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}}};
}
Vec rotation_vector(const Mat &m) {
  const Vec s = {(m.m[2][1] - m.m[1][2]) / 2, (m.m[0][2] - m.m[2][0]) / 2, (m.m[1][0] - m.m[0][1]) / 2};
  const double sine = norm(s), cosine = (m.m[0][0] + m.m[1][1] + m.m[2][2] - 1) / 2;
  if (sine < 1e-12) return s;
  return s * (std::atan2(sine, cosine) / sine);
}

// ---- Motion ----

static double envelope(double t) {
  const double x = std::clamp((t - kStart) / 2.0, 0.0, 1.0);
  return x * x * x * (10 + x * (-15 + 6 * x));  // two continuous derivatives
}

Pose true_pose(double t, bool shake) {
  const double e = envelope(t), w = 2 * M_PI, s = shake ? 1 : 0;
  const auto wave = [&](double hz, double phase) { return std::sin(w * hz * (t - kStart) + phase) - std::sin(phase); };
  const Vec p = {e * (0.70 * wave(0.13, 0.3) + 0.12 * wave(0.41, 1.0)), e * (0.55 * wave(0.17, 1.1) + 0.10 * wave(0.37, 0.2)),
                 1.55 + e * (0.18 * wave(0.21, 0.5) + 0.03 * wave(0.9, 0.0))};
  const double yaw = e * (0.95 * wave(0.11, 0.2) + 0.20 * wave(0.47, 0.9) + s * 0.25 * wave(1.6, 0.4));
  const double pitch = e * (0.35 * wave(0.19, 0.7) + 0.08 * wave(0.61, 0.1) + s * 0.12 * wave(2.1, 0.0));
  const double roll = e * (0.14 * wave(0.23, 0.0));
  // IMU_0 at rest: x to the right, y up, z backwards. Looks along world +x; world is Z up.
  const Mat level = {{{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}}};
  return {rotation(2, yaw) * level * rotation(0, pitch) * rotation(2, roll), p};
}

// ---- Room ----

namespace {

struct Box {
  Vec low, high;
};
// The first is the room, seen from inside
const Box kBoxes[] = {{{-2.6, -2.2, 0}, {3.0, 2.4, 2.6}},      {{1.3, -0.5, 0.0}, {2.0, 0.9, 0.74}},
                      {{2.6, -2.0, 0.0}, {3.0, -0.9, 1.9}},    {{-0.4, 1.9, 0.0}, {1.1, 2.4, 1.1}},
                      {{1.5, 0.1, 0.74}, {1.7, 0.45, 1.05}},   {{-2.6, -0.8, 0.0}, {-1.9, 0.9, 0.5}},
                      {{0.3, -2.2, 0.9}, {1.5, -1.95, 1.25}},  {{2.2, 1.6, 0.0}, {2.6, 2.0, 1.4}}};

struct Texture {
  static constexpr int kSize = 1024;
  static constexpr double kMetres = 2.9;  // repeats after that
  std::vector<std::vector<float>> levels;
  Texture() {
    std::mt19937 random(7);
    std::uniform_real_distribution<float> u(0, 1);
    std::vector<float> t(kSize * kSize, 0.5f);
    // Smooth variation at several scales, then posters, tiles and small marks
    for (int cells : {4, 16, 64, 256}) {
      std::vector<float> grid(size_t(cells) * cells);
      for (float &g : grid) g = u(random) - 0.5f;
      const float amplitude = cells == 256 ? 0.10f : 0.16f;
      for (int y = 0; y < kSize; y++) {
        for (int x = 0; x < kSize; x++) {
          const float gx = float(x) * cells / kSize, gy = float(y) * cells / kSize;
          const int x0 = int(gx), y0 = int(gy), x1 = (x0 + 1) % cells, y1 = (y0 + 1) % cells;
          const float fx = gx - x0, fy = gy - y0;
          t[size_t(y) * kSize + x] += amplitude * ((grid[y0 * cells + x0] * (1 - fx) + grid[y0 * cells + x1] * fx) * (1 - fy) +
                                                  (grid[y1 * cells + x0] * (1 - fx) + grid[y1 * cells + x1] * fx) * fy);
        }
      }
    }
    for (int i = 0; i < 260; i++) {
      const int w = 4 + int(90 * u(random) * u(random)), h = 4 + int(90 * u(random) * u(random));
      const int x0 = int(u(random) * kSize), y0 = int(u(random) * kSize);
      const float value = 0.6f * (u(random) - 0.5f);
      const bool round = u(random) < 0.3f;
      for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
          const float a = 2.f * x / w - 1, b = 2.f * y / h - 1;
          if (round && a * a + b * b > 1) continue;
          float &p = t[size_t((y0 + y) % kSize) * kSize + (x0 + x) % kSize];
          p = 0.4f * p + 0.6f * (0.5f + value);
        }
      }
    }
    levels.push_back(std::move(t));
    for (int size = kSize / 2; size >= 2; size /= 2) {
      const std::vector<float> &from = levels.back();
      std::vector<float> to(size_t(size) * size);
      for (int y = 0; y < size; y++)
        for (int x = 0; x < size; x++)
          to[size_t(y) * size + x] = (from[size_t(2 * y) * 2 * size + 2 * x] + from[size_t(2 * y) * 2 * size + 2 * x + 1] +
                                      from[size_t(2 * y + 1) * 2 * size + 2 * x] +
                                      from[size_t(2 * y + 1) * 2 * size + 2 * x + 1]) / 4;
      levels.push_back(std::move(to));
    }
  }
  float at(int level, double u, double v) const {
    const int size = kSize >> level;
    const double x = u * size - 0.5, y = v * size - 0.5;
    const double x0 = std::floor(x), y0 = std::floor(y);
    const float fx = float(x - x0), fy = float(y - y0);
    const int mask = size - 1, ix = int(x0) & mask, iy = int(y0) & mask, jx = (ix + 1) & mask, jy = (iy + 1) & mask;
    const std::vector<float> &t = levels[level];
    return (t[size_t(iy) * size + ix] * (1 - fx) + t[size_t(iy) * size + jx] * fx) * (1 - fy) +
           (t[size_t(jy) * size + ix] * (1 - fx) + t[size_t(jy) * size + jx] * fx) * fy;
  }
  // footprint: metres on the surface that one pixel covers
  float sample(double a, double b, double footprint) const {
    const double level = std::clamp(std::log2(std::max(1e-9, footprint / kMetres * kSize)), 0.0, double(levels.size() - 1.001));
    const int l = int(level);
    const float f = float(level - l);
    return at(l, a / kMetres, b / kMetres) * (1 - f) + at(l + 1, a / kMetres, b / kMetres) * f;
  }
};

struct Camera {
  double fx, fy, cx, cy, k[4];
  double widest;  // the lens shows nothing beyond this distorted radius
  Mat r;          // camera to IMU_0
  Vec p;
};

// aura_shared.c again, typed in separately from slam_core.cpp
const Camera kCameras[2] = {
    {238.72111511230469, 238.69480895996094, 326.76925659179688 + 238.72111511230469 * 0.0013584927655756474,
     253.16748046875 + 238.69480895996094 * 0.0029332190752029419, {-0.00045283, +0.00796613, -0.00834916, +0.00129955},
     1.4497478, from_quaternion(-0.99989544, -0.01273086, +0.00228055, +0.00646761), {-0.00786451, +0.00292922, -0.00235690}},
    {237.59829711914062, 237.77188110351562, 311.32843017578125 + 237.59829711914062 * (-0.00090400263434275985),
     261.78457641601562 + 237.77188110351562 * 0.0014266053913161159, {+0.01001440, -0.00900410, +0.00138913, -0.00052878},
     1.3952398, from_quaternion(-0.99610518, -0.00671478, -0.08757431, +0.00775432), {+0.12819241, +0.00543593, +0.00866463}}};

struct Ray {
  Vec d;       // unit, camera frame
  float gain;  // 0: outside the lens
};

std::vector<Ray> make_rays(const Camera &c) {
  std::vector<Ray> rays(kW * kH);
  for (int y = 0; y < kH; y++) {
    for (int x = 0; x < kW; x++) {
      const double a = (x - c.cx) / c.fx, b = (y - c.cy) / c.fy, rd = std::hypot(a, b);
      double theta = rd;
      for (int i = 0; i < 20; i++) {
        const double t2 = theta * theta;
        const double f = theta * (1 + t2 * (c.k[0] + t2 * (c.k[1] + t2 * (c.k[2] + t2 * c.k[3])))) - rd;
        const double df = 1 + t2 * (3 * c.k[0] + t2 * (5 * c.k[1] + t2 * (7 * c.k[2] + t2 * 9 * c.k[3])));
        theta -= f / df;
      }
      const double s = rd > 1e-9 ? std::sin(theta) / rd : 1;
      const double edge = std::clamp((c.widest - rd) / 0.03, 0.0, 1.0);
      rays[size_t(y) * kW + x] = {{a * s, b * s, std::cos(theta)}, float(edge * (1 - 0.25 * rd * rd / (1.45 * 1.45)))};
    }
  }
  return rays;
}

void render(const Texture &texture, const Camera &camera, const std::vector<Ray> &rays, const Pose &pose, uint32_t seed,
            uint8_t *out) {
  const Mat r = pose.r * camera.r;
  const Vec o = pose.p + pose.r * camera.p;
  const double origin[3] = {o.x, o.y, o.z};
  std::mt19937 random(seed);
  std::normal_distribution<float> noise(0, 2.0f);
  for (size_t i = 0; i < rays.size(); i++) {
    float value = 6;
    if (rays[i].gain > 0) {
      const Vec v = r * rays[i].d;
      const double d[3] = {v.x, v.y, v.z};
      double best = 1e9;
      int best_box = 0, best_axis = 0;
      bool best_high = false;
      for (int b = 0; b < int(std::size(kBoxes)); b++) {
        const double low[3] = {kBoxes[b].low.x, kBoxes[b].low.y, kBoxes[b].low.z};
        const double high[3] = {kBoxes[b].high.x, kBoxes[b].high.y, kBoxes[b].high.z};
        double enter = -1e9, leave = 1e9;
        int enter_axis = 0, leave_axis = 0;
        for (int a = 0; a < 3; a++) {
          const double inv = 1 / (std::abs(d[a]) < 1e-12 ? 1e-12 : d[a]);
          double t0 = (low[a] - origin[a]) * inv, t1 = (high[a] - origin[a]) * inv;
          if (t0 > t1) std::swap(t0, t1);
          if (t0 > enter) enter = t0, enter_axis = a;
          if (t1 < leave) leave = t1, leave_axis = a;
        }
        const double t = b == 0 ? leave : enter;
        const int axis = b == 0 ? leave_axis : enter_axis;
        if ((b != 0 && (enter > leave || enter < 0.02)) || t >= best) continue;
        best = t, best_box = b, best_axis = axis, best_high = (d[axis] > 0) == (b == 0);
      }
      const double hit[3] = {origin[0] + best * d[0], origin[1] + best * d[1], origin[2] + best * d[2]};
      const int a = (best_axis + 1) % 3, b = (best_axis + 2) % 3;
      const int face = best_box * 6 + best_axis * 2 + best_high;
      const double footprint = best / 238 / std::max(0.05, std::abs(d[best_axis]));
      const float t = texture.sample(hit[a] + 0.377 * face, hit[b] + 0.619 * face, footprint);
      const float shade = 0.75f + 0.05f * float(face % 6);
      value += 210 * t * shade * rays[i].gain;
    }
    out[i] = uint8_t(std::clamp(value + noise(random), 0.f, 255.f));
  }
}

}  // namespace

Sequence make_sequence(const std::string &directory, double seconds, bool shake) {
  Sequence s;
  std::mt19937 random(42);
  std::normal_distribution<double> gauss;
  // Bench noise floor of the sensor: half of what the driver tells Basalt. What the factory correction leaves as bias.
  const double rate = 500, accel_sigma = 0.00122 * std::sqrt(rate), gyro_sigma = 0.000095 * std::sqrt(rate);
  Vec gyro_bias = {0.0021, -0.0030, 0.0014}, accel_bias = {0.035, -0.020, 0.045};
  const auto draw = [&](double sigma) { return Vec{sigma * gauss(random), sigma * gauss(random), sigma * gauss(random)}; };
  for (int i = 0; i < int((seconds + 0.2) * rate); i++) {
    const double t = i / rate - 0.05, h = 1e-4;
    const Pose a = true_pose(t - h, shake), m = true_pose(t, shake), b = true_pose(t + h, shake);
    const Vec moving = (a.p + b.p - m.p * 2) * (1 / (h * h));
    const Vec gravity = transpose(m.r) * Vec{0, 0, 9.81};
    gyro_bias = gyro_bias + draw(0.0000165 / std::sqrt(rate));
    accel_bias = accel_bias + draw(0.0003 / std::sqrt(rate));
    s.imu.push_back({Sequence::kEpoch + int64_t(std::llround(t * 1e9)),
                     rotation_vector(transpose(a.r) * b.r) * (1 / (2 * h)) + gyro_bias + draw(gyro_sigma),
                     transpose(m.r) * moving + gravity + accel_bias + draw(accel_sigma), gravity});
  }
  for (int k = 0; k < int(seconds * 30); k++) s.frame_ns.push_back(Sequence::kEpoch + int64_t(k * 1e9 / 30) + 700'000);

  s.pixels = directory + (shake ? "/shake-" : "/room-") + std::to_string(int(seconds)) + "s.raw";
  const long long size = (long long)s.frame_ns.size() * 2 * kW * kH;
  if (FILE *f = fopen(s.pixels.c_str(), "rb")) {
    fseeko(f, 0, SEEK_END);
    const bool complete = ftello(f) == size;
    fclose(f);
    if (complete) return s;
  }
  fprintf(stderr, "rendering %zu stereo frames to %s\n", s.frame_ns.size(), s.pixels.c_str());
  FILE *f = fopen(s.pixels.c_str(), "wb");
  if (!f) perror(s.pixels.c_str()), exit(2);
  const Texture texture;
  const std::vector<Ray> rays[2] = {make_rays(kCameras[0]), make_rays(kCameras[1])};
  constexpr int kBatch = 32, kThreads = 5;
  std::vector<uint8_t> pixels(size_t(kBatch) * 2 * kW * kH);
  for (size_t first = 0; first < s.frame_ns.size(); first += kBatch) {
    const size_t count = std::min<size_t>(kBatch, s.frame_ns.size() - first);
    std::atomic<size_t> next{0};
    std::vector<std::thread> threads;
    for (int n = 0; n < kThreads; n++)
      threads.emplace_back([&] {
        for (size_t i; (i = next++) < count * 2;) {
          const size_t frame = first + i / 2;
          const int c = int(i % 2);
          render(texture, kCameras[c], rays[c], true_pose(Sequence::seconds(s.frame_ns[frame]), shake), uint32_t(frame * 2 + c + 1),
                 &pixels[i * kW * kH]);
        }
      });
    for (std::thread &t : threads) t.join();
    if (fwrite(pixels.data(), size_t(2) * kW * kH, count, f) != count) perror("write"), exit(2);
  }
  fclose(f);
  return s;
}
