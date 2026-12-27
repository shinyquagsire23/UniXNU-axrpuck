// Basalt's tracker (frame-to-frame optical flow + square-root visual-inertial odometry) behind slam_core.h.
//
//   slam_imu, slam_frame -> [slam-flow: tracks points] -> [slam-solver: estimates the state] -> [slam-out: keeps the newest]
//
// slam-flow and slam-solver do the computing, each on its own frame. With more than two threads oneTBB adds "slam-worker"s, which
// shorten the wait for a result. When Basalt fails or drifts away, or after a gap
// in the frames, it starts over at the last good place and heading.
#include "slam_internal.h"

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <tbb/global_control.h>
#include <tbb/task_scheduler_observer.h>

#include <Eigen/Dense>

#include <basalt/calibration/calibration.hpp>
#include <basalt/optical_flow/frame_to_frame_optical_flow.h>
#include <basalt/utils/vio_config.h>
#include <basalt/vi_estimator/sqrt_keypoint_vio.h>

namespace {

using State = basalt::PoseVelBiasState<double>;
using Flow = basalt::FrameToFrameOpticalFlow<float, basalt::Pattern51>;
using Solver = basalt::SqrtKeypointVioEstimator<float>;
using Image = basalt::ManagedImage<uint16_t>;
using Imu = basalt::ImuData<double>;

constexpr int kWidth = 640, kHeight = 512;
constexpr int64_t kLongestGapNs = 1'500'000'000;   // between frames; the motion sensor alone drifts too far over more
constexpr int64_t kLongestImuGapNs = 100'000'000;  // between IMU samples; over more the movement in between is unknown
constexpr double kFastest = 12, kGyroBias = 1, kAccelBias = 5;  // m/s, rad/s, m/s^2: no head does this, the estimate is wrong

// In a dim room the cameras turn their gain up: the brightness stays, with 5 grey levels of noise on it (measured on the puck). The corners
// found in that are mostly noise: tracking them takes twice as long and lets a headset that lies still drift by decimetres. So a noisy picture
// is smoothed first (binomial, 5x5, in 16 bits). A clean one stays as it is.
class NoisyPictures {
 public:
  explicit NoisyPictures(double from) : from_(float(from)) {}

  struct Light {
    float mean, contrast, noise;
  };
  Light light = {};
  bool smooths() const { return on_; }

  void take(const uint8_t *from, uint16_t *to) {
    light = measure(from);
    on_ = from_ > 0 && light.noise >= (on_ ? from_ * 0.8f : from_);
    if (!on_) {
      for (int i = 0; i < kWidth * kHeight; i++) to[i] = uint16_t(from[i] << 8);
      return;
    }
    // 1 4 6 4 1 both ways: rows first, into a ring of five. The weights add up to 256, which gives the 16 bits.
    uint16_t rows[5][kWidth];
    const auto across = [&](int y) {
      const uint8_t *in = from + std::clamp(y, 0, kHeight - 1) * kWidth;
      uint16_t *out = rows[(y + 5) % 5];
      for (int x = 2; x < kWidth - 2; x++) out[x] = uint16_t(in[x - 2] + in[x + 2] + 4 * (in[x - 1] + in[x + 1]) + 6 * in[x]);
      out[0] = uint16_t(in[0] * 16), out[1] = uint16_t(in[1] * 16);
      out[kWidth - 2] = uint16_t(in[kWidth - 2] * 16), out[kWidth - 1] = uint16_t(in[kWidth - 1] * 16);
    };
    for (int y = -2; y < 2; y++) across(y);
    for (int y = 0; y < kHeight; y++, to += kWidth) {
      across(y + 2);
      const uint16_t *a = rows[(y + 3) % 5], *b = rows[(y + 4) % 5], *c = rows[y % 5], *d = rows[(y + 1) % 5], *e = rows[(y + 2) % 5];
      for (int x = 0; x < kWidth; x++) to[x] = uint16_t(a[x] + e[x] + 4 * (b[x] + d[x]) + 6 * c[x]);
    }
  }

 private:
  // Of every fourth pixel in the middle, where the lens covers the sensor. Noise: from how far a pixel is off the line between its neighbours
  static Light measure(const uint8_t *from) {
    uint64_t sum = 0, squares = 0, bends = 0, count = 0;
    for (int y = 64; y < kHeight - 64; y += 4)
      for (int x = 96; x < kWidth - 96; x += 4) {
        const uint32_t v = from[y * kWidth + x];
        sum += v, squares += v * v, count++;
        bends += uint32_t(std::abs(int(from[y * kWidth + x - 1]) + from[y * kWidth + x + 1] - 2 * int(v)));
      }
    const float mean = float(sum) / float(count);
    return {mean, std::sqrt(std::max(0.f, float(squares) / float(count) - mean * mean)), float(bends) / float(count) * 0.51f};
  }
  const float from_;
  bool on_ = false;
};

// SLAM_PRIORITY: a fixed priority for the threads that compute. At a daemon's usual one whatever draws goes first, and a result was up
// to 4 s old while programs started (puck, v274).
void name_thread(const char *name) {
  pthread_setname_np(name);
  const char *wanted = getenv("SLAM_PRIORITY");
  sched_param param = {};
  param.sched_priority = wanted ? atoi(wanted) : 0;
  if (param.sched_priority <= 0) return;
  if (const int error = pthread_setschedparam(pthread_self(), SCHED_RR, &param))
    fprintf(stderr, "slam: %s stays at its priority: %s\n", name, strerror(error));
}

struct NameWorkers : tbb::task_scheduler_observer {
  NameWorkers() { observe(true); }
  ~NameWorkers() override { observe(false); }
  void on_scheduler_entry(bool worker) override {
    if (worker) name_thread("slam-worker");
  }
};

basalt::Calibration<double> make_calibration(const SlamOptions &o) {
  basalt::Calibration<double> c;
  for (const SlamCamera &cam : o.cameras) {
    const Eigen::Quaterniond q(cam.q_imu_cam[3], cam.q_imu_cam[0], cam.q_imu_cam[1], cam.q_imu_cam[2]);
    c.T_i_c.emplace_back(q.normalized(), Eigen::Vector3d(cam.p_imu_cam));
    basalt::KannalaBrandtCamera4<double>::VecN p;
    p << cam.fx, cam.fy, cam.cx, cam.cy, cam.kb4[0], cam.kb4[1], cam.kb4[2], cam.kb4[3];
    basalt::GenericCamera<double> model;
    model.variant = basalt::KannalaBrandtCamera4<double>(p);
    c.intrinsics.push_back(model);
    c.resolution.emplace_back(kWidth, kHeight);
  }
  // The IMU samples arrive corrected
  c.calib_accel_bias.getParam().setZero();
  c.calib_gyro_bias.getParam().setZero();
  c.imu_update_rate = o.imu_hz;
  c.accel_noise_std.setConstant(o.accel_noise);
  c.accel_bias_std.setConstant(o.accel_bias_walk);
  c.gyro_noise_std.setConstant(o.gyro_noise);
  c.gyro_bias_std.setConstant(o.gyro_bias_walk);
  return c;
}

basalt::VioConfig make_config(const SlamOptions &o) {
  basalt::VioConfig c;
  // As the Basalt fork sets them for this headset (vit_tracker.cpp), except where slam_default_options says otherwise
  c.optical_flow_image_safe_radius = 315;
  c.optical_flow_epipolar_error = 0.008;
  c.optical_flow_matching_default_depth = 1;
  c.vio_marg_lost_landmarks = true;
  c.optical_flow_detection_grid_size = o.grid;
  c.optical_flow_levels = o.levels;
  c.optical_flow_max_iterations = o.flow_iterations;
  c.optical_flow_min_step = float(o.flow_min_step);
  c.vio_max_iterations = o.solver_iterations;
  c.vio_max_kfs = o.keyframes;
  c.vio_max_states = o.states;
  c.vio_init_bg_weight = 1 / (o.first_gyro_bias * o.first_gyro_bias);
  c.vio_init_ba_weight = 1 / (o.first_accel_bias * o.first_accel_bias);
  return c;
}

// Up in the IMU frame, for a start in the middle of a movement: turned along with the gyroscope and pulled towards what the
// accelerometer says, slowly, so that movement averages out.
class UpFilter {
 public:
  void add(int64_t ns, const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel) {
    if (accel.norm() < 1e-3) return;
    if (count_ && ns - last_ns_ <= kLongestImuGapNs) {
      const double dt = double(ns - last_ns_) * 1e-9, angle = gyro.norm() * dt;
      if (angle > 0) up_ = Eigen::AngleAxisd(-angle, gyro.normalized()) * up_;
      up_ += (accel.normalized() - up_) * std::max(dt / kSeconds, 1.0 / (count_ + 1));
    } else {
      up_ = accel.normalized();
      count_ = 0;
    }
    count_++;
    last_ns_ = ns;
    recent_[next_++ % kRecent] = {ns, up_};
  }
  // As it was at the time of a frame, which arrives after later samples
  Eigen::Vector3d at(int64_t ns) const {
    const Recent *best = nullptr;
    for (const Recent &r : recent_)
      if (r.ns && (!best || std::abs(r.ns - ns) < std::abs(best->ns - ns))) best = &r;
    return best ? best->up : Eigen::Vector3d::Zero();
  }

 private:
  static constexpr double kSeconds = 4;
  static constexpr int kRecent = 128;
  struct Recent {
    int64_t ns = 0;
    Eigen::Vector3d up = Eigen::Vector3d::Zero();
  };
  Recent recent_[kRecent];
  unsigned next_ = 0;
  Eigen::Vector3d up_ = Eigen::Vector3d::Zero();
  int64_t last_ns_ = 0;
  int count_ = 0;
};

struct Slam {
  const basalt::Calibration<double> calibration;
  const basalt::VioConfig config;
  tbb::global_control parallelism;

  // Named by the threads that use them; destroyed after those have ended
  std::unique_ptr<NameWorkers> flow_workers, solver_workers;
  tbb::concurrent_bounded_queue<State::Ptr> states;
  std::unique_ptr<Flow> flow;
  std::unique_ptr<Solver> solver;
  std::thread flow_thread, out_thread;
  bool solver_started = false;
  std::atomic<bool> closing{false}, flow_done{false}, out_done{false};

  // slam_imu's thread
  int64_t last_imu_ns = INT64_MIN;
  std::atomic<int64_t> first_imu_ns{INT64_MAX};

  // slam_frame's thread
  int64_t last_frame_ns = INT64_MIN;
  std::vector<Image::Ptr> images;
  NoisyPictures noisy[2];
  std::atomic<bool> reset_wanted{false};

  std::mutex lock;  // of the next seven
  UpFilter up;
  bool have_pose = false;
  struct slam_pose newest = {};
  NoisyPictures::Light seen = {};
  bool seen_smooth = false;
  uint32_t dropped = 0;
  unsigned resets = 0;

  // slam-out's: Basalt's world after a reset to the world we report
  Eigen::Quaterniond fix_rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d fix_position = Eigen::Vector3d::Zero();
  bool stitch = false, wait_for_reset = false;

  explicit Slam(const SlamOptions &o)
      : calibration(make_calibration(o)),
        config(make_config(o)),
        parallelism(tbb::global_control::max_allowed_parallelism, size_t(std::max(1, o.threads - 1))),
        noisy{NoisyPictures(o.noisy), NoisyPictures(o.noisy)} {
    flow = std::make_unique<Flow>(config, calibration);
    solver = std::make_unique<Solver>(basalt::constants::g, calibration, config);
    // Short queues: a frame that cannot be used soon is better dropped before any work goes into it. The IMU queues hold what
    // arrives while the cameras are away.
    flow->input_img_queue.set_capacity(1);
    solver->vision_data_queue.set_capacity(1);
    flow->input_imu_queue.set_capacity(4096);
    solver->imu_data_queue.set_capacity(4096);
    flow->show_gui = false;
    flow->output_queue = &solver->vision_data_queue;
    solver->out_state_queue = &states;
    solver->opt_flow_depth_guess_queue = &flow->input_depth_queue;
    solver->opt_flow_state_queue = &flow->input_state_queue;
    solver->opt_flow_lm_bundle_queue = &flow->input_lm_bundle_queue;
    solver->on_thread_start = [this] {
      name_thread("slam-solver");
      solver_workers = std::make_unique<NameWorkers>();
    };
    try {
      solver->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
      solver_started = true;
      flow_thread = std::thread([this] { run_flow(); });
      out_thread = std::thread([this] { run_out(); });
    } catch (...) {
      close();
      throw;
    }
  }

  ~Slam() { close(); }

  void close() {
    closing = true;
    // Each thread ends when a queue it waits for is aborted; a thread between two waits is caught the next time round
    while ((flow_thread.joinable() && !flow_done) || (out_thread.joinable() && !out_done) ||
           (solver_started && !solver->finished)) {
      flow->input_img_queue.abort();
      flow->input_imu_queue.abort();
      solver->vision_data_queue.abort();
      solver->imu_data_queue.abort();
      if (!solver_started || solver->finished) states.abort();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (flow_thread.joinable()) flow_thread.join();
    solver->maybe_join();
    if (out_thread.joinable()) out_thread.join();
  }

  void run_flow() {
    name_thread("slam-flow");
    while (!closing) {
      try {
        if (!flow_workers) flow_workers = std::make_unique<NameWorkers>();
        flow->processingLoop();  // returns when a queue is aborted
      } catch (const std::exception &e) {
        fprintf(stderr, "slam: optical flow failed: %s\n", e.what());
        reset_wanted = true;
      }
    }
    flow_done = true;
  }

  void run_out() {
    name_thread("slam-out");
    while (true) {
      State::Ptr state;
      try {
        states.pop(state);
        if (!state) break;  // the solver has ended
        take(*state);
      } catch (const tbb::user_abort &) {
        break;
      } catch (const std::exception &e) {
        fprintf(stderr, "slam: %s\n", e.what());
      }
    }
    out_done = true;
  }

  void take(const State &state) {
    basalt::OpticalFlowInput &input = *state.input_images;
    // Keyframes hold on to their input, but nobody looks at the pictures again
    for (auto &data : input.img_data) data.img.reset();

    const Eigen::Vector3d p = state.T_w_i.translation();
    const Eigen::Quaterniond q = state.T_w_i.unit_quaternion();
    const bool good = !input.state_failed && p.allFinite() && q.coeffs().allFinite() && state.vel_w_i.allFinite() &&
                      state.vel_w_i.norm() < kFastest && state.bias_gyro.norm() < kGyroBias &&
                      state.bias_accel.norm() < kAccelBias;
    if (input.state_reset) {
      // Counts resets that Basalt decided on and ours alike
      std::lock_guard<std::mutex> hold(lock);
      resets++;
      stitch = have_pose;
      wait_for_reset = false;
    }
    if (!good) {
      // The next state must come from a new start: until then the newest good one stays. After a failure of its own Basalt
      // starts over by itself.
      if (!input.state_failed && !wait_for_reset) reset_wanted = true;
      wait_for_reset = true;
    }
    if (wait_for_reset) return;

    std::lock_guard<std::mutex> hold(lock);
    if (stitch) {
      // Same place and heading as before; up and down come from gravity
      const Eigen::Map<const Eigen::Quaterniond> old(newest.orientation);
      const Eigen::Quaterniond turn = old * q.conjugate();
      const double yaw = 2 * std::atan2(turn.z(), turn.w());
      fix_rotation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
      fix_position = Eigen::Map<const Eigen::Vector3d>(newest.position) - fix_rotation * p;
      stitch = false;
    }
    newest.ns = state.t_ns;
    Eigen::Map<Eigen::Vector3d>(newest.position) = fix_rotation * p + fix_position;
    Eigen::Map<Eigen::Quaterniond>(newest.orientation) = (fix_rotation * q).normalized();
    Eigen::Map<Eigen::Vector3d>(newest.velocity) = fix_rotation * state.vel_w_i;
    Eigen::Map<Eigen::Vector3d>(newest.gyro_bias) = state.bias_gyro;
    Eigen::Map<Eigen::Vector3d>(newest.accel_bias) = state.bias_accel;
    newest.frames++;
    const float ms = frame_ms(input.stats.timings);
    if (ms > 0) newest.ms_per_frame += (ms - newest.ms_per_frame) * (newest.frames <= 2 ? 1.f : 0.1f);
    have_pose = true;
  }

  // Basalt's time stamps for one frame: 0 flow received the frame, 1 has the IMU samples up to it, ..., 9 points ready;
  // 10 solver received them, ..., 18 state ready
  static float frame_ms(const std::vector<int64_t> &t) {
    return t.size() == 19 ? float(t[9] - t[1] + t[18] - t[10]) * 1e-6f : 0;
  }

  void imu(int64_t ns, const double gyro[3], const double accel[3]) {
    for (int i = 0; i < 3; i++)
      if (!std::isfinite(gyro[i]) || !std::isfinite(accel[i])) return;
    if (ns <= last_imu_ns) return;
    if (last_imu_ns == INT64_MIN) first_imu_ns = ns;
    else if (ns - last_imu_ns > kLongestImuGapNs) reset_wanted = true;
    last_imu_ns = ns;
    auto sample = std::make_shared<Imu>();
    sample->t_ns = ns;
    sample->gyro = Eigen::Vector3d(gyro);
    sample->accel = Eigen::Vector3d(accel);
    {
      std::lock_guard<std::mutex> hold(lock);
      up.add(ns, sample->gyro - Eigen::Map<const Eigen::Vector3d>(newest.gyro_bias), sample->accel);
    }
    // Both only read it
    push_newest(solver->imu_data_queue, sample);
    push_newest(flow->input_imu_queue, sample);
  }

  static void push_newest(tbb::concurrent_bounded_queue<Imu::Ptr> &queue, const Imu::Ptr &sample) {
    Imu::Ptr oldest;
    while (!queue.try_push(sample)) queue.try_pop(oldest);
  }

  Image::Ptr free_image() {
    for (Image::Ptr &image : images) {
      if (image.use_count() == 1) {
        std::atomic_thread_fence(std::memory_order_acquire);
        return image;
      }
    }
    images.push_back(std::make_shared<Image>(kWidth, kHeight));
    return images.back();
  }

  void frame(int64_t ns, const uint8_t *left, const uint8_t *right) {
    if (ns <= last_frame_ns || ns < first_imu_ns || flow->input_img_queue.size() >= 1) {
      std::lock_guard<std::mutex> hold(lock);
      dropped++;
      return;
    }
    auto input = std::make_shared<basalt::OpticalFlowInput>(2);
    input->t_ns = ns;
    input->show_uimat = basalt::vis::UIMAT::NONE;
    input->stats.enabled_exts.has_pose_timing = true;
    input->stats.timings.reserve(19);
    const uint8_t *pixels[2] = {left, right};
    for (int c = 0; c < 2; c++) {
      Image::Ptr image = free_image();
      uint16_t *to = image->ptr;
      const uint8_t *from = pixels[c];
      noisy[c].take(from, to);
      input->img_data[c].img = image;
    }
    const bool gap = last_frame_ns != INT64_MIN && ns - last_frame_ns > kLongestGapNs;
    input->reset_before = reset_wanted.exchange(false) || gap;
    last_frame_ns = ns;
    {
      std::lock_guard<std::mutex> hold(lock);
      input->up = up.at(ns);
      seen = noisy[0].light, seen_smooth = noisy[0].smooths();
    }
    if (!flow->input_img_queue.try_push(input)) {
      if (input->reset_before) reset_wanted = true;
      std::lock_guard<std::mutex> hold(lock);
      dropped++;
    }
  }
};

}  // namespace

void *slam_open_with(const SlamOptions &options, char *error, size_t capacity) {
  const char *what = "unknown exception";
  std::string text;
  try {
    return new Slam(options);
  } catch (const std::exception &e) {
    text = e.what();
    what = text.c_str();
  } catch (...) {
  }
  if (error && capacity) snprintf(error, capacity, "%s", what);
  return nullptr;
}

void slam_force_reset(void *slam) { static_cast<Slam *>(slam)->reset_wanted = true; }

unsigned slam_resets(void *slam) {
  Slam *s = static_cast<Slam *>(slam);
  std::lock_guard<std::mutex> hold(s->lock);
  return s->resets;
}

void *slam_open(const AxrpuckCalibration *glasses, char *error, size_t capacity) {
  SlamOptions options = slam_default_options(glasses);
  if (const char *threads = getenv("SLAM_THREADS")) {
    const long n = strtol(threads, nullptr, 10);
    if (n >= 1 && n <= 16) options.threads = int(n);
  }
  return slam_open_with(options, error, capacity);
}

// Out of memory is the one exception these can meet: the sample or frame is lost
void slam_imu(void *slam, int64_t ns, const double gyro[3], const double accel[3]) {
  try {
    static_cast<Slam *>(slam)->imu(ns, gyro, accel);
  } catch (...) {
  }
}

void slam_frame(void *slam, int64_t ns, const uint8_t *left, const uint8_t *right) {
  try {
    static_cast<Slam *>(slam)->frame(ns, left, right);
  } catch (...) {
  }
}

int slam_pose(void *slam, struct slam_pose *out) {
  Slam *s = static_cast<Slam *>(slam);
  std::lock_guard<std::mutex> hold(s->lock);
  *out = s->newest;
  out->dropped = s->dropped;
  out->mean = s->seen.mean, out->contrast = s->seen.contrast, out->noise = s->seen.noise, out->smoothed = s->seen_smooth;
  return s->have_pose;
}

void slam_close(void *slam) { delete static_cast<Slam *>(slam); }
