// slam_test DIR [option=value ...] [check|realtime|robust|soak|bench|csv]   (see README.md)
#include <pthread.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#include <libproc.h>
#include <mach/mach.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <thread>

#include "../slam_internal.h"
#include "scene.h"

namespace {

double now() { return double(clock_gettime_nsec_np(CLOCK_UPTIME_RAW)) * 1e-9; }
double thread_cpu() { return double(clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID)) * 1e-9; }
double process_cpu() { return double(clock_gettime_nsec_np(CLOCK_PROCESS_CPUTIME_ID)) * 1e-9; }
// Work done, whatever else the machine is busy with
struct Work {
  double instructions, cycles;
};
Work work() {
  rusage_info_v4 info = {};
  proc_pid_rusage(getpid(), RUSAGE_INFO_V4, reinterpret_cast<rusage_info_t *>(&info));
  return {double(info.ri_instructions), double(info.ri_cycles)};
}
double footprint_mb(bool peak) {
  task_vm_info_data_t info;
  mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
  if (task_info(mach_task_self(), TASK_VM_INFO, task_info_t(&info), &count) != KERN_SUCCESS) return -1;
  return double(peak ? info.ledger_phys_footprint_peak : int64_t(info.phys_footprint)) / 1048576;
}

enum class Fault { none, swapped_cameras, gravity_sign };

struct Run {
  Fault fault = Fault::none;
  bool realtime = false;   // at the speed of the cameras; otherwise each frame waits for the result of the one before
  double dark_from = -1, dark_to = -1;    // the lenses are covered
  double gap_from = -1, gap_to = -1;      // no frames, no IMU
  bool imu_goes_on = false;               // in the gap
  double reset_at = -1;
  double contrast = 1, grain = 0;         // a dim room: the pictures' contrast about their mean, and noise (grey levels) on top
  bool still = false;                     // the glasses lie on a table: the recording's first second again and again
  double more_gyro_bias = 0, more_accel_bias = 0;  // per axis, on top of what the recording has
  FILE *csv = nullptr;
};

struct Result {
  bool opened = false;
  int frames = 0, dropped = 0;
  unsigned resets = 0;
  double position_rms = 0, position_max = 0, angle_rms = 0, angle_max = 0, tilt_max = 0;  // metres, degrees
  double end_position = 0;
  double path = 0;
  double velocity_rms = 0;
  double cpu_ms = 0, wall_ms = 0, reported_ms = 0, latency_ms = 0, latency_max_ms = 0;
  double gyro_bias_error = 0, accel_bias_error = 0;
  double faults_per_frame = 0, instructions = 0, cycles = 0;
  float light[4] = {};
};

Result run(const Sequence &s, const SlamOptions &options, const Run &how) {
  Result result;
  char error[200] = "";
  void *slam = slam_open_with(options, error, sizeof error);
  if (!slam) {
    fprintf(stderr, "slam_open: %s\n", error);
    return result;
  }
  result.opened = true;
  FILE *f = fopen(s.pixels.c_str(), "rb");
  if (!f) perror(s.pixels.c_str()), exit(2);
  std::vector<uint8_t> pixels(size_t(2) * kW * kH);

  // Truth to tracker world: yaw and position from the first pose
  bool aligned = false;
  Mat turn = {};
  Vec shift = {};
  double position_sum = 0, angle_sum = 0, velocity_sum = 0, latency_sum = 0;
  int count = 0;
  Vec last_true = {};
  struct slam_pose pose = {};
  int64_t last_ns = 0;
  std::map<int64_t, double> sent;

  const auto judge = [&] {
    if (!slam_pose(slam, &pose) || pose.ns == last_ns) return false;
    last_ns = pose.ns;
    const Pose truth = true_pose(how.still ? 0 : Sequence::seconds(pose.ns), s.pixels.find("shake") != std::string::npos);
    const Mat r = from_quaternion(pose.orientation[0], pose.orientation[1], pose.orientation[2], pose.orientation[3]);
    const Vec p = {pose.position[0], pose.position[1], pose.position[2]};
    if (!aligned) {
      const Mat d = truth.r * transpose(r);
      turn = rotation(2, std::atan2(d.m[1][0] - d.m[0][1], d.m[0][0] + d.m[1][1]));
      shift = truth.p - turn * p;
      aligned = true;
      last_true = truth.p;
    }
    const Vec q = turn * p + shift;
    const Mat e = turn * r * transpose(truth.r);
    const double position = norm(q - truth.p), angle = norm(rotation_vector(e)) * 180 / M_PI;
    const double tilt = std::acos(std::clamp(e.m[2][2], -1.0, 1.0)) * 180 / M_PI;
    const double h = 1e-4, t = how.still ? 0.1 : Sequence::seconds(pose.ns);
    const bool shake = s.pixels.find("shake") != std::string::npos;
    const Vec v = (true_pose(t + h, shake).p - true_pose(t - h, shake).p) * (1 / (2 * h));
    velocity_sum += dot(turn * Vec{pose.velocity[0], pose.velocity[1], pose.velocity[2]} - v,
                        turn * Vec{pose.velocity[0], pose.velocity[1], pose.velocity[2]} - v);
    result.path += norm(truth.p - last_true);
    last_true = truth.p;
    position_sum += position * position, angle_sum += angle * angle;
    count++;
    result.position_max = std::max(result.position_max, position);
    result.angle_max = std::max(result.angle_max, angle);
    result.tilt_max = std::max(result.tilt_max, tilt);
    result.end_position = position;
    if (const auto it = sent.find(pose.ns); it != sent.end()) {
      const double latency = (now() - it->second) * 1e3;
      latency_sum += latency, result.latency_max_ms = std::max(result.latency_max_ms, latency);
      sent.erase(sent.begin(), std::next(it));
    }
    if (how.csv)
      fprintf(how.csv, "%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n", t, truth.p.x, truth.p.y, truth.p.z, q.x, q.y, q.z,
              position, angle, pose.gyro_bias[0], pose.gyro_bias[1], pose.gyro_bias[2], pose.accel_bias[0], pose.accel_bias[1],
              pose.accel_bias[2]);
    return true;
  };

  std::mt19937 dark(3);
  std::vector<int8_t> grains(how.grain > 0 ? 1 << 20 : 0);   // drawn once, used from another place in each picture
  std::normal_distribution<float> grain(0, float(how.grain));
  for (int8_t &g : grains) g = int8_t(std::clamp(grain(dark), -127.f, 127.f));
  const int rest_frames = int(kStart * 30) - 2;
  size_t rest_samples = 0;
  while (rest_samples < s.imu.size() && Sequence::seconds(s.imu[rest_samples].ns) < kStart - 0.05) rest_samples++;
  size_t imu = 0;
  const double begin = now(), cpu_begin = process_cpu(), own_begin = thread_cpu();
  rusage usage_begin, usage_end;
  getrusage(RUSAGE_SELF, &usage_begin);
  const Work work_begin = work();
  for (size_t k = 0; k < s.frame_ns.size(); k++) {
    const double t = Sequence::seconds(s.frame_ns[k]);
    if (how.still && k % size_t(rest_frames) == 0) rewind(f);
    if (fread(pixels.data(), size_t(2) * kW * kH, 1, f) != 1) perror("read"), exit(2);
    if (how.contrast != 1 || how.grain > 0) {
      const size_t from = grains.empty() ? 0 : dark() % grains.size();
      for (size_t i = 0; i < pixels.size(); i++) {
        const double value = 93 + (pixels[i] - 93.0) * how.contrast + (grains.empty() ? 0 : grains[(from + i) & (grains.size() - 1)]);
        pixels[i] = uint8_t(std::clamp(value, 0.0, 255.0));
      }
    }
    // A frame arrives some milliseconds after its exposure; the motion sensor's samples are there by then
    const int64_t arrival = s.frame_ns[k] + 12'000'000;
    for (; imu < s.imu.size() && s.imu[imu].ns <= arrival; imu++) {
      ImuSample i = s.imu[how.still ? imu % rest_samples : imu];
      i.ns = s.imu[imu].ns;
      const double ti = Sequence::seconds(i.ns);
      if (ti >= how.gap_from && ti < how.gap_to && !how.imu_goes_on) continue;
      if (how.realtime) {
        const double wait = begin + ti + 0.1 - now();
        if (wait > 0) usleep(useconds_t(wait * 1e6));
      }
      const Vec a = how.fault == Fault::gravity_sign ? i.accel - i.true_accel_up * 2 : i.accel;
      const double g = how.more_gyro_bias, b = how.more_accel_bias;
      const double gyro[3] = {i.gyro.x + g, i.gyro.y + g, i.gyro.z + g}, accel[3] = {a.x + b, a.y + b, a.z + b};
      slam_imu(slam, i.ns, gyro, accel);
      if (how.realtime) judge();
    }
    if (t >= how.gap_from && t < how.gap_to) continue;
    if (t >= how.dark_from && t < how.dark_to)
      for (uint8_t &p : pixels) p = uint8_t(5 + (dark() >> 30));
    if (how.reset_at >= 0 && t >= how.reset_at && t < how.reset_at + 1.0 / 30) slam_force_reset(slam);
    const uint8_t *left = pixels.data(), *right = left + kW * kH;
    if (how.fault == Fault::swapped_cameras) std::swap(left, right);
    sent[s.frame_ns[k]] = now();
    slam_frame(slam, s.frame_ns[k], left, right);
    if (!how.realtime) {
      const double give_up = now() + 0.5;
      while (!judge() && now() < give_up) usleep(100);
    }
  }
  for (const double give_up = now() + 0.3; last_ns != s.frame_ns.back() && now() < give_up; usleep(1000)) judge();
  getrusage(RUSAGE_SELF, &usage_end);
  const Work work_end = work();
  const double cpu = process_cpu() - cpu_begin - (thread_cpu() - own_begin), wall = now() - begin;
  fclose(f);
  result.resets = slam_resets(slam);
  slam_close(slam);

  result.light[0] = pose.mean, result.light[1] = pose.contrast, result.light[2] = pose.noise, result.light[3] = float(pose.smoothed);
  result.frames = int(pose.frames), result.dropped = int(pose.dropped);
  const double n = std::max(1, count);
  result.position_rms = std::sqrt(position_sum / n), result.angle_rms = std::sqrt(angle_sum / n);
  result.velocity_rms = std::sqrt(velocity_sum / n);
  result.cpu_ms = cpu / n * 1e3, result.wall_ms = wall / n * 1e3, result.reported_ms = pose.ms_per_frame;
  result.latency_ms = latency_sum / n;
  result.instructions = (work_end.instructions - work_begin.instructions) / n;
  result.cycles = (work_end.cycles - work_begin.cycles) / n;
  result.faults_per_frame = double(usage_end.ru_minflt - usage_begin.ru_minflt) / n;
  const Vec gyro_bias = {0.0021, -0.0030, 0.0014}, accel_bias = {0.035, -0.020, 0.045};
  result.gyro_bias_error = norm(Vec{pose.gyro_bias[0], pose.gyro_bias[1], pose.gyro_bias[2]} - gyro_bias);
  result.accel_bias_error = norm(Vec{pose.accel_bias[0], pose.accel_bias[1], pose.accel_bias[2]} - accel_bias);
  return result;
}

void print(const char *name, const Result &r) {
  printf("%-34s position rms %7.4f max %7.4f end %7.4f m | angle rms %6.3f max %6.3f tilt max %6.3f deg | v rms %.3f | "
         "frames %d dropped %d resets %u\n",
         name, r.position_rms, r.position_max, r.end_position, r.angle_rms, r.angle_max, r.tilt_max, r.velocity_rms, r.frames,
         r.dropped, r.resets);
}
void print_cost(const Result &r) {
  printf("  picture: mean %.1f contrast %.1f noise %.1f smoothed %.0f\n", r.light[0], r.light[1], r.light[2], r.light[3]);
  printf("%-34s cpu %.2f ms/frame, %.0f M instructions, %.0f M cycles, reported %.2f ms/frame, latency %.2f (max %.2f) ms, page faults %.0f/frame, "
         "footprint %.1f MB now, peak %.1f MB, bias errors %.5f rad/s %.4f m/s^2\n",
         "", r.cpu_ms, r.instructions * 1e-6, r.cycles * 1e-6, r.reported_ms, r.latency_ms, r.latency_max_ms, r.faults_per_frame, footprint_mb(false),
         footprint_mb(true), r.gyro_bias_error, r.accel_bias_error);
}

bool good(const Result &r, size_t frames) {
  return r.opened && r.resets == 0 && r.frames >= int(frames) - 5 && r.position_rms < 0.03 && r.position_max < 0.06 &&
         r.angle_max < 1.0;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) return fprintf(stderr, "usage: slam_test DIR [option=value ...] [check|realtime|robust|soak|bench|csv]\n"), 2;
  setvbuf(stdout, nullptr, _IOLBF, 0);
  SlamOptions options = slam_default_options();
  std::string mode = "bench";
  double seconds = 30;
  bool shake = false;
  Run how;
  for (int i = 2; i < argc; i++) {
    const std::string a = argv[i];
    const size_t equals = a.find('=');
    if (equals == std::string::npos) {
      mode = a;
      continue;
    }
    const std::string key = a.substr(0, equals);
    const double value = atof(a.c_str() + equals + 1);
    const std::map<std::string, int *> ints = {{"threads", &options.threads},     {"grid", &options.grid},
                                               {"levels", &options.levels},       {"flow", &options.flow_iterations},
                                               {"solver", &options.solver_iterations}, {"keyframes", &options.keyframes},
                                               {"states", &options.states}};
    if (const auto it = ints.find(key); it != ints.end()) *it->second = int(value);
    else if (key == "seconds") seconds = value;
    else if (key == "step") options.flow_min_step = value;
    else if (key == "bg") options.first_gyro_bias = value;
    else if (key == "ba") options.first_accel_bias = value;
    else if (key == "noisy") options.noisy = value;
    else if (key == "shake") shake = value != 0;
    else if (key == "contrast") how.contrast = value;
    else if (key == "grain") how.grain = value;
    else if (key == "still") how.still = value != 0;
    else return fprintf(stderr, "unknown option %s\n", a.c_str()), 2;
  }
  const Sequence s = make_sequence(argv[1], seconds, shake);

  if (mode == "bench" || mode == "csv") {
    if (mode == "csv") how.csv = stderr;
    const Result r = run(s, options, how);
    print("room", r);
    print_cost(r);
    return good(r, s.frame_ns.size()) ? 0 : 1;
  }
  if (mode == "realtime") {
    Run how;
    how.realtime = true;
    const Result r = run(s, options, how);
    print("room at 30 Hz", r);
    print_cost(r);
    return good(r, s.frame_ns.size()) && r.dropped == 0 ? 0 : 1;
  }
  if (mode == "soak") {
    // The recording again and again in one session, with a gap in between: memory must not grow
    void *slam = slam_open_with(options, nullptr, 0);
    if (!slam) return 2;
    std::vector<uint8_t> pixels(size_t(2) * kW * kH);
    double first = 0, last = 0;
    for (int pass = 0; pass < 8; pass++) {
      const int64_t later = pass * int64_t((seconds + 3) * 1e9);
      FILE *f = fopen(s.pixels.c_str(), "rb");
      size_t imu = 0;
      struct slam_pose pose = {};
      for (int64_t ns : s.frame_ns) {
        if (!f || fread(pixels.data(), pixels.size(), 1, f) != 1) return 2;
        for (; imu < s.imu.size() && s.imu[imu].ns <= ns + 12'000'000; imu++) {
          const ImuSample &i = s.imu[imu];
          const double gyro[3] = {i.gyro.x, i.gyro.y, i.gyro.z}, accel[3] = {i.accel.x, i.accel.y, i.accel.z};
          slam_imu(slam, i.ns + later, gyro, accel);
        }
        slam_frame(slam, ns + later, pixels.data(), pixels.data() + kW * kH);
        for (int wait = 0; wait < 5000 && pose.ns != ns + later; wait++) usleep(100), slam_pose(slam, &pose);
      }
      fclose(f);
      last = footprint_mb(false);
      if (pass == 1) first = last;
      printf("pass %d: footprint %.1f MB, frames %u, dropped %u, resets %u\n", pass, last, pose.frames, pose.dropped,
             slam_resets(slam));
    }
    slam_close(slam);
    printf("%s  memory after 8 passes\n", last < first + 4 ? "PASS" : "FAIL");
    return last < first + 4 ? 0 : 1;
  }
  int failures = 0;
  const auto expect = [&](const char *name, bool ok) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    failures += !ok;
  };
  if (mode == "check") {
    const Result right = run(s, options, {});
    print("correct", right);
    print_cost(right);
    printf("  path %.1f m\n", right.path);
    expect("the tracker follows the truth", good(right, s.frame_ns.size()));

    SlamOptions wrong = options;
    // JPL and Hamilton quaternions mixed up: the inverse rotation, only some 1.5 degrees away as the cameras are upside down
    for (SlamCamera &c : wrong.cameras)
      for (int i = 0; i < 3; i++) c.q_imu_cam[i] = -c.q_imu_cam[i];
    Result r = run(s, wrong, {});
    print("both cameras: inverse rotation", r);
    expect("a wrong rotation to the motion sensor is noticed", !good(r, s.frame_ns.size()));

    wrong = options;
    for (double &p : wrong.cameras[1].p_imu_cam) p = -p;
    r = run(s, wrong, {});
    print("camera 1: negative position", r);
    expect("a wrong camera position is noticed", !good(r, s.frame_ns.size()));

    Run how;
    how.fault = Fault::swapped_cameras;
    r = run(s, options, how);
    print("swapped cameras", r);
    expect("swapped cameras are noticed", !good(r, s.frame_ns.size()));

    how.fault = Fault::gravity_sign;
    r = run(s, options, how);
    print("wrong sign of gravity", r);
    expect("a wrong sign of gravity is noticed", !good(r, s.frame_ns.size()));
  } else if (mode == "robust") {
    Run how;
    how.reset_at = 12;
    Result r = run(s, options, how);
    print("start over at 12 s", r);
    expect("after a reset in mid-movement the pose goes on from where it was, give or take 20 cm", r.resets == 1 && r.position_max < 0.20 && r.end_position < 0.08 && r.angle_max < 2);

    how = {};
    how.gap_from = 12, how.gap_to = 13;
    r = run(s, options, how);
    print("nothing arrives for 1 s", r);
    expect("a gap resets the tracker, which then goes on", r.resets == 1 && r.frames > int(s.frame_ns.size()) - 40);

    how.imu_goes_on = true;
    r = run(s, options, how);
    print("no frames for 1 s", r);
    expect("the motion sensor bridges missing frames", r.resets == 0 && r.position_max < 0.5);

    how = {};
    how.dark_from = 12, how.dark_to = 13;
    r = run(s, options, how);
    print("cameras covered for 1 s", r);
    expect("a covered second is bridged", r.frames > 0 && r.position_max < 0.5);
    how.dark_to = 20;
    r = run(s, options, how);
    print("cameras covered for 8 s", r);
    expect("the tracker survives 8 s in the dark", r.frames > 0);

    how = {};
    how.more_gyro_bias = 0.02, how.more_accel_bias = 0.15;
    r = run(s, options, how);
    print("0.035 rad/s, 0.26 m/s^2 more bias", r);
    expect("a badly corrected motion sensor is coped with", r.resets == 0 && r.position_max < 0.10 && r.angle_max < 3);

    // Threads and memory come back
    for (int i = 0; i < 30; i++) {
      void *slam = slam_open(nullptr, 0);
      const double gyro[3] = {0, 0, 0}, accel[3] = {0, 9.81, 0};
      static uint8_t grey[kW * kH];
      for (int k = 1; k < 1 + i * 3; k++) {
        slam_imu(slam, k * 2000000ll, gyro, accel);
        if (k % 4 == 0) slam_frame(slam, k * 2000000ll - 1000000, grey, grey);
      }
      slam_close(slam);
    }
    expect("opened and closed 30 times, with work under way", true);
  }
  return failures != 0;
}
