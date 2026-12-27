// Proves that libslam.a links into a visionOS program with system libraries only. On the headset it would track nothing for a
// second and print what it did; it has not run there.
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

#include "slam_core.h"

int main(void) {
  char error[200] = "";
  void *slam = slam_open(NULL, error, sizeof error);
  if (!slam) return fprintf(stderr, "slam_open: %s\n", error), 1;
  uint8_t *grey = calloc(640, 512);
  if (!grey) return 1;
  const double gyro[3] = {0, 0, 0}, accel[3] = {0, 9.81, 0};
  for (int i = 1; i <= 500; i++) {
    slam_imu(slam, i * 2000000ll, gyro, accel);
    if (i % 16 == 0) slam_frame(slam, i * 2000000ll - 10000000, grey, grey);
    usleep(2000);
  }
  struct slam_pose pose = {0};
  const int have = slam_pose(slam, &pose);
  printf("have pose %d, frames %u, dropped %u, %.2f ms per frame\n", have, pose.frames, pose.dropped, pose.ms_per_frame);
  slam_close(slam);
  free(grey);
  return !have;
}
