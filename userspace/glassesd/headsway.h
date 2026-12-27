// boot-arg head-sway=2: a made-up head for measuring what visionOS draws, without a wearer. Ten seconds each, by the pose's own time, which
// every picture carries: 0 the head turns, 1 it turns and the eyes go round the neck, 2 it only goes sideways, 3 it stands. The way is a
// function of time alone, so a script can tell where the menu should be in a picture.
#pragma once
#include <math.h>
#include <stdint.h>
enum {SWAY_PHASES = 4};
#define SWAY_TURN 0.2       // radians either way
#define SWAY_SIDE 0.05      // metres either way
#define SWAY_HZ 1.5
static inline int sway_phase(uint64_t ns) {return (int)(ns / 10000000000ull % SWAY_PHASES);}
static inline void sway_pose(uint64_t ns, double q[4], double p[3]) {
    const int phase = sway_phase(ns);
    const double within = (double)(ns % 10000000000ull) * 1e-9, wave = sin(2 * M_PI * SWAY_HZ * within);     // 15 whole waves
    const double yaw = phase < 2 ? SWAY_TURN * wave : 0;
    q[0] = q[2] = 0;
    q[1] = sin(yaw / 2);
    q[3] = cos(yaw / 2);
    p[0] = p[1] = p[2] = 0;
    if (phase == 1) {                       // the eyes 10 cm before the joint
        p[0] = -0.1 * sin(yaw);
        p[2] = 0.1 * (1 - cos(yaw));
    }
    if (phase == 2) p[0] = SWAY_SIDE * wave;
}
