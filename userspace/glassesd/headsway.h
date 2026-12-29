// boot-arg head-sway=2: a made-up head for measuring what visionOS draws, without a wearer. Ten seconds each, by the pose's own time, which
// every picture carries: 0 the head turns, 1 it turns and the eyes go round the neck, 2 it only goes sideways, 3 it stands. The way is a
// function of time alone, so a script can tell where the menu should be in a picture.
#pragma once
#include <math.h>
#include <stdint.h>
// head-sway=3: somebody types on the lower rows of a keyboard. 60 seconds straight ahead (time to open one), then four columns of steps of 2.5
// seconds: in each the head comes down six degrees onto its target, half a degree further in each step, and rests there. The made-up hand of
// userspace/hands (KEYS=1) pinches once in each step, sooner or later after that. In three columns the head is somewhere else than at the start.
enum {SWAY_PHASES = 4, KEYS_LEVEL = 60000, KEYS_STEP = 2500, KEYS_DOWN = 14, KEYS_COLUMNS = 4, KEYS_THERE = 700,
      KEYS_ROUND = KEYS_LEVEL + KEYS_STEP * KEYS_DOWN * KEYS_COLUMNS};
static const struct {double yaw, down, move[3]; int pinch;} keys_column[KEYS_COLUMNS] = {    // degrees to the left and down (first step), metres, ms after it is there
    {-8.5, 19.5, {0, 0, 0}, 800}, {-8.5, 12, {0, -0.1, 0}, 800}, {-8.5, 27, {0, 0.1, 0}, 800}, {-8.5, 17, {0, 0, 0.1}, 800}};
static inline int keys_step(uint64_t ns, int *ms) {     // -1: straight ahead; ms: since the step began
    const int at = (int)(ns / 1000000 % KEYS_ROUND) - KEYS_LEVEL;
    *ms = at % KEYS_STEP;
    return at < 0 ? -1 : at / KEYS_STEP;
}
static inline int keys_pinch(uint64_t ns) {
    int ms;
    const int step = keys_step(ns, &ms), from = step < 0 ? 0 : KEYS_THERE + keys_column[step / KEYS_DOWN].pinch;
    return step >= 0 && ms >= from && ms < from + 150;
}
static inline void keys_pose(uint64_t ns, double q[4], double p[3]) {
    int ms;
    const int step = keys_step(ns, &ms);
    const double t = ms < 300 ? 0 : ms > KEYS_THERE ? 1 : (ms - 300) / (double)(KEYS_THERE - 300);
    const double yaw = step < 0 ? 0 : keys_column[step / KEYS_DOWN].yaw * M_PI / 360;
    const double pitch = step < 0 ? 0 : -(keys_column[step / KEYS_DOWN].down - 6 + 0.5 * (step % KEYS_DOWN) + 6 * t * t * (3 - 2 * t)) * M_PI / 360;
    q[0] = cos(yaw) * sin(pitch);
    q[1] = sin(yaw) * cos(pitch);
    q[2] = -sin(yaw) * sin(pitch);
    q[3] = cos(yaw) * cos(pitch);
    for (int i = 0; i < 3; ++i) p[i] = step < 0 ? 0 : keys_column[step / KEYS_DOWN].move[i];
}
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
// head-sway=4: somebody looks down into the lap and up again, every five seconds, further each time: 25, 40, 55 and 70 degrees, the eyes round the
// neck. Nothing that hangs before the wearer may be seen while the head is down.
enum {NOD_ROUND = 5000, NOD_ANGLES = 4};
static inline double nod_down(uint64_t ns) {     // degrees
    const int at = (int)(ns / 1000000 % NOD_ROUND), step = (int)(ns / 1000000 / NOD_ROUND % NOD_ANGLES);
    const double t = at < 1500 ? 0 : at < 2000 ? (at - 1500) / 500.0 : at < 4000 ? 1 : at < 4500 ? (4500 - at) / 500.0 : 0;
    return (25 + 15 * step) * t * t * (3 - 2 * t);
}
static inline void nod_pose(uint64_t ns, double q[4], double p[3]) {
    const double pitch = -nod_down(ns) * M_PI / 180;
    q[0] = sin(pitch / 2);
    q[1] = q[2] = 0;
    q[3] = cos(pitch / 2);
    p[0] = 0;
    p[1] = 0.1 * sin(pitch);                // the eyes 10 cm before the joint
    p[2] = 0.1 * (1 - cos(pitch));
}
