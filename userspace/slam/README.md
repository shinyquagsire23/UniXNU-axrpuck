# puck_slam: 6DoF head tracking for the puck

Basalt's visual-inertial tracker as one static library with a small C interface (`slam_core.h`), built for visionOS and, from the
same sources, for this Mac to test it. Two 640x512 fisheye pictures at 30 Hz and the motion sensor at 500 Hz go in; position,
orientation, velocity and sensor biases come out.

    userspace/slam/build.sh            # mac, xros, check
    userspace/slam/build.sh xros       # only the visionOS library

Result: `out/slam/out/xros/libslam.a` and `slam_core.h`. Link with

    xcrun clang++ -target arm64-apple-xros27.0 -isysroot "$(xcrun --sdk xros --show-sdk-path)" ... libslam.a -Wl,-dead_strip

Only libSystem and libc++ are needed. Nothing is read or written at run time, except messages about failures on stderr.

| File | What |
|---|---|
| `slam_core.h` | the interface |
| `slam_core.cpp` | threads, queues, dropping, starting over; uses Basalt's classes directly, not its VIT interface |
| `slam_defaults.cpp`, `slam_internal.h` | settings, and the calibration it is given (`slam_open`; the built-in one otherwise); the tests change them |
| `fast_corners.cpp` | FAST corner detector, the one thing the tracker needed OpenCV for |
| `basalt.patch` | our changes to the Basalt fork |
| (not here) | the fork that `BASALT_SRC` names, basalt-monado at df6e970, has uncommitted changes of its own. `build.sh` copies the working tree with them, and `basalt.patch` goes on top |
| `tests/` | rendered room with known truth, comparisons with OpenCV and with the Mac's libbasalt.dylib |

## Using it

- `ns` of a pose is the time of the camera frame, tens of milliseconds ago. Carry it forward with the motion sensor: subtract
  `gyro_bias` and `accel_bias`, start from `velocity`; gravity is (0, 0, -9.81) in the world.
- The motion sensor's samples must keep coming: a frame is worked on once a sample later than the frame has arrived.
- When the tracker is behind, `slam_frame` drops the new frame and counts it. One frame waits at most.
- The tracker starts over by itself after an internal failure, an impossible estimate (12 m/s, or huge biases), 100 ms without
  motion samples or 1.5 s without frames. The reported pose goes on from the last good place and heading; what happened during a
  gap in the motion samples is lost.
- `SLAM_THREADS` (default 2) counts the threads that compute. 2: optical flow and solver, each on its own frame. 3 or more adds
  oneTBB workers: same total work, shorter wait. 1 is the same as 2. Threads: slam-flow, slam-solver, slam-out (idle),
  slam-worker. `SLAM_PRIORITY` gives them a
  fixed priority.

## Settings that differ from the Monado setup

Measured with `slam_test ... bench` on the rendered room (30 s, 18 m of path) and on the same with the head shaking at up to
about 150 degrees/s. Instructions per stereo frame, as processor time depends on what else the Mac does.

| Settings | room: error rms / max, work | shaking: error rms / max, work |
|---|---|---|
| Monado's (grid 36, 8 iterations always) | 6.9 / 11.5 mm, 550 M | 17.0 / 29.8 mm, 647 M |
| and stop at steps below 0.01 pixel | 6.4 / 12.0 mm, 392 M | 14.1 / 26.4 mm, 554 M |
| and one point per 50x50 pixels instead of 36x36 | 5.7 / 8.9 mm, 226 M | 17.4 / 28.2 mm, 315 M |
| 64x64 instead | 7.0 / 12.2 mm, 170 M | 21.8 / 36.4 mm, 227 M |
| 50x50 and 5 keyframes instead of 7 | 4.9 / 8.9 mm, 207 M | 19.9 / 36.4 mm, 267 M |

(The shaking run of the first row already has the faster patch comparison described below.) Chosen: 50x50, 0.01 pixel, 7 keyframes,
at most 5 solver iterations instead of 7 (4 were as good). 64x64 is the next thing to try if the puck cannot keep up.

`first_gyro_bias` 0.02 rad/s instead of Basalt's 0.1: the samples come corrected. With 0.1 the orientation swung by 2.7 degrees for
half a second when the head began to move; with 0.02 by 0.5. 0.035 rad/s of bias that should not be there is still coped with.

## Changes to Basalt

`basalt.patch`, on top of the fork's own changes:

- No OpenCV: `cv::FAST` replaced by `fast_corners.cpp`. `tests/fast_test.cpp`: same corners, scores and order as OpenCV 4.11.
- Optical flow: the patch comparison in loops the compiler can vectorize, same arithmetic; `optical_flow_min_step`, off by default.
- Failed assertions throw, and the solver then starts over, instead of ending the process.
- Statistics that grew with every frame, and the start and end messages on stdout, only with `vio_debug`; the warnings per landmark
  (thousands a second in the dark) left out with `BASALT_QUIET`.
- `take_ltkf` initialised: the first frame read it before anything had set it. The fork still has this.
- Starting over with a given frame, and a first orientation from filtered gravity instead of one accelerometer sample.
- The solver's thread can be named, and ends when its queues are aborted.

With Monado's settings, and before the start from filtered gravity was added, the result was the same as that of the Mac's
`libbasalt.dylib` to all printed digits (`tests/reference_test.cpp`: 6.9 mm rms, 11.5 mm max, 0.145 and 0.410 degrees). With it:
7.0, 11.1, 0.148 and 0.408.

## Tests

    out/slam/build-mac/slam_test out/slam/seq check      # truth, and four wrong set-ups that must fail
    out/slam/build-mac/slam_test out/slam/seq realtime   # at camera speed; counts dropped frames
    out/slam/build-mac/slam_test out/slam/seq robust     # resets, gaps, covered cameras, bad biases, open and close
    out/slam/build-mac/slam_test out/slam/seq soak       # memory
    out/slam/build-mac/reference_test out/slam/seq ~/workspace/basalt-monado/build/libbasalt.dylib

Options come before the mode: `shake=1 grid=64 step=0.01 threads=3 keyframes=5 ...`. The recordings (590 MB each) are rendered once.
`contrast=2 grain=5 [still=1]` makes the pictures those of a dim room as the puck measured them (contrast 26, noise 5 grey levels), with
the headset lying still if wanted; `noisy=0` turns the smoothing of noisy pictures off.

In a dim room the cameras turn their gain up. The noise looked like corners: 43 ms a picture on the puck, one of five dropped, and 27 cm of
drift in 100 s on a table. Pictures with 3.5 or more grey levels of noise are now smoothed first: 27 ms, none dropped, 9 cm (v538). In the
replay the drift falls to a fifth, and clean pictures are not touched.
The scene and the camera model in `tests/scene.cpp` share no code or constants with the library. The room is richer in texture than
most real ones, has no motion blur, exposure changes, rolling shutter or moving people, and the calibration is exact: expect
larger errors on the headset.

## Licences

Nothing here is copied from a copyleft source. Calibration values: Monado's `xreal_aura/aura_shared.c`, BSL-1.0. Compiled in, with
the full texts in their trees:

| Part | Licence |
|---|---|
| Basalt, basalt-headers | BSD-3-Clause, below |
| oneTBB 2023.0.0 | Apache-2.0, `out/slam/dl/tbb/LICENSE.txt` |
| Eigen (headers) | MPL-2.0, `EIGEN_MPL2_ONLY`; unmodified. Whoever passes the library on must say where its source is |
| Sophus | MIT, Copyright 2011-2017 Hauke Strasdat, 2012-2017 Steven Lovegrove |
| cereal | BSD-3-Clause, Copyright (c) 2013-2022, Randolph Voorhies, Shane Grant |
| magic_enum | MIT, Copyright (c) 2019 - 2024 Daniil Goncharov |
| nlohmann/json 3.9.1 | MIT, Copyright (c) 2013-2019 Niels Lohmann |
| fmt 12.2.1 | MIT, `out/slam/dl/fmt/fmt-12.2.1/LICENSE` |
| VIT interface helper | BSL-1.0 |

OpenCV is not in the library; `tests/fast_test.cpp` links to the Mac's.

    BSD 3-Clause License

    Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions are met:

    * Redistributions of source code must retain the above copyright notice, this
      list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above copyright notice,
      this list of conditions and the following disclaimer in the documentation
      and/or other materials provided with the distribution.

    * Neither the name of the copyright holder nor the names of its
      contributors may be used to endorse or promote products derived from
      this software without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
    AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
    IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
    DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
    FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
    DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
    SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
    OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
    OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
