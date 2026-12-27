// The glasses the rendered room (scene.cpp) is seen with: the tracker's tests give it these, whatever is built in. Typed in separately.
#pragma once
#include "../slam_internal.h"
#include "../../../package/AxrpuckCalibration.h"

inline SlamOptions scene_options() {
  AxrpuckCalibration c = AXRPUCK_CALIBRATION_DEFAULT;
  const double k[2][4] = {{-0.00045283, 0.00796613, -0.00834916, 0.00129955}, {0.01001440, -0.00900410, 0.00138913, -0.00052878}};
  const double q[2][4] = {{-0.99989544, -0.01273086, 0.00228055, 0.00646761}, {-0.99610518, -0.00671478, -0.08757431, 0.00775432}};
  for (int i = 0; i < 2; ++i) for (int n = 0; n < 4; ++n) c.tracking[i].k[n] = k[i][n], c.tracking[i].q[n] = q[i][n];
  return slam_default_options(&c);
}
