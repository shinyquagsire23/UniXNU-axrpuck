// fast_corners against the OpenCV of the Mac's Homebrew: same corners, scores and order. Only this test needs OpenCV.
#include <opencv2/features2d.hpp>

#include <cstdio>
#include <random>

#include "../fast_corners.h"

int main(int argc, char **argv) {
  std::mt19937 random(1);
  std::vector<uint8_t> frames;
  if (argc > 1) {  // some frames of the rendered room as well
    if (FILE *f = fopen(argv[1], "rb")) {
      frames.resize(size_t(640) * 512 * 40);
      frames.resize(fread(frames.data(), 1, frames.size(), f) / (640 * 512) * (640 * 512));
      fclose(f);
    }
  }
  size_t patches = 0, corners = 0;
  for (int round = 0; round < 60000; round++) {
    const int size = (const int[]){36, 50, 64, 7, 41}[round % 5];
    cv::Mat image(size, size, CV_8U);
    if (round % 2 && !frames.empty()) {
      const size_t frame = random() % (frames.size() / (640 * 512)), x = random() % (640 - size), y = random() % (512 - size);
      for (int r = 0; r < size; r++)
        for (int c = 0; c < size; c++) image.at<uint8_t>(r, c) = frames[frame * 640 * 512 + (y + r) * 640 + x + c];
    } else {
      const int contrast = 1 + int(random() % 255), cell = 1 + int(random() % 6);
      std::vector<uint8_t> grid(size_t(size) * size);
      for (uint8_t &g : grid) g = uint8_t(random() % contrast + (255 - contrast) / 2);
      for (int r = 0; r < size; r++)
        for (int c = 0; c < size; c++) image.at<uint8_t>(r, c) = grid[(r / cell) * size + c / cell] + random() % 2;
    }
    const std::vector<uint8_t> pixels(image.begin<uint8_t>(), image.end<uint8_t>());
    for (int threshold : {40, 20, 10, 5}) {
      std::vector<cv::KeyPoint> expected;
      cv::FAST(image, expected, threshold);
      std::vector<FastCorner> got;
      fast_corners(pixels.data(), size, threshold, got);
      bool same = got.size() == expected.size();
      for (size_t i = 0; same && i < got.size(); i++)
        same = got[i].x == expected[i].pt.x && got[i].y == expected[i].pt.y && got[i].response == expected[i].response;
      if (!same) return printf("FAIL round %d size %d threshold %d: %zu corners, OpenCV %zu\n", round, size, threshold, got.size(), expected.size()), 1;
      patches++, corners += got.size();
    }
  }
  printf("PASS  %zu patches, %zu corners as OpenCV %s\n", patches, corners, CV_VERSION);
}
