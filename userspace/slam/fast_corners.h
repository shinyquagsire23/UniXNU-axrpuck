// FAST-9/16 corner detector with non-maximum suppression: the one OpenCV function Basalt's tracker needs.
// Same corners, scores and order as cv::FAST(image, points, threshold, true); tests/fast_test.cpp compares the two.
#pragma once
#include <cstdint>
#include <vector>

struct FastCorner {
  int x, y;
  float response;
};

// size x size pixels without padding. Corners are appended row by row.
void fast_corners(const uint8_t *image, int size, int threshold, std::vector<FastCorner> &corners);
