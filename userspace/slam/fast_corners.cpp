#include "fast_corners.h"

#include <algorithm>

// Largest t for which 9 neighbours in a row on the ring are all brighter than centre + t or all darker than centre - t.
static int corner_score(const uint8_t *p, const int ring[25]) {
  const int v = *p;
  int d[25];
  for (int k = 0; k < 25; k++) d[k] = v - p[ring[k]];
  int best = 0;
  for (int k = 0; k < 16; k++) {
    int low = d[k], high = d[k];
    for (int j = 1; j < 9; j++) {
      low = std::min(low, d[k + j]);
      high = std::max(high, d[k + j]);
    }
    best = std::max(best, std::max(low, -high));
  }
  return best - 1;
}

void fast_corners(const uint8_t *image, int size, int threshold, std::vector<FastCorner> &corners) {
  static const int offsets[16][2] = {{0, 3},  {1, 3},   {2, 2},   {3, 1},   {3, 0},  {3, -1}, {2, -2}, {1, -3},
                                     {0, -3}, {-1, -3}, {-2, -2}, {-3, -1}, {-3, 0}, {-3, 1}, {-2, 2}, {-1, 3}};
  if (size < 7) return;
  int ring[25];
  for (int k = 0; k < 25; k++) ring[k] = offsets[k % 16][0] + offsets[k % 16][1] * size;

  // Score of each corner, 0 for everything else, with a border so that every corner has 8 neighbours
  std::vector<int> scores(size_t(size) * size, 0);
  std::vector<uint8_t> candidate(size);
  for (int y = 3; y < size - 3; y++) {
    // 9 in a row contain at least one of every opposite pair. This loop vectorizes and leaves few pixels for the next.
    const uint8_t *row = image + y * size;
    for (int x = 3; x < size - 3; x++) {
      const uint8_t *p = row + x;
      uint8_t bright = 255, dark = 0;
      for (int k = 0; k < 8; k++) {
        const uint8_t a = p[ring[k]], b = p[ring[k + 8]];
        bright = std::min(bright, std::max(a, b));
        dark = std::max(dark, std::min(a, b));
      }
      candidate[x] = (bright - *p > threshold) | (*p - dark > threshold);
    }
    for (int x = 3; x < size - 3; x++) {
      if (!candidate[x]) continue;
      const int score = corner_score(row + x, ring);
      if (score >= threshold) scores[size_t(y) * size + x] = score;
    }
  }
  for (int y = 3; y < size - 3; y++) {
    for (int x = 3; x < size - 3; x++) {
      const int *s = &scores[size_t(y) * size + x];
      if (*s && *s > s[-1] && *s > s[1] && *s > s[-size - 1] && *s > s[-size] && *s > s[-size + 1] && *s > s[size - 1] &&
          *s > s[size] && *s > s[size + 1])
        corners.push_back({x, y, float(*s)});
    }
  }
}
