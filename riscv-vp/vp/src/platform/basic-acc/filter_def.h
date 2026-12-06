#ifndef FILTER_DEF_H_
#define FILTER_DEF_H_

#include <algorithm>

#define CLOCK_PERIOD 10

// Median filter (3x3) followed by a weighted mean filter (3x3):
// one output pixel depends on a 5x5 input window.
const int MASK_X = 3;
const int MASK_Y = 3;
const int MASK_SUM = 10;
const int WIN = 5;
const int mask[MASK_Y][MASK_X] = {{1, 1, 1}, {1, 2, 1}, {1, 1, 1}};

// Default cycles per window column: Bambu UNROLL_4P synthesis of the HW3
// filter (HW3/bambu, 10 ns clock, RTL co-simulation: 35 cycles for a column
// without output, 37 with output). Override with --filter-latency.
const int FILTER_LATENCY = 37;

// MM filter registers (offsets from the filter base address 0x73000000)
//   MM_FILTER_R_ADDR      write: one or more pixels, 4 bytes each
//                         {R, G, B, flag}; flag = 1 on the first pixel of a
//                         new 5x5 window (25 pixels), flag = 0 on the first
//                         pixel of a new right-most column (5 pixels).
//                         A transaction may carry several pixels (DMA burst).
//   MM_FILTER_RESULT_ADDR read : the next filtered pixel {R, G, B, 0};
//                         blocks until it is ready.
const int MM_FILTER_R_ADDR = 0x00000000;
const int MM_FILTER_RESULT_ADDR = 0x00000004;

union word {
  int sint;
  unsigned int uint;
  unsigned char uc[4];
};

// Median of the 3x3 block of w whose top-left corner is (top, left)
inline unsigned char median3x3(const unsigned char w[WIN][WIN], int top,
                               int left) {
  unsigned char s[9];
  int k = 0;
  for (int v = 0; v < MASK_Y; ++v)
    for (int u = 0; u < MASK_X; ++u)
      s[k++] = w[top + v][left + u];
  std::sort(s, s + 9);
  return s[4];
}

// Weighted mean of a 3x3 block of medians
inline unsigned char mean3x3(const unsigned char m[MASK_Y][MASK_X]) {
  int sum = 0;
  for (int v = 0; v < MASK_Y; ++v)
    for (int u = 0; u < MASK_X; ++u)
      sum += m[v][u] * mask[v][u];
  return (unsigned char)(sum / MASK_SUM);
}

#endif
