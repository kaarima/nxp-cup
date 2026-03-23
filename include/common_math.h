#ifndef COMMON_MATH_H
#define COMMON_MATH_H

#include <stdint.h>
#include <stdlib.h>

static inline int32_t clamp_i32(int32_t x, int32_t lo, int32_t hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static inline uint32_t clamp_u32(uint32_t x, uint32_t lo, uint32_t hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static inline int32_t i32_abs(int32_t x)
{
  return (x < 0) ? -x : x;
}

static inline uint32_t u32_abs_diff_u32(uint32_t a, uint32_t b)
{
  return (a >= b) ? (a - b) : (b - a);
}

/* Smoothstep for fixed-point Q15:
 * smoothstep(x) = x^2 * (3 - 2x), for x in [0..1].
 * Returns Q15 in [0..1].
 */
static inline uint32_t smoothstep_q15(uint32_t x_q15)
{
  if (x_q15 >= 32768u) return 32768u;

  uint32_t x2_q15 = (uint32_t)(((uint64_t)x_q15 * (uint64_t)x_q15) >> 15);
  uint32_t two_x_q15 = (x_q15 << 1);
  uint32_t three_minus_2x_q15 = (3u << 15) - two_x_q15;

  uint32_t y_q15 = (uint32_t)(((uint64_t)x2_q15 * (uint64_t)three_minus_2x_q15) >> 15);
  return y_q15;
}

#endif /* COMMON_MATH_H */

