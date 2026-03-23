#ifndef FILTERS_H
#define FILTERS_H

#include <stdint.h>

/* Exponential moving average (EMA)
 * y <- y + alpha*(x-y)
 * alpha in Q8 (0..255)
 */
static inline int32_t ema_i32_q(int32_t y_q, int32_t x_q, uint32_t alpha_q8)
{
  int32_t dy = x_q - y_q;
  return y_q + (int32_t)(((int64_t)alpha_q8 * (int64_t)dy) >> 8);
}

static inline uint32_t ema_u32_q(uint32_t y_q, uint32_t x_q, uint32_t alpha_q8)
{
  int32_t dy = (int32_t)x_q - (int32_t)y_q;
  return y_q + (uint32_t)(((uint64_t)alpha_q8 * (uint64_t)(dy >= 0 ? dy : -dy)) >> 8) * (dy >= 0 ? 1u : 0u);
}

/* One-pole low pass, integer domain:
 * out = out + (alpha*(in-out)) in Q8.
 */
typedef struct
{
  int32_t y_q;
  uint32_t alpha_q8;
  uint8_t initialized;
} ema_i32_filter_t;

static inline void ema_i32_init(ema_i32_filter_t *f, int32_t initial, uint32_t alpha_q8)
{
  f->y_q = initial;
  f->alpha_q8 = alpha_q8;
  f->initialized = 1u;
}

static inline int32_t ema_i32_apply(ema_i32_filter_t *f, int32_t x_q)
{
  if (!f->initialized)
  {
    f->y_q = x_q;
    f->initialized = 1u;
    return x_q;
  }

  f->y_q = ema_i32_q(f->y_q, x_q, f->alpha_q8);
  return f->y_q;
}

#endif /* FILTERS_H */

