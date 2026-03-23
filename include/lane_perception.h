#ifndef LANE_PERCEPTION_H
#define LANE_PERCEPTION_H

#include <stdint.h>
#include <stdbool.h>

#include "pixy2_uart.h"

typedef struct
{
  uint8_t valid;            /* 1 if we have a usable lane center estimate */
  uint8_t quality;         /* 0..255 heuristic confidence */

  /* Steering error (lane center) in normalized Q15:
   * -32768..+32767 corresponds to left/right of camera frame.
   */
  int32_t error_norm_q15;

  /* Curvature proxy in Q16:
   * curv_proxy_q16 = tan(theta) ~= dx/dy from Pixy2 line vector.
   */
  int32_t curv_proxy_q16;
} lane_estimate_t;

void LanePerception_Init(void);

void LanePerception_Update(const pixy2_state_t *pixy, uint32_t nowMs, lane_estimate_t *out);

#endif /* LANE_PERCEPTION_H */

