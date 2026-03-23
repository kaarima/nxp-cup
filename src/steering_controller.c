#include "steering_controller.h"

#include "app_config.h"
#include "filters.h"
#include "common_math.h"

#include <string.h>

typedef struct
{
  int32_t prevError_q15;
  ema_i32_filter_t outFilt;
  int16_t cmdDeg_prev;
  uint8_t initialized;
} steering_ctx_t;

static steering_ctx_t g_ctx;

void SteeringController_Init(void)
{
  memset(&g_ctx, 0, sizeof(g_ctx));
  g_ctx.prevError_q15 = 0;
  g_ctx.cmdDeg_prev = 0;
  ema_i32_init(&g_ctx.outFilt, 0, STEER_OUT_EMA_ALPHA_Q8);
  g_ctx.initialized = 1u;
}

int16_t SteeringController_Update(int32_t error_norm_q15, int32_t curv_proxy_q16, uint8_t laneValid)
{
  (void)laneValid; /* look-ahead works the same; recovery is handled by caller in error_norm */

  /* Look-ahead / predictive steering:
   * pred_error = error + LOOKAHEAD_K_Q15 * curv_proxy
   */
  int32_t pred_error_q15 = error_norm_q15;
  int32_t curvScaled_q15 = (int32_t)(((int64_t)LOOKAHEAD_K_Q15 * (int64_t)curv_proxy_q16) >> 16);
  pred_error_q15 = pred_error_q15 + curvScaled_q15;

  pred_error_q15 = clamp_i32(pred_error_q15, -32768, 32767);

  int32_t derr_q15 = pred_error_q15 - g_ctx.prevError_q15;
  g_ctx.prevError_q15 = pred_error_q15;

  /* PD in Q12:
   * p_q12 = (KP_Q12 * e_q15) >> 15
   * d_q12 = (KD_Q12 * de_q15) >> 15
   */
  int32_t p_q12 = (int32_t)(((int64_t)STEER_KP_Q12 * (int64_t)pred_error_q15) >> 15);
  int32_t d_q12 = (int32_t)(((int64_t)STEER_KD_Q12 * (int64_t)derr_q15) >> 15);

  int32_t u_q12 = p_q12 + d_q12;
  int32_t cmdRawDeg = u_q12 >> 12;
  cmdRawDeg = clamp_i32(cmdRawDeg, -(int32_t)SERVO_ANGLE_MAX_DEG, (int32_t)SERVO_ANGLE_MAX_DEG);

  /* Rate limit to reduce oscillation */
  int32_t maxStep = (int32_t)((SERVO_ANGLE_RATE_LIMIT_DEG_PER_S * CONTROL_PERIOD_MS) / 1000u);
  if (maxStep < 1) maxStep = 1;

  int32_t cmdRateLimited = cmdRawDeg;
  int32_t delta = cmdRawDeg - (int32_t)g_ctx.cmdDeg_prev;
  if (delta > maxStep) cmdRateLimited = (int32_t)g_ctx.cmdDeg_prev + maxStep;
  else if (delta < -maxStep) cmdRateLimited = (int32_t)g_ctx.cmdDeg_prev - maxStep;

  g_ctx.cmdDeg_prev = (int16_t)cmdRateLimited;

  int32_t cmdFiltered = ema_i32_apply(&g_ctx.outFilt, cmdRateLimited);
  cmdFiltered = clamp_i32(cmdFiltered, -(int32_t)SERVO_ANGLE_MAX_DEG, (int32_t)SERVO_ANGLE_MAX_DEG);
  return (int16_t)cmdFiltered;
}

