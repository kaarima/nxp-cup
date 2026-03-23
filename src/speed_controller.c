#include "speed_controller.h"

#include "app_config.h"
#include "common_math.h"
#include "filters.h"

#if defined(USE_ENCODERS) && (USE_ENCODERS)
#include "encoder_feedback.h"
#endif

#include <string.h>

typedef struct
{
  uint16_t dutyPrev;
  ema_i32_filter_t dutyFilt;
  uint8_t initialized;

#if defined(USE_ENCODERS) && (USE_ENCODERS)
  float prevErr_mps;
  float integErr_mps_s;
#endif
} speed_ctx_t;

static speed_ctx_t g_ctx;

void SpeedController_Init(void)
{
  memset(&g_ctx, 0, sizeof(g_ctx));
  g_ctx.dutyPrev = SPEED_MIN_DUTY;
  ema_i32_init(&g_ctx.dutyFilt, (int32_t)g_ctx.dutyPrev, STEER_OUT_EMA_ALPHA_Q8);
  g_ctx.initialized = 1u;

#if defined(USE_ENCODERS) && (USE_ENCODERS)
  g_ctx.prevErr_mps = 0.0f;
  g_ctx.integErr_mps_s = 0.0f;
#endif
}

uint16_t SpeedController_Update(const lane_estimate_t *lane, uint8_t laneValid, uint8_t inRecovery)
{
  if (lane == NULL) return SPEED_MIN_DUTY;

  uint32_t dt_ms = CONTROL_PERIOD_MS;
  uint32_t maxStep = (uint32_t)((DUTY_RATE_LIMIT_PER_S * dt_ms) / 1000u);
  if (maxStep < 1u) maxStep = 1u;

  uint32_t curvStrength_q15 = 0u;
  uint32_t errStrength_q15 = 0u;

  /* Convert curvature proxy into a [0..1] strength value */
  if (laneValid)
  {
    uint32_t absCurv = (uint32_t)i32_abs((int32_t)lane->curv_proxy_q16);
    if (CURVATURE_REF_Q16 > 0u)
    {
      curvStrength_q15 = (uint32_t)(((uint64_t)absCurv * 32768u) / (uint64_t)CURVATURE_REF_Q16);
    }
    if (curvStrength_q15 > 32768u) curvStrength_q15 = 32768u;

    uint32_t absErr = (uint32_t)i32_abs((int32_t)lane->error_norm_q15);
    errStrength_q15 = (uint32_t)((absErr > 32768u) ? 32768u : absErr); /* already Q15-ish */
  }

  uint32_t combined_q15 = 0u;
  combined_q15 = (uint32_t)((((uint64_t)SPEED_W_CURV_Q15 * curvStrength_q15) +
                             ((uint64_t)SPEED_W_ERR_Q15 * errStrength_q15)) >> 15);
  combined_q15 = clamp_u32(combined_q15, 0u, 32768u);

  uint32_t speedCurve_q15 = smoothstep_q15(combined_q15);
  uint32_t speedAvail_q15 = 32768u - speedCurve_q15; /* 1 -> full speed */

  uint32_t delta = (uint32_t)(((uint64_t)(SPEED_MAX_DUTY - SPEED_MIN_DUTY) * (uint64_t)speedAvail_q15) >> 15);
  uint32_t dutyTarget = (uint32_t)SPEED_MIN_DUTY + delta;

  if (!laneValid)
  {
    dutyTarget = inRecovery ? (uint32_t)SPEED_RECOVERY_DUTY : (uint32_t)SPEED_MIN_DUTY;
  }

#if defined(USE_ENCODERS) && (USE_ENCODERS)
  /* Encoder mode: convert smooth speed ratio into a target speed and use speed PID. */
  if (inRecovery)
  {
    /* Keep recovery conservative even if curvature mapping tries to accelerate. */
    dutyTarget = (uint32_t)SPEED_RECOVERY_DUTY;
  }
  else
  {
    EncoderFeedback_Update();
    int32_t speedQ16 = EncoderFeedback_GetSpeedQ16();
    float measured_mps = (float)speedQ16 / 65536.0f;

    /* Target speed mapping uses the same ratio as PWM mode. */
    float speedRatio = (float)speedAvail_q15 / 32768.0f; /* 0..1 */
    float target_mps = SPEED_TARGET_MIN_MPS + (SPEED_TARGET_MAX_MPS - SPEED_TARGET_MIN_MPS) * speedRatio;
    if (!laneValid) target_mps = inRecovery ? SPEED_TARGET_MIN_MPS : SPEED_TARGET_MIN_MPS;

    float err_mps = target_mps - measured_mps;
    float derr_mps = err_mps - g_ctx.prevErr_mps;
    g_ctx.prevErr_mps = err_mps;

    float kp = (float)SPEED_PID_KP_Q12 / 4096.0f;
    float kd = (float)SPEED_PID_KD_Q12 / 4096.0f;
    float ki = (float)SPEED_PID_KI_Q12 / 4096.0f;

    /* Integrate error for true PID. Anti-windup clamp keeps stability. */
    float dt_s = (float)CONTROL_PERIOD_MS / 1000.0f;
    g_ctx.integErr_mps_s += err_mps * dt_s;
    if (g_ctx.integErr_mps_s > 2.0f) g_ctx.integErr_mps_s = 2.0f;
    if (g_ctx.integErr_mps_s < -2.0f) g_ctx.integErr_mps_s = -2.0f;

    /* PID correction expressed as duty delta. */
    float corr = (kp * err_mps + ki * g_ctx.integErr_mps_s + kd * derr_mps);
    float corr_duty = corr * 1000.0f;
    int32_t dutyPID = (int32_t)dutyTarget + (int32_t)corr_duty;

    dutyTarget = (uint32_t)clamp_i32(dutyPID, 0, (int32_t)SPEED_PID_MAX_U_DUTY);
  }
#else
  if (inRecovery)
  {
    if (dutyTarget > SPEED_RECOVERY_DUTY) dutyTarget = SPEED_RECOVERY_DUTY;
  }
#endif

  /* Rate limit for stability */
  int32_t dutyNow = (int32_t)g_ctx.dutyPrev;
  int32_t dutyT = (int32_t)dutyTarget;
  int32_t deltaDuty = dutyT - dutyNow;
  if (deltaDuty > (int32_t)maxStep) dutyT = dutyNow + (int32_t)maxStep;
  else if (deltaDuty < -(int32_t)maxStep) dutyT = dutyNow - (int32_t)maxStep;

  g_ctx.dutyPrev = (uint16_t)clamp_i32(dutyT, 0, 1000);

  int32_t dutyFilt = ema_i32_apply(&g_ctx.dutyFilt, (int32_t)g_ctx.dutyPrev);
  dutyFilt = clamp_i32(dutyFilt, 0, 1000);

  return (uint16_t)dutyFilt;
}

