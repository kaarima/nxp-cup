#include "encoder_feedback.h"

#include "app_config.h"
#include "platform.h"

#include <string.h>

static int32_t g_speedQ16;

void EncoderFeedback_Init(void)
{
  g_speedQ16 = 0;
}

void EncoderFeedback_Update(void)
{
#if defined(USE_ENCODERS) && (USE_ENCODERS)
  int32_t deltaTicks = Platform_Encoder_ReadDeltaTicks();

  /* speed_q16 = deltaTicks * wheelCircumQ16 * 1000 / (ticksPerRev * dt_ms) */
  /* wheelCircumQ16 is derived from WHEEL_CIRCUM_M at compile time. */
  const int32_t wheelCircumQ16 = (int32_t)(WHEEL_CIRCUM_M * 65536.0f);
  int64_t num = (int64_t)deltaTicks * (int64_t)wheelCircumQ16 * 1000ll;
  int64_t den = (int64_t)ENCODER_TICKS_PER_REV * (int64_t)CONTROL_PERIOD_MS;
  if (den != 0)
  {
    g_speedQ16 = (int32_t)(num / den);
  }
  else
  {
    g_speedQ16 = 0;
  }
#else
  g_speedQ16 = 0;
#endif
}

int32_t EncoderFeedback_GetSpeedQ16(void)
{
  return g_speedQ16;
}

