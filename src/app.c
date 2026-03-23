#include "app.h"

#include "app_config.h"
#include "platform.h"
#include "pixy2_uart.h"
#include "lane_perception.h"
#include "steering_controller.h"
#include "speed_controller.h"
#include "motor_driver.h"

#include <string.h>

typedef enum
{
  APP_STATE_NORMAL = 0,
  APP_STATE_RECOVERY
} app_state_t;

static app_state_t g_state;
static lane_estimate_t g_lane;

static uint32_t g_nextPixyReqMs;
static uint8_t g_pixyReqToggle;

static uint8_t g_validCounter;
static uint8_t g_recoveryConsecValid;
static uint8_t g_recoveryTick;

static int32_t g_lastError_q15;

static int32_t recovery_search_error_q15(void)
{
  /* Small search oscillation around last known error. */
  const int32_t SEARCH_AMP_Q15 = 11000; /* ~0.33 */
  int32_t sgn = ((g_recoveryTick & 0x08u) == 0u) ? 1 : -1;
  int32_t e = g_lastError_q15 + (sgn * SEARCH_AMP_Q15);
  if (e > 32767) e = 32767;
  if (e < -32768) e = -32768;
  return e;
}

void App_Init(void)
{
  memset(&g_lane, 0, sizeof(g_lane));

  Pixy2_Init();
  LanePerception_Init();
  SteeringController_Init();
  SpeedController_Init();
  MotorDriver_Init();

  g_state = APP_STATE_NORMAL;
  g_pixyReqToggle = 0u;
  g_nextPixyReqMs = Platform_GetTickMs() + 5u;

  g_validCounter = 0u;
  g_recoveryConsecValid = 0u;
  g_recoveryTick = 0u;
  g_lastError_q15 = 0;
}

void App_Tick(void)
{
  uint32_t nowMs = Platform_GetTickMs();

  Pixy2_TryPollUart();

  /* Schedule Pixy requests (no blocking) */
  const uint32_t PIXY_REQ_PERIOD_MS = 20u;
  if (nowMs >= g_nextPixyReqMs)
  {
    g_nextPixyReqMs = nowMs + PIXY_REQ_PERIOD_MS;

    /* Alternate CCC and Line so we get both center + curvature. */
    if (g_pixyReqToggle == 0u)
    {
      Pixy2_RequestCccBlocks((uint8_t)PIXY2_CCC_SIGMAP_BOTH, (uint8_t)PIXY2_CCC_MAX_BLOCKS);
    }
    else
    {
      Pixy2_RequestLineVector();
    }
    g_pixyReqToggle ^= 1u;
  }

  /* Update perception from latest Pixy state (cheap enough for 10ms). */
  LanePerception_Update(Pixy2_GetState(), nowMs, &g_lane);

  /* Validity / recovery state machine */
  if (g_lane.valid)
  {
    g_validCounter = (g_validCounter < 255u) ? (g_validCounter + 1u) : 255u;
    g_lastError_q15 = g_lane.error_norm_q15;
  }
  else
  {
    if (g_validCounter > 0u) g_validCounter--;
  }

  if (g_state == APP_STATE_NORMAL)
  {
    if (g_validCounter < LANE_LOST_RELEASE_TICKS)
    {
      g_state = APP_STATE_RECOVERY;
      g_recoveryTick = 0u;
      g_recoveryConsecValid = 0u;
    }
  }
  else
  {
    if (g_lane.valid)
    {
      g_recoveryConsecValid = (uint8_t)(g_recoveryConsecValid + 1u);
      if (g_recoveryConsecValid >= LANE_VALID_HOLD_TICKS)
      {
        g_state = APP_STATE_NORMAL;
        g_recoveryTick = 0u;
      }
    }
    else
    {
      g_recoveryConsecValid = 0u;
      g_recoveryTick++;
      if (g_recoveryTick > 200u) g_recoveryTick = 0u;
    }
  }

  uint8_t inRecovery = (g_state == APP_STATE_RECOVERY) ? 1u : 0u;

  int32_t errForSteer_q15 = g_lane.error_norm_q15;
  int32_t curvForSteer_q16 = g_lane.curv_proxy_q16;
  if (inRecovery)
  {
    errForSteer_q15 = recovery_search_error_q15();
    curvForSteer_q16 = 0;
  }

  int16_t steerCmdDeg = SteeringController_Update(errForSteer_q15, curvForSteer_q16, g_lane.valid);
  uint16_t duty = SpeedController_Update(&g_lane, g_lane.valid, inRecovery);

  MotorDriver_Apply(steerCmdDeg, duty);
}

