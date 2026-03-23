#include "lane_perception.h"

#include "app_config.h"
#include "filters.h"
#include "common_math.h"

#include <string.h>

typedef struct
{
  lane_estimate_t est;
  ema_i32_filter_t errorFilt;
  ema_i32_filter_t curvFilt;
} lane_perception_ctx_t;

static lane_perception_ctx_t g_ctx;

static int32_t norm_error_q15_from_x(uint32_t x_px, uint32_t frameW_px)
{
  if (frameW_px < 2u) return 0;

  int32_t x_c = (int32_t)(frameW_px / 2u);
  int32_t x_h = (int32_t)(frameW_px / 2u);
  int32_t dx = (int32_t)x_px - x_c;
  /* dx/x_h in Q15 */
  return (int32_t)(((int64_t)dx << 15) / (int64_t)x_h);
}

static int32_t norm_error_q15_from_line_x(uint32_t x_line)
{
  int32_t x_c = (int32_t)PIXY2_LINE_X_CENTER;
  int32_t x_h = (int32_t)PIXY2_LINE_X_HALF;
  int32_t dx = (int32_t)x_line - x_c;
  if (x_h <= 0) return 0;
  return (int32_t)(((int64_t)dx << 15) / (int64_t)x_h);
}

static int32_t compute_curv_proxy_q16_from_vector(const pixy2_line_vector_t *v)
{
  if (v == NULL) return 0;

  int32_t x0 = (int32_t)v->m_x0;
  int32_t y0 = (int32_t)v->m_y0;
  int32_t x1 = (int32_t)v->m_x1;
  int32_t y1 = (int32_t)v->m_y1;

  int32_t dx = x1 - x0;
  int32_t dy = y0 - y1; /* tail is lower (bigger y), head is higher */
  if (dy <= 0) return 0;

  /* curv = (dx<<16)/dy */
  int32_t curv = (int32_t)(((int64_t)dx << 16) / (int64_t)dy);

  /* Clamp extreme values to keep controller stable. */
  curv = clamp_i32(curv, -(int32_t)CURVATURE_CLAMP_Q16, (int32_t)CURVATURE_CLAMP_Q16);
  return curv;
}

static uint32_t compute_line_x_at_y_bottom(const pixy2_line_vector_t *v)
{
  if (v == NULL) return PIXY2_LINE_X_CENTER;

  int32_t x0 = (int32_t)v->m_x0;
  int32_t y0 = (int32_t)v->m_y0;
  int32_t x1 = (int32_t)v->m_x1;
  int32_t y1 = (int32_t)v->m_y1;

  int32_t yT = (int32_t)PIXY2_LINE_Y_BOTTOM;

  if (y0 == y1) return (uint32_t)x0;
  if ((yT - y0) == 0) return (uint32_t)x0;

  /* x = x0 + (x1-x0)*(yT-y0)/(y1-y0) */
  int32_t dx = x1 - x0;
  int32_t dy = y1 - y0;
  if (dy == 0) return (uint32_t)x0;

  int32_t x = x0 + (int32_t)(((int64_t)dx * (int64_t)(yT - y0)) / (int64_t)dy);
  x = clamp_i32(x, 0, (int32_t)PIXY2_LINE_X_MAX);
  return (uint32_t)x;
}

void LanePerception_Init(void)
{
  memset(&g_ctx, 0, sizeof(g_ctx));
  g_ctx.est.valid = 0u;
  g_ctx.est.quality = 0u;
  ema_i32_init(&g_ctx.errorFilt, 0, ERROR_EMA_ALPHA_Q8);
  ema_i32_init(&g_ctx.curvFilt, 0, VISION_EMA_ALPHA_Q8);
}

void LanePerception_Update(const pixy2_state_t *pixy, uint32_t nowMs, lane_estimate_t *out)
{
  (void)nowMs;
  if (pixy == NULL || out == NULL) return;

  uint8_t leftFound = 0u;
  uint8_t rightFound = 0u;
  pixy2_ccc_block_t leftBlk;
  pixy2_ccc_block_t rightBlk;

  for (uint8_t i = 0u; i < pixy->ccc_numBlocks; i++)
  {
    const pixy2_ccc_block_t *b = &pixy->ccc_blocks[i];
    if (b->m_age > PIXY2_CCC_MAX_AGE_FRAMES) continue;
    if (b->m_width < PIXY2_CCC_MIN_WIDTH_PX) continue;
    if (b->m_height < PIXY2_CCC_MIN_HEIGHT_PX) continue;

    if (!leftFound && b->m_signature == PIXY2_SIG_LEFT)
    {
      leftBlk = *b;
      leftFound = 1u;
    }
    else if (!rightFound && b->m_signature == PIXY2_SIG_RIGHT)
    {
      rightBlk = *b;
      rightFound = 1u;
    }

    if (leftFound && rightFound) break;
  }

  uint8_t vectorValid = pixy->line_hasVector ? 1u : 0u;
  int32_t rawError_q15 = g_ctx.est.error_norm_q15;
  int32_t rawCurv_q16 = g_ctx.est.curv_proxy_q16;
  uint8_t errorValid = 0u;
  uint8_t curvValid = 0u;

  uint8_t quality = 0u;

  if (leftFound && rightFound)
  {
    uint32_t xL = (uint32_t)leftBlk.m_x;
    uint32_t xR = (uint32_t)rightBlk.m_x;
    if (xR < xL)
    {
      uint32_t t = xL;
      xL = xR;
      xR = t;
    }

    if ((xR > xL) && (xR - xL) >= PIXY2_CCC_MIN_LANE_WIDTH_PX)
    {
      uint32_t laneCenter = (xL + xR) / 2u;
      rawError_q15 = norm_error_q15_from_x(laneCenter, pixy->resolution.frameWidth);
      errorValid = 1u;

      /* CCC quality heuristic: wider detected lane -> higher quality. */
      uint32_t width = xR - xL;
      if (width > 0u)
      {
        uint32_t q = (width > 240u) ? 240u : width;
        quality = (uint8_t)clamp_u32(q, 0u, 255u);
      }
    }
  }

  if (!errorValid && vectorValid)
  {
    uint32_t xBottom = compute_line_x_at_y_bottom(&pixy->line_vector);
    rawError_q15 = norm_error_q15_from_line_x(xBottom);
    errorValid = 1u;
    quality = 60u; /* fallback quality */
  }

  if (vectorValid)
  {
    rawCurv_q16 = compute_curv_proxy_q16_from_vector(&pixy->line_vector);
    curvValid = 1u;
  }

  /* EMA filtering for stability */
  if (errorValid)
  {
    g_ctx.errorFilt.y_q = ema_i32_apply(&g_ctx.errorFilt, rawError_q15);
    g_ctx.est.error_norm_q15 = g_ctx.errorFilt.y_q;
  }

  if (curvValid)
  {
    g_ctx.curvFilt.y_q = ema_i32_apply(&g_ctx.curvFilt, rawCurv_q16);
    g_ctx.est.curv_proxy_q16 = g_ctx.curvFilt.y_q;
  }

  g_ctx.est.valid = (uint8_t)(errorValid ? 1u : 0u);
  g_ctx.est.quality = (uint8_t)((quality == 0u) ? (errorValid ? 50u : 0u) : quality);

  *out = g_ctx.est;
}

