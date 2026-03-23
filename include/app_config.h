#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/*
 * System timing
 */
#define CONTROL_PERIOD_MS                 10u   /* Main control tick (steering + speed) */
#define CONTROL_DT_S_Q16                (uint32_t)(((CONTROL_PERIOD_MS * 65536u) / 1000u))

/*
 * Pixy2 UART
 */
#define PIXY2_UART_BAUDRATE               115200u
#define PIXY2_UART_RX_TIMEOUT_MS         20u

/*
 * Pixy2 coordinate reference values (line tracking grid)
 * Line tracking vectors use an internal 79x52 grid in Pixy2 docs; coordinates are 0..79 and 0..52.
 */
#define PIXY2_LINE_X_MAX                  79u
#define PIXY2_LINE_Y_MAX                  52u
#define PIXY2_LINE_X_CENTER              (PIXY2_LINE_X_MAX / 2u) /* 39 */
#define PIXY2_LINE_X_HALF                (PIXY2_LINE_X_MAX / 2u) /* 39 */
#define PIXY2_LINE_Y_BOTTOM             (PIXY2_LINE_Y_MAX)

/*
 * CCC signature configuration (lane edges)
 * Configure Pixy2 in PixyMon so that your lane edges are detected as:
 * - signature PIXY2_SIG_LEFT  : left boundary
 * - signature PIXY2_SIG_RIGHT : right boundary
 */
#define PIXY2_SIG_LEFT                   1u
#define PIXY2_SIG_RIGHT                  2u

#define PIXY2_CCC_SIGMAP_LEFT            (1u << (PIXY2_SIG_LEFT - 1u))   /* Pixy CCC sigmap bit for signature number */
#define PIXY2_CCC_SIGMAP_RIGHT           (1u << (PIXY2_SIG_RIGHT - 1u))
#define PIXY2_CCC_SIGMAP_BOTH            (PIXY2_CCC_SIGMAP_LEFT | PIXY2_CCC_SIGMAP_RIGHT)

#define PIXY2_CCC_MAX_BLOCKS            4u

/*
 * Lane detection validity thresholds (CCC)
 * Blocks are returned sorted by area (largest first).
 */
#define PIXY2_CCC_MAX_AGE_FRAMES       80u
#define PIXY2_CCC_MIN_WIDTH_PX          20u
#define PIXY2_CCC_MIN_HEIGHT_PX         10u
#define PIXY2_CCC_MIN_LANE_WIDTH_PX    40u

/*
 * Filtering
 * EMA: y += alpha*(x-y), where alpha in Q8: 0..255.
 */
#define VISION_EMA_ALPHA_Q8             40u   /* 0.15625 */
#define ERROR_EMA_ALPHA_Q8              50u   /* 0.195 */
#define STEER_OUT_EMA_ALPHA_Q8         60u   /* 0.234 */

/*
 * Steering control (PD)
 * All steering uses normalized lane-center error in Q15 [-32768..32767].
 * u_deg ~= (KP_Q12 * e_q15 + KD_Q12 * de_q15) >> 27  (implemented in code as two shifts)
 */
#define STEER_KP_Q12                  3200u
#define STEER_KD_Q12                   900u

#define SERVO_ANGLE_MAX_DEG            28u   /* mechanical safe range */
#define SERVO_ANGLE_RATE_LIMIT_DEG_PER_S  420u

/*
 * Speed control (adaptive)
 * Speed is reduced based on:
 * - curvature proxy from Pixy2 line vector
 * - steering error magnitude
 * Speed mapping uses smoothstep(x) to avoid abrupt transitions.
 *
 * curv_proxy is derived as tan(theta) in Q16:
 *    curv_proxy_q16 = (dx<<16)/dy  where dx=x1-x0 and dy=y0-y1.
 */
#define SPEED_MAX_DUTY                 1000u  /* 0..1000 */
#define SPEED_MIN_DUTY                  250u
#define SPEED_RECOVERY_DUTY            320u

#define CURVATURE_REF_Q16             5000u /* chosen so "tight" curves reach ~1.0 */
#define CURVATURE_CLAMP_Q16          30000u

#define SPEED_W_CURV_Q15              24576u /* 0.75 in Q15 */
#define SPEED_W_ERR_Q15               8192u  /* 0.25 in Q15 */

/*
 * Steering look-ahead:
 * pred_error = filtered_error + (LOOKAHEAD_K_Q15 * curv_proxy_q16 >> 16)
 */
#define LOOKAHEAD_K_Q15               8192u  /* 0.25 */

/*
 * Loss & recovery
 */
#define LANE_VALID_HOLD_TICKS        6u    /* require consecutive validity before "normal" */
#define LANE_LOST_RELEASE_TICKS     3u    /* allow quick entry to recovery */
#define RECOVERY_SEARCH_TICKS        40u   /* 400ms at 10ms tick */

/*
 * Motor limits for stability
 */
#define DUTY_RATE_LIMIT_PER_S         220u /* duty units per second */

/*
 * Encoder support
 * If enabled, motor speed PID uses encoder velocity and maintains target speed independent of load.
 */
#define USE_ENCODERS                  0u

#if USE_ENCODERS
  #define ENCODER_TICKS_PER_REV      600u
  #define WHEEL_CIRCUM_M             0.20f
  #define ENCODER_MAX_DELTA_TICKS   2000
  #define SPEED_TARGET_MAX_MPS      2.5f
  #define SPEED_TARGET_MIN_MPS      0.3f

  /* Speed PID (float gains OK since only in encoder mode; but code is still integer-based on error) */
  #define SPEED_PID_KP_Q12         2200u
  #define SPEED_PID_KD_Q12          300u
  #define SPEED_PID_KI_Q12          0u
  #define SPEED_PID_MAX_U_DUTY      1000u
#else
  /* In PWM-only mode, duty is directly mapped from speed target */
#endif

#endif /* APP_CONFIG_H */

