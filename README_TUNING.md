# Tuning Procedure (Step-by-Step)

Goal: stable high-speed lane following (min oscillations, maximum cornering speed).

## 1. Hardware sanity
1. Verify Pixy2 UART is working (no framing errors).
2. Confirm servo PWM mapping is correct:
   - `Platform_Servo_SetAngleDeg(0)` should point straight.
   - Positive angles turn in the direction you expect (camera-right positive).
3. Confirm motor PWM:
   - duty `0` stops
   - duty increases smoothly with `Platform_Motor_SetDuty()`

## 2. Pixy2 detection quality (lane center)
1. In PixyMon, set signatures for the lane edges:
   - left edge signature -> `PIXY2_SIG_LEFT` (default 1)
   - right edge signature -> `PIXY2_SIG_RIGHT` (default 2)
2. Make sure CCC blocks are returned reliably:
   - tune lighting/exposure
   - adjust Pixy CCC parameters (min/max size) so blocks have sufficient `width/height`
3. Tuning targets in `include/app_config.h`:
   - `PIXY2_CCC_MAX_AGE_FRAMES`
   - `PIXY2_CCC_MIN_WIDTH_PX`
   - `PIXY2_CCC_MIN_HEIGHT_PX`
   - `PIXY2_CCC_MIN_LANE_WIDTH_PX`

## 3. Steering gains (PD)
Tune on a straight path first.
1. Set `LOOKAHEAD_K_Q15 = 0` temporarily to isolate PD (optional).
2. Start with small gains:
   - `STEER_KP_Q12` (reduce until stable)
   - `STEER_KD_Q12` (increase if you see overshoot/oscillation)
3. Increase `STEER_KP_Q12` until you get quick centering without oscillation.
4. Increase `STEER_KD_Q12` just enough to damp jitter.

Once stable, restore `LOOKAHEAD_K_Q15`.
1. Increase `LOOKAHEAD_K_Q15` to enter curves earlier.
2. If steering becomes “twitchy” on straights, reduce `LOOKAHEAD_K_Q15`.

## 4. Steering stability limits
1. If you see high-frequency jitter:
   - increase `ERROR_EMA_ALPHA_Q8` (more smoothing)
   - increase `STEER_OUT_EMA_ALPHA_Q8` (more output smoothing)
2. If you see slow response:
   - decrease those alphas
3. If you still overshoot:
   - reduce `STEER_KP_Q12`
   - increase `STEER_KD_Q12`

## 5. Adaptive speed mapping
Start on a constant-radius curve to find your maximum safe speed.
1. Tune `CURVATURE_REF_Q16`:
   - lower it to slow down earlier
   - raise it to allow more speed into curves
2. Tune weights:
   - `SPEED_W_CURV_Q15`
   - `SPEED_W_ERR_Q15`
3. Make sure speed reduction is smooth:
   - adjust `SPEED_MIN_DUTY` and `SPEED_MAX_DUTY`
4. Recovery:
   - confirm recovery duty `SPEED_RECOVERY_DUTY` gives enough control authority without spinning out

## 6. End-to-end race tune
1. Re-check behavior at:
   - slow entry into turns
   - fast mid-corner
   - abrupt lane loss (occlusion)
2. If lane lost causes oscillation:
   - decrease `RECOVERY_SEARCH_TICKS` (more frequent search changes)
   - increase filtering alphas

## 7. Optional encoders (if available)
1. Set `USE_ENCODERS = 1` in `app_config.h`
2. Implement encoder readout in `platform.h` / encoder module
3. Add/adjust speed PID gains and limits to match your drivetrain

