# NXP S32K144 Pixy2 Lane-Following (Modular)

This repository contains a modular embedded C implementation for a lane-following race robot using:
- NXP S32K microcontroller (S32 Design Studio)
- Pixy2 camera (UART, Pixy2 v2 serial protocol)
- Steering servo (angle command in degrees)
- DC motor PWM (duty command in `0..1000`)
- Optional encoders (hook points provided, not enabled by default)
- <img width="600" height="515" alt="image" src="https://github.com/user-attachments/assets/134f47cb-2e34-44bd-a8bb-7d0425792c90" />


## Code Layout
- `include/app_config.h`: tunable constants
- `src/pixy2_uart.c`: Pixy2 UART request/response + parsers
- `src/lane_perception.c`: lane center (CCC left/right) + curvature proxy (Line vector)
- `src/steering_controller.c`: predictive PD steering with smoothing + rate limiting
- `src/speed_controller.c`: adaptive smoothspeed mapping (curvature + steering error)
- `src/motor_driver.c`: applies steering + propulsion outputs
- `src/app.c`: main orchestration + recovery state
- `src/main.c`: control-loop cadence wrapper

## Integration Notes (S32 Design Studio)
You must implement `platform.h` for your board:
- UART Pixy send/receive
- PWM output for servo and motor
- `Platform_GetTickMs()` (SysTick/PIT millisecond tick)

Start by replacing `src/platform_stub.c` with your real BSP/driver code.

## Pixy2 Setup
Configure Pixy2 in PixyMon so your lane boundaries are detected as:
- `PIX Y2_SIG_LEFT` (default signature `1`)
- `PIX Y2_SIG_RIGHT` (default signature `2`)

Line tracking is used as a curvature proxy; if you see low curvature stability, tune lighting and line tracking parameters in PixyMon.

