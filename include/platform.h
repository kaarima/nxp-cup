#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * Platform integration layer.
 * Implement these functions using S32 Design Studio generated drivers.
 */

void Platform_Init(void);

uint32_t Platform_GetTickMs(void);
void Platform_DelayUs(uint32_t us);

/* UART for Pixy2 */
void Platform_UartPixy_Send(const uint8_t *data, size_t len);
/* Non-blocking read. Returns 1 if a byte was read, 0 if none available. */
uint8_t Platform_UartPixy_TryReadByte(uint8_t *out_byte);

/* Motor outputs */
/* Steering servo expects a mechanical steering angle in degrees. */
void Platform_Servo_SetAngleDeg(int16_t angle_deg);
/* DC motor PWM duty in [0..1000]. */
void Platform_Motor_SetDuty(uint16_t duty_0_1000);

/* Optional encoders (ticks since last read or delta ticks). */
#if defined(USE_ENCODERS) && (USE_ENCODERS)
int32_t Platform_Encoder_ReadDeltaTicks(void);
#endif

#endif /* PLATFORM_H */

