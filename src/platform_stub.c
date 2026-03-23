#include "platform.h"

#include <string.h>

void Platform_Init(void)
{
  /* Replace with S32 Design Studio peripheral init (UART, PWM, timer tick). */
}

uint32_t Platform_GetTickMs(void)
{
  /* Replace with a real SysTick / PIT-based millisecond tick. */
  static volatile uint32_t fake = 0u;
  fake++;
  return fake;
}

void Platform_DelayUs(uint32_t us)
{
  (void)us;
}

void Platform_UartPixy_Send(const uint8_t *data, size_t len)
{
  (void)data;
  (void)len;
}

uint8_t Platform_UartPixy_TryReadByte(uint8_t *out_byte)
{
  (void)out_byte;
  return 0u;
}

void Platform_Servo_SetAngleDeg(int16_t angle_deg)
{
  (void)angle_deg;
}

void Platform_Motor_SetDuty(uint16_t duty_0_1000)
{
  (void)duty_0_1000;
}

#if defined(USE_ENCODERS) && (USE_ENCODERS)
int32_t Platform_Encoder_ReadDeltaTicks(void)
{
  return 0;
}
#endif

