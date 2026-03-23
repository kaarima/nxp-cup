#include "motor_driver.h"

#include "app_config.h"
#include "platform.h"
#include "common_math.h"

void MotorDriver_Init(void)
{
  Platform_Motor_SetDuty(0u);
  Platform_Servo_SetAngleDeg(0);
}

void MotorDriver_Apply(int16_t steer_deg, uint16_t duty_0_1000)
{
  int32_t sd = (int32_t)steer_deg;
  sd = clamp_i32(sd, -(int32_t)SERVO_ANGLE_MAX_DEG, (int32_t)SERVO_ANGLE_MAX_DEG);

  Platform_Servo_SetAngleDeg((int16_t)sd);
  Platform_Motor_SetDuty(duty_0_1000);
}

