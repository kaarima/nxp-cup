#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>

void MotorDriver_Init(void);

/* Applies steering and propulsion commands. */
void MotorDriver_Apply(int16_t steer_deg, uint16_t duty_0_1000);

#endif /* MOTOR_DRIVER_H */

