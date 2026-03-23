#ifndef STEERING_CONTROLLER_H
#define STEERING_CONTROLLER_H

#include <stdint.h>

void SteeringController_Init(void);

/* Computes steering servo command in degrees (mechanical angle).
 * Inputs:
 *  - error_norm_q15: lane-center deviation (Q15, -1..+1).
 *  - curv_proxy_q16: tan(theta) proxy from Pixy line vector (Q16).
 * If laneValid==0, controller is expected to be driven by recovery error you provide.
 */
int16_t SteeringController_Update(int32_t error_norm_q15, int32_t curv_proxy_q16, uint8_t laneValid);

#endif /* STEERING_CONTROLLER_H */

