#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include <stdint.h>
#include "lane_perception.h"

void SpeedController_Init(void);

/* Returns DC motor duty command in [0..1000]. */
uint16_t SpeedController_Update(const lane_estimate_t *lane, uint8_t laneValid, uint8_t inRecovery);

#endif /* SPEED_CONTROLLER_H */

