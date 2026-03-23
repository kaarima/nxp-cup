#ifndef ENCODER_FEEDBACK_H
#define ENCODER_FEEDBACK_H

#include <stdint.h>

void EncoderFeedback_Init(void);

/* Updates measured velocity from encoder delta ticks. */
void EncoderFeedback_Update(void);

/* Measured wheel speed in Q16 (m/s * 65536). */
int32_t EncoderFeedback_GetSpeedQ16(void);

#endif /* ENCODER_FEEDBACK_H */

